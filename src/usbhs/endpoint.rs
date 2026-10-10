use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use ch32_metapac::usbhs::vals::{EpRxResponse, EpTxResponse, UsbToken};
use embassy_usb_driver::{Direction, EndpointError, EndpointIn, EndpointInfo, EndpointOut, EndpointType};

use super::{arm_bulk_in, arm_bulk_out, DoubleState, EndpointData, Instance, DOUBLE_BUFFERED, EP_WAKERS};
use crate::usb::{Dir, In, Out};

pub struct Endpoint<'d, T: Instance, D: Dir, const SIZE: usize> {
    _phantom: PhantomData<(&'d mut T, D)>,
    info: EndpointInfo,
    pub(crate) data: EndpointData<'d, SIZE>,
    second: Option<EndpointData<'d, SIZE>>,
}

impl<'d, T: Instance, D: Dir, const SIZE: usize> Endpoint<'d, T, D, SIZE> {
    pub(crate) fn new(
        info: EndpointInfo,
        data: EndpointData<'d, SIZE>,
        second: Option<EndpointData<'d, SIZE>>,
    ) -> Self {
        let index = info.addr.index();
        T::dregs().ep_max_len(index).write(|v| v.set_len(info.max_packet_size));
        if info.ep_type != EndpointType::Control {
            match info.addr.direction() {
                Direction::Out => {
                    T::dregs().ep_rx_dma(index - 1).write_value(data.buffer.addr() as u32);
                }
                Direction::In => {
                    T::dregs().ep_tx_dma(index - 1).write_value(data.buffer.addr() as u32);
                }
            }
        }
        if let Some(second) = second.as_ref() {
            match info.addr.direction() {
                Direction::Out => T::dregs().ep_tx_dma(index - 1).write_value(second.addr() as u32),
                Direction::In => T::dregs().ep_rx_dma(index - 1).write_value(second.addr() as u32),
            }
        }
        Self {
            _phantom: PhantomData,
            info,
            data,
            second,
        }
    }

    async fn wait_enabled_internal(&mut self) {
        poll_fn(|ctx| {
            EP_WAKERS[self.info.addr.index() as usize].register(ctx.waker());
            if self.is_enabled() {
                Poll::Ready(())
            } else {
                Poll::Pending
            }
        })
        .await;
    }

    fn is_enabled(&self) -> bool {
        if self.info.addr.index() == 0 {
            return true;
        }
        match self.info.addr.direction() {
            Direction::Out => T::dregs().ep_config().read().r_en(self.info.addr.index() - 1),
            Direction::In => T::dregs().ep_config().read().t_en(self.info.addr.index() - 1),
        }
    }

    fn packet_buffer(&mut self, index: usize) -> &mut crate::usb::EndpointDataBuffer<SIZE> {
        if index == 0 {
            self.data.buffer
        } else {
            self.second.as_mut().unwrap().buffer
        }
    }

    async fn read_double_buffered(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let index = self.info.addr.index();
        poll_fn(|cx| {
            EP_WAKERS[index].register(cx.waker());
            critical_section::with(|cs| {
                if !self.is_enabled() || T::regs().int_fg().read().bus_rst() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if T::dregs().ep_rx_ctrl(index).read().mask_uep_r_res() == EpRxResponse::STALL {
                    return Poll::Pending;
                }
                let mut states = DOUBLE_BUFFERED.borrow(cs).borrow_mut();
                let Some(DoubleState::Out { queue, lengths }) = states[index].as_mut() else {
                    return Poll::Ready(Err(EndpointError::Disabled));
                };
                let Some(buffer) = queue.next_packet() else {
                    return Poll::Pending;
                };
                let len = lengths[buffer];
                if len > buf.len() || len > self.info.max_packet_size as usize {
                    return Poll::Ready(Err(EndpointError::BufferOverflow));
                }
                core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
                self.packet_buffer(buffer).read_volatile(&mut buf[..len]);
                if queue.consume() {
                    arm_bulk_out::<T>(index);
                }
                Poll::Ready(Ok(len))
            })
        })
        .await
    }

    async fn write_double_buffered(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if buf.len() > self.info.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        let index = self.info.addr.index();
        poll_fn(|cx| {
            EP_WAKERS[index].register(cx.waker());
            critical_section::with(|cs| {
                if !self.is_enabled() || T::regs().int_fg().read().bus_rst() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if T::dregs().ep_tx_ctrl(index).read().mask_uep_t_res() == EpTxResponse::STALL {
                    return Poll::Pending;
                }
                let mut states = DOUBLE_BUFFERED.borrow(cs).borrow_mut();
                let Some(DoubleState::In { queue, lengths }) = states[index].as_mut() else {
                    return Poll::Ready(Err(EndpointError::Disabled));
                };
                let Some(buffer) = queue.free_buffer() else {
                    return Poll::Pending;
                };
                self.packet_buffer(buffer).write_volatile(buf);
                lengths[buffer] = buf.len() as u16;
                if queue.enqueue() {
                    arm_bulk_in::<T>(index, lengths[buffer]);
                }
                Poll::Ready(Ok(()))
            })
        })
        .await
    }

    pub(crate) async fn data_out(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        let r = T::regs();
        let d = T::dregs();
        let index = self.info.addr.index();

        poll_fn(|ctx| {
            EP_WAKERS[index].register(ctx.waker());
            critical_section::with(|cs| {
                if !self.is_enabled() || r.int_fg().read().bus_rst() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                let transfer = d.int_fg().read().transfer();
                let status = r.int_st().read();
                if transfer && status.endp() == index as u8 {
                    let res = match status.token() {
                        UsbToken::OUT => {
                            let len = r.rx_len().read() as usize;
                            if len <= buf.len() {
                                core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
                                self.data.buffer.read_volatile(&mut buf[..len]);
                                Poll::Ready(Ok(len))
                            } else {
                                Poll::Ready(Err(EndpointError::BufferOverflow))
                            }
                        }
                        token => {
                            error!("unexpected USB Token {}, aborting", token.to_bits());
                            Poll::Ready(Err(EndpointError::Disabled))
                        }
                    };
                    let reset = core::mem::take(&mut super::SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut()[index]);
                    d.ep_rx_ctrl(index).modify(|v| {
                        if v.mask_uep_r_res() != EpRxResponse::STALL {
                            v.set_mask_uep_r_res(EpRxResponse::NAK);
                        }
                        if !reset {
                            v.set_mask_uep_r_tog(super::next_toggle(v.mask_uep_r_tog()));
                        }
                    });
                    d.int_fg().write(|w| w.set_transfer(true));
                    d.int_en().modify(|w| w.set_transfer(true));
                    res
                } else {
                    // EP0 is armed by ControlPipe. Other reads must also re-arm
                    // after clear-halt without overwriting an active STALL.
                    if index != 0 && d.ep_rx_ctrl(index).read().mask_uep_r_res() != EpRxResponse::STALL {
                        d.ep_rx_ctrl(index).modify(|v| v.set_mask_uep_r_res(EpRxResponse::ACK));
                    }
                    Poll::Pending
                }
            })
        })
        .await
    }

    pub(crate) fn data_in_write_buffer(&mut self, data: &[u8]) -> Result<(), EndpointError> {
        let d = T::dregs();
        let index = self.info.addr.index();

        if data.len() > self.data.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }

        self.data.buffer.write_volatile(data);

        d.ep_t_len(index).write(|v| v.set_len(data.len() as u16));
        Ok(())
    }

    pub(crate) async fn data_in_transfer(&mut self) -> Result<(), EndpointError> {
        let d = T::dregs();
        let r = T::regs();
        let index = self.info.addr.index();

        poll_fn(|ctx| {
            EP_WAKERS[index].register(ctx.waker());
            critical_section::with(|cs| {
                if !self.is_enabled() || r.int_fg().read().bus_rst() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                let transfer = d.int_fg().read().transfer();
                let status = r.int_st().read();
                if transfer && status.endp() == index as u8 {
                    let res = match status.token() {
                        UsbToken::IN => Poll::Ready(Ok(())),
                        token => {
                            error!("unexpected USB Token {}, aborting", token.to_bits());
                            Poll::Ready(Err(EndpointError::Disabled))
                        }
                    };
                    let reset = core::mem::take(&mut super::SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut()[index]);
                    d.ep_tx_ctrl(index).modify(|v| {
                        if v.mask_uep_t_res() != EpTxResponse::STALL {
                            v.set_mask_uep_t_res(EpTxResponse::NAK);
                        }
                        if !reset {
                            v.set_mask_uep_t_tog(super::next_toggle(v.mask_uep_t_tog()));
                        }
                    });
                    d.int_fg().write(|w| w.set_transfer(true));
                    d.int_en().modify(|w| w.set_transfer(true));
                    res
                } else {
                    // Keep the packet/length intact while halted and retry it
                    // with DATA0 when clear-halt wakes this pending write.
                    if index != 0 && d.ep_tx_ctrl(index).read().mask_uep_t_res() != EpTxResponse::STALL {
                        core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
                        d.ep_tx_ctrl(index).modify(|v| v.set_mask_uep_t_res(EpTxResponse::ACK));
                    }
                    Poll::Pending
                }
            })
        })
        .await
    }
}

impl<'d, T: Instance, D: Dir, const SIZE: usize> embassy_usb_driver::Endpoint for Endpoint<'d, T, D, SIZE> {
    fn info(&self) -> &EndpointInfo {
        &self.info
    }

    async fn wait_enabled(&mut self) {
        self.wait_enabled_internal().await
    }
}

impl<'d, T: Instance, const SIZE: usize> EndpointOut for Endpoint<'d, T, Out, SIZE> {
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, EndpointError> {
        if self.second.is_some() {
            return self.read_double_buffered(buf).await;
        }
        if !self.is_enabled() {
            error!("read from disabled ep {}", self.info.addr.index());
            return Err(EndpointError::Disabled);
        }

        // The buffer must be at least as large as the endpoint's max_packet_size
        // to avoid potential buffer overflow when receiving data
        if buf.len() < self.data.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }

        self.data_out(buf).await
    }
}

impl<'d, T: Instance, const SIZE: usize> EndpointIn for Endpoint<'d, T, In, SIZE> {
    async fn write(&mut self, buf: &[u8]) -> Result<(), EndpointError> {
        if self.second.is_some() {
            return self.write_double_buffered(buf).await;
        }
        if !self.is_enabled() {
            error!("write to disabled ep {}", self.info.addr.index());
            return Err(EndpointError::Disabled);
        }

        let d = T::dregs();
        let index = self.info.addr.index();

        if buf.len() > self.data.max_packet_size as usize {
            return Err(EndpointError::BufferOverflow);
        }
        poll_fn(|cx| {
            EP_WAKERS[index].register(cx.waker());
            critical_section::with(|_| {
                if !self.is_enabled() || T::regs().int_fg().read().bus_rst() {
                    return Poll::Ready(Err(EndpointError::Disabled));
                }
                if d.ep_tx_ctrl(index).read().mask_uep_t_res() == EpTxResponse::STALL {
                    return Poll::Pending;
                }
                self.data_in_write_buffer(buf)?;
                core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
                d.ep_tx_ctrl(index).modify(|v| v.set_mask_uep_t_res(EpTxResponse::ACK));
                Poll::Ready(Ok(()))
            })
        })
        .await?;

        self.data_in_transfer().await
    }
}
