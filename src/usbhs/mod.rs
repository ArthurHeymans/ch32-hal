//! USBHS device mode peripheral driver
//! Note that this currently only implements device mode
//!
//! <div class="warning">
//! There's a lot of TODOs and panics where things are not implemented
//! </div>
//!
//! The same endpoint index cannot be used for both In/Out transfers.
//! This is a limitation of the implementation and should be fixed.
//!
//! List of things that is tested
//! Untested but expected to work items are noted as well
//!
//! Control Pipe:
//! - [x] Receive `SETUP` packet (Host -> Dev)
//! - [x] Send `IN` packet (Dev -> Host).
//! - [x] Receive `OUT` packet (Host -> Dev).
//!
//! Other Endpoints:
//! - [x] Interrupt Out
//! - [x] Interrupt In
//! - [ ] Bulk Out, including double buffering (requires hardware validation)
//! - [ ] Bulk In, including double buffering (requires hardware validation)
//! - [ ] Isochronous Out (Does not work)
//! - [ ] Isochronous In (Does not work)
//!
//! Other Features:
//! - [ ] Set endpoint stall (implemented, requires hardware validation)
//! - [ ] Get endpoint stall status (implemented, requires hardware validation)
//! - [ ] Remote wakeup
//!

use core::cell::RefCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::task::Poll;

use bitmaps::Bitmap;
use ch32_metapac::usbhs::regs::{EpBufMod, EpConfig, EpType};
use ch32_metapac::usbhs::vals::{EpRxResponse, EpTog, EpTxResponse, SpeedType, UsbToken};
use control::ControlPipe;
use embassy_sync::waitqueue::AtomicWaker;
use embassy_usb_driver::{
    Direction, EndpointAddress, EndpointAllocError, EndpointInfo, EndpointType, Event, Unsupported,
};
use endpoint::Endpoint;

use crate::gpio::{AFType, Speed};
use crate::interrupt::typelevel::Interrupt;
use crate::usb::double_buffer::{RxQueue, TxQueue};
use crate::usb::{Dir, EndpointBufferAllocator, EndpointData, EndpointDataBuffer, In, Out};
use crate::{interrupt, Peri, PeripheralType};

pub mod control;
mod endpoint;

const MAX_NR_EP: usize = 16;

const NEW_AW: AtomicWaker = AtomicWaker::new();
static BUS_WAKER: AtomicWaker = NEW_AW;
static EP_WAKERS: [AtomicWaker; MAX_NR_EP] = [NEW_AW; MAX_NR_EP];

// A completion pending across CLEAR_FEATURE must not advance the reset DATA0 toggle.
static SINGLE_TOGGLE_RESET: critical_section::Mutex<RefCell<[bool; MAX_NR_EP]>> =
    critical_section::Mutex::new(RefCell::new([false; MAX_NR_EP]));

fn enable_interrupts<T: Instance>() {
    T::regs().int_en().write(|w| {
        w.set_fifo_ov(true);
        w.set_setup_act(true);
        w.set_suspend(true);
        w.set_bus_rst(true);
        w.set_transfer(true);
    });
}

#[derive(Clone, Copy)]
enum DoubleState {
    In { queue: TxQueue, lengths: [u16; 2] },
    Out { queue: RxQueue, lengths: [usize; 2] },
}

static DOUBLE_BUFFERED: critical_section::Mutex<RefCell<[Option<DoubleState>; MAX_NR_EP]>> =
    critical_section::Mutex::new(RefCell::new([None; MAX_NR_EP]));

fn discard_completion<T: Instance>(index: usize, token: UsbToken) {
    let r = T::regs();
    let status = r.int_st().read();
    if r.int_fg().read().transfer() && status.endp() as usize == index && status.token() == token {
        r.int_fg().write(|w| w.set_transfer(true));
        if !r.int_fg().read().bus_rst() {
            r.int_en().modify(|w| w.set_transfer(true));
        }
    }
}

fn next_toggle(toggle: EpTog) -> EpTog {
    if toggle == EpTog::DATA0 {
        EpTog::DATA1
    } else {
        EpTog::DATA0
    }
}

// INT_BUSY keeps DMA stopped until TRANSFER is cleared. Only one prepared
// packet is advertised at a time: USBHS has just one transmit-length register.
fn arm_bulk_in<T: Instance>(index: usize, len: u16) {
    let d = T::dregs();
    d.ep_t_len(index).write(|w| w.set_len(len));
    core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
    d.ep_tx_ctrl(index).modify(|w| w.set_mask_uep_t_res(EpTxResponse::ACK));
}

fn arm_bulk_out<T: Instance>(index: usize) {
    core::sync::atomic::fence(core::sync::atomic::Ordering::SeqCst);
    T::dregs()
        .ep_rx_ctrl(index)
        .modify(|w| w.set_mask_uep_r_res(EpRxResponse::ACK));
}

/// Handle a double-buffered completion in the ISR, without holding up other
/// endpoints until the application reads/writes its next packet.
fn complete_double_buffered<T: Instance>(index: usize, token: UsbToken, tog_ok: bool) -> bool {
    critical_section::with(|cs| {
        let mut states = DOUBLE_BUFFERED.borrow(cs).borrow_mut();
        let d = T::dregs();
        match (token, states[index].as_mut()) {
            (UsbToken::IN, Some(DoubleState::In { queue, lengths })) => {
                d.ep_tx_ctrl(index).modify(|w| {
                    w.set_mask_uep_t_res(EpTxResponse::NAK);
                    w.set_mask_uep_t_tog(next_toggle(w.mask_uep_t_tog()));
                });
                if queue.complete() {
                    arm_bulk_in::<T>(index, lengths[queue.next_packet().unwrap()]);
                }
            }
            (UsbToken::OUT, Some(DoubleState::Out { queue, lengths })) => {
                if tog_ok {
                    d.ep_rx_ctrl(index).modify(|w| {
                        w.set_mask_uep_r_res(EpRxResponse::NAK);
                        w.set_mask_uep_r_tog(next_toggle(w.mask_uep_r_tog()));
                    });
                    if let Some(buffer) = queue.active_buffer() {
                        lengths[buffer] = T::regs().rx_len().read() as usize;
                        if queue.complete() {
                            arm_bulk_out::<T>(index);
                        }
                    }
                }
            }
            _ => return false,
        }
        d.int_fg().write(|w| w.set_transfer(true));
        EP_WAKERS[index].wake();
        true
    })
}

pub struct InterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        let r = T::regs();
        let flag = r.int_fg().read();
        trace!("[USBHS] irq fg={:#04x} st={:#04x}", flag.0, r.int_st().read().0);

        // A FIFO overflow loses at most the packet in flight; the host retries
        // it. Acknowledge the flag rather than halting the device.
        if flag.fifo_ov() {
            r.int_fg().write(|w| w.set_fifo_ov(true));
        }

        if flag.bus_rst() {
            // Leave all flags pending for Bus::poll, but mask every source so
            // a simultaneous completion/setup/suspend cannot retrigger the ISR.
            r.int_en().write_value(Default::default());
            BUS_WAKER.wake();
            return; // Bus::poll discards pending transfers before resetting queues.
        };
        if flag.suspend() {
            //mask the interrupt and let the main thread handle it
            r.int_en().modify(|w| w.set_suspend(false));
            BUS_WAKER.wake();
        };
        if flag.setup_act() {
            //mask the interrupt and let the main thread handle it
            r.int_en().modify(|w| w.set_setup_act(false));
            EP_WAKERS[0].wake();
        };
        if flag.transfer() {
            let status = r.int_st().read();
            if complete_double_buffered::<T>(status.endp() as usize, status.token(), status.tog_ok()) {
                return;
            }

            match status.token() {
                UsbToken::OUT => {
                    if status.tog_ok() {
                        EP_WAKERS[status.endp() as usize].wake();
                        r.int_en().modify(|w| w.set_transfer(false));
                    } else {
                        // If `tog` is wrong, keep NAK and wait for a "resend"
                        r.int_fg().write(|v| v.set_transfer(true));
                    }
                }
                UsbToken::IN => {
                    EP_WAKERS[status.endp() as usize].wake();
                    r.int_en().modify(|w| w.set_transfer(false));
                }
                // SETUP_ACT reports setup packets; a transfer completion with a
                // SETUP or SOF token carries no endpoint data. Acknowledge it
                // like WCH's USBHS_IRQHandler default case does.
                UsbToken::SOF | UsbToken::SETUP => {
                    r.int_fg().write(|v| v.set_transfer(true));
                }
            }
        }
        if flag.hst_sof() {
            r.int_fg().write(|v| v.set_hst_sof(true));
        }
    }
}

pub struct WakeupInterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> interrupt::typelevel::Handler<T::WakeupInterrupt> for WakeupInterruptHandler<T> {
    unsafe fn on_interrupt() {
        // Remote wakeup is not supported and the driver never enables this
        // interrupt; if it fires anyway, mask it instead of panicking.
        T::WakeupInterrupt::disable();
    }
}

pub struct Driver<'d, T: Instance, const NR_EP: usize, const SIZE: usize> {
    phantom: PhantomData<&'d T>,
    allocator: EndpointBufferAllocator<'d, NR_EP, SIZE>,
    allocated: Bitmap<MAX_NR_EP>,
}

impl<'d, T: Instance, const NR_EP: usize, const SIZE: usize> Driver<'d, T, NR_EP, SIZE> {
    pub fn new(
        _peri: Peri<'d, T>,
        _irqs: impl interrupt::typelevel::Binding<T::Interrupt, InterruptHandler<T>>
            + interrupt::typelevel::Binding<T::WakeupInterrupt, WakeupInterruptHandler<T>>
            + 'd,
        dp: Peri<'d, impl DpPin<T, 0>>,
        dm: Peri<'d, impl DmPin<T, 0>>,
        ep_buffer: &'d mut [EndpointDataBuffer<SIZE>; NR_EP],
    ) -> Self {
        assert!(ep_buffer.len() > 0);

        dp.set_as_af_output(AFType::OutputPushPull, Speed::High);
        dm.set_as_af_output(AFType::OutputPushPull, Speed::High);

        T::enable_and_reset();

        let allocator = EndpointBufferAllocator::new(ep_buffer);

        let r = T::regs();
        let h = T::hregs();

        r.ctrl().write(|w| {
            w.set_clr_all(true);
            w.set_reset_sie(true);
        });

        // Sleep for 10uS from WCH C code
        crate::internal::delay_us(10);

        // Following WCH C code.... unclear why clr_all is not also cleared here
        r.ctrl().modify(|w| w.set_reset_sie(false));
        h.ctrl().write(|w| w.set_phy_suspendm(true));

        r.ctrl().write(|w| {
            w.set_int_busy(true);
            w.set_dma_en(true);
            // TODO: HS, Configurable?
            w.set_speed_type(SpeedType::HIGHSPEED);
        });

        enable_interrupts::<T>();

        critical_section::with(|cs| {
            *DOUBLE_BUFFERED.borrow(cs).borrow_mut() = [None; MAX_NR_EP];
            *SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut() = [false; MAX_NR_EP];
        });
        let mut allocated = Bitmap::new();
        allocated.set(0, true); // EP0 is allocated separately in start().
        Self {
            phantom: PhantomData,
            allocator,
            allocated,
        }
    }

    fn find_free_ep_address(&self) -> Result<u8, EndpointAllocError> {
        (1..MAX_NR_EP)
            .find(|&i| !self.allocated.get(i))
            .map(|i| i as u8)
            .ok_or(EndpointAllocError)
    }

    fn alloc_endpoint<D: Dir>(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
        dir: Direction,
        double_buffered: bool,
    ) -> Result<Endpoint<'d, T, D, SIZE>, EndpointAllocError> {
        if double_buffered && !matches!(max_packet_size, 8 | 16 | 32 | 64 | 512) {
            return Err(EndpointAllocError);
        }
        let addr = match ep_addr {
            Some(addr) => {
                // Use the provided endpoint address
                if addr.direction() != dir {
                    return Err(EndpointAllocError);
                }

                let ep_num = addr.index();
                if ep_num == 0 || ep_num >= MAX_NR_EP {
                    return Err(EndpointAllocError);
                }

                // Check if this endpoint is already allocated
                if self.allocated.get(ep_num) {
                    return Err(EndpointAllocError);
                }

                addr
            }
            None => {
                // Find a free endpoint address
                let ep_addr = self.find_free_ep_address()?;
                EndpointAddress::from_parts(ep_addr as usize, dir)
            }
        };

        let (data, second) = if double_buffered {
            let [first, second] = self.allocator.alloc_double_buffered(max_packet_size)?;
            (first, Some(second))
        } else {
            (self.allocator.alloc_endpoint(max_packet_size)?, None)
        };
        self.allocated.set(addr.index(), true);
        if double_buffered {
            critical_section::with(|cs| {
                DOUBLE_BUFFERED.borrow(cs).borrow_mut()[addr.index()] = Some(match dir {
                    Direction::In => DoubleState::In {
                        queue: TxQueue::new(),
                        lengths: [0; 2],
                    },
                    Direction::Out => DoubleState::Out {
                        queue: RxQueue::new(),
                        lengths: [0; 2],
                    },
                });
            });
        }

        Ok(Endpoint::new(
            EndpointInfo {
                addr,
                ep_type,
                max_packet_size,
                interval_ms,
            },
            data,
            second,
        ))
    }
}

impl<'d, T: Instance, const NR_EP: usize, const SIZE: usize> embassy_usb_driver::Driver<'d>
    for Driver<'d, T, NR_EP, SIZE>
{
    type EndpointOut = Endpoint<'d, T, Out, SIZE>;
    type EndpointIn = Endpoint<'d, T, In, SIZE>;
    type ControlPipe = ControlPipe<'d, T, SIZE>;
    type Bus = Bus<'d, T>;

    fn alloc_endpoint_out(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.alloc_endpoint(ep_type, ep_addr, max_packet_size, interval_ms, Direction::Out, false)
    }

    fn alloc_endpoint_in(
        &mut self,
        ep_type: EndpointType,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
        interval_ms: u8,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.alloc_endpoint(ep_type, ep_addr, max_packet_size, interval_ms, Direction::In, false)
    }

    fn alloc_endpoint_bulk_in_double_buffered(
        &mut self,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
    ) -> Result<Self::EndpointIn, EndpointAllocError> {
        self.alloc_endpoint(EndpointType::Bulk, ep_addr, max_packet_size, 0, Direction::In, true)
    }

    fn alloc_endpoint_bulk_out_double_buffered(
        &mut self,
        ep_addr: Option<EndpointAddress>,
        max_packet_size: u16,
    ) -> Result<Self::EndpointOut, EndpointAllocError> {
        self.alloc_endpoint(EndpointType::Bulk, ep_addr, max_packet_size, 0, Direction::Out, true)
    }

    fn start(mut self, control_max_packet_size: u16) -> (Self::Bus, Self::ControlPipe) {
        let d = T::dregs();

        let ep0_buf = self.allocator.alloc_endpoint(control_max_packet_size).unwrap();
        d.ep0_dma().write_value(ep0_buf.addr() as u32);
        d.ep_max_len(0).write(|w| w.set_len(control_max_packet_size));
        d.ep_rx_ctrl(0).write(|w| w.set_mask_uep_r_res(EpRxResponse::NAK));
        d.ep_tx_ctrl(0).write(|w| w.set_mask_uep_t_res(EpTxResponse::NAK));

        let ep0 = Endpoint::new(
            EndpointInfo {
                addr: EndpointAddress::from_parts(0, Direction::Out),
                ep_type: EndpointType::Control,
                max_packet_size: control_max_packet_size,
                interval_ms: 0,
            },
            ep0_buf,
            None,
        );

        critical_section::with(|_| {
            T::Interrupt::unpend();
            unsafe { T::Interrupt::enable() };
        });

        (
            Bus {
                _phantom: PhantomData,
                fake_power_on: false,
            },
            ControlPipe::new(ep0),
        )
    }
}

pub struct Bus<'d, T: Instance> {
    _phantom: PhantomData<&'d mut T>,
    fake_power_on: bool,
}

impl<'d, T: Instance> Bus<'d, T> {
    fn bus_reset(&mut self) {
        let regs = T::regs();
        let d = T::dregs();

        // Reset device address
        regs.dev_ad().write(|v| {
            v.set_addr(0);
        });

        // Reset endpoint state on bus reset
        // EP0 get ACK/NAK so it can recieve setup
        d.ep_rx_ctrl(0).write(|v| v.set_mask_uep_r_res(EpRxResponse::ACK));
        d.ep_tx_ctrl(0).write(|v| v.set_mask_uep_t_res(EpTxResponse::NAK));

        // Mark all other EPs as NAK
        for i in 1..=15 {
            d.ep_tx_ctrl(i).write(|v| v.set_mask_uep_t_res(EpTxResponse::NAK));
            d.ep_rx_ctrl(i).write(|v| v.set_mask_uep_r_res(EpRxResponse::NAK));
        }

        // Disable all endpoints [1, 15]
        d.ep_config().write_value(EpConfig::default());
        d.ep_type().write_value(EpType::default());
        d.ep_buf_mod().write_value(EpBufMod::default());
        d.int_fg().write(|w| {
            w.set_transfer(true);
            w.set_setup_act(true);
        });
        enable_interrupts::<T>();
        critical_section::with(|cs| {
            *SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut() = [false; MAX_NR_EP];
            for state in DOUBLE_BUFFERED.borrow(cs).borrow_mut().iter_mut().flatten() {
                match state {
                    DoubleState::In { queue, lengths } => {
                        *queue = TxQueue::new();
                        *lengths = [0; 2];
                    }
                    DoubleState::Out { queue, lengths } => {
                        *queue = RxQueue::new();
                        *lengths = [0; 2];
                    }
                }
            }
        });
        for waker in &EP_WAKERS {
            waker.wake();
        }
    }

    // Disable the endpoint before resetting DATA0 / buffer 0, so DMA cannot
    // race with queue ownership. Queue and register updates are IRQ-masked.
    fn configure_double_buffered(&mut self, ep_addr: EndpointAddress, enabled: bool, stalled: bool) -> bool {
        let index = ep_addr.index();
        if index == 0 {
            return false;
        }
        critical_section::with(|cs| {
            let mut states = DOUBLE_BUFFERED.borrow(cs).borrow_mut();
            let d = T::dregs();
            match (ep_addr.direction(), states[index].as_mut()) {
                (Direction::In, Some(DoubleState::In { queue, lengths })) => {
                    d.ep_config().modify(|w| w.set_t_en(index - 1, false));
                    discard_completion::<T>(index, UsbToken::IN);
                    *queue = TxQueue::new();
                    *lengths = [0; 2];
                    d.ep_t_len(index).write(|w| w.set_len(0));
                    d.ep_tx_ctrl(index).write(|w| {
                        w.set_mask_uep_t_tog(EpTog::DATA0);
                        w.set_mask_uep_t_res(if stalled {
                            EpTxResponse::STALL
                        } else {
                            EpTxResponse::NAK
                        });
                    });
                    d.ep_buf_mod().modify(|w| w.set_buf_mod(index, true));
                    d.ep_config().modify(|w| w.set_t_en(index - 1, enabled));
                }
                (Direction::Out, Some(DoubleState::Out { queue, lengths })) => {
                    d.ep_config().modify(|w| w.set_r_en(index - 1, false));
                    discard_completion::<T>(index, UsbToken::OUT);
                    *queue = RxQueue::new();
                    *lengths = [0; 2];
                    d.ep_rx_ctrl(index).write(|w| {
                        w.set_mask_uep_r_tog(EpTog::DATA0);
                        w.set_mask_uep_r_res(if stalled {
                            EpRxResponse::STALL
                        } else {
                            EpRxResponse::NAK
                        });
                    });
                    d.ep_buf_mod().modify(|w| w.set_buf_mod(index, true));
                    d.ep_config().modify(|w| w.set_r_en(index - 1, enabled));
                    if enabled && !stalled {
                        arm_bulk_out::<T>(index);
                    }
                }
                _ => return false,
            }
            EP_WAKERS[index].wake();
            true
        })
    }
}

impl<'d, T: Instance> embassy_usb_driver::Bus for Bus<'d, T> {
    async fn enable(&mut self) {
        critical_section::with(|_| T::regs().ctrl().modify(|v| v.set_dev_pu_en(true)));
    }

    async fn disable(&mut self) {
        critical_section::with(|_| {
            T::regs().ctrl().modify(|w| w.set_dev_pu_en(false));
            self.bus_reset();
        });
    }

    async fn poll(&mut self) -> Event {
        // TODO: VBUS detection
        if !self.fake_power_on {
            self.fake_power_on = true;
            return Event::PowerDetected;
        }
        poll_fn(|cx| {
            BUS_WAKER.register(cx.waker());

            let r = T::regs();
            let flag = r.int_fg().read();

            if flag.bus_rst() {
                critical_section::with(|_| {
                    self.bus_reset();
                    r.int_fg().write(|w| w.set_bus_rst(true));
                    r.int_en().modify(|w| w.set_bus_rst(true));
                });
                Poll::Ready(Event::Reset)
            } else if flag.suspend() {
                let mis_st = r.mis_st().read();
                r.int_fg().write(|w| w.set_suspend(true));
                critical_section::with(|_| {
                    r.int_en().modify(|w| w.set_suspend(true));
                });
                if mis_st.suspend() {
                    Poll::Ready(Event::Suspend)
                } else {
                    Poll::Ready(Event::Resume)
                }
            } else {
                Poll::Pending
            }
        })
        .await
    }

    fn endpoint_set_enabled(&mut self, ep_addr: EndpointAddress, enabled: bool) {
        let index = ep_addr.index();
        if self.configure_double_buffered(ep_addr, enabled, false) {
            return;
        }

        critical_section::with(|cs| {
            SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut()[index] = false;
            match ep_addr.direction() {
                Direction::Out => {
                    T::dregs().ep_config().modify(|v| v.set_r_en(index - 1, false));
                    discard_completion::<T>(index, UsbToken::OUT);
                    T::dregs().ep_rx_ctrl(index).write(|v| {
                        v.set_mask_uep_r_tog(EpTog::DATA0);
                        v.set_mask_uep_r_res(EpRxResponse::NAK);
                        v.set_r_tog_auto(false);
                    });
                    T::dregs().ep_config().modify(|v| v.set_r_en(index - 1, enabled));
                }
                Direction::In => {
                    T::dregs().ep_config().modify(|v| v.set_t_en(index - 1, false));
                    discard_completion::<T>(index, UsbToken::IN);
                    T::dregs().ep_tx_ctrl(index).write(|v| {
                        v.set_mask_uep_t_tog(EpTog::DATA0);
                        v.set_mask_uep_t_res(EpTxResponse::NAK);
                        v.set_t_tog_auto(false);
                    });
                    T::dregs().ep_config().modify(|v| v.set_t_en(index - 1, enabled));
                }
            }
        });
        EP_WAKERS[ep_addr.index()].wake();
    }

    fn endpoint_set_stalled(&mut self, ep_addr: EndpointAddress, stalled: bool) {
        let index = ep_addr.index();
        critical_section::with(|cs| {
            let d = T::dregs();
            let enabled = index == 0
                || match ep_addr.direction() {
                    Direction::In => d.ep_config().read().t_en(index - 1),
                    Direction::Out => d.ep_config().read().r_en(index - 1),
                };
            if !enabled || self.configure_double_buffered(ep_addr, enabled, stalled) {
                return;
            }
            if index != 0 && !stalled {
                let status = d.int_st().read();
                let token = match ep_addr.direction() {
                    Direction::In => UsbToken::IN,
                    Direction::Out => UsbToken::OUT,
                };
                SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut()[index] =
                    d.int_fg().read().transfer() && status.endp() as usize == index && status.token() == token;
            }
            match ep_addr.direction() {
                Direction::In => d.ep_tx_ctrl(index).modify(|w| {
                    w.set_mask_uep_t_res(if stalled {
                        EpTxResponse::STALL
                    } else {
                        EpTxResponse::NAK
                    });
                    if !stalled {
                        w.set_mask_uep_t_tog(EpTog::DATA0);
                    }
                }),
                Direction::Out => d.ep_rx_ctrl(index).modify(|w| {
                    w.set_mask_uep_r_res(if stalled {
                        EpRxResponse::STALL
                    } else {
                        EpRxResponse::ACK
                    });
                    if !stalled {
                        w.set_mask_uep_r_tog(EpTog::DATA0);
                    }
                }),
            }
            EP_WAKERS[index].wake();
        });
    }

    fn endpoint_is_stalled(&mut self, ep_addr: EndpointAddress) -> bool {
        match ep_addr.direction() {
            Direction::In => T::dregs().ep_tx_ctrl(ep_addr.index()).read().mask_uep_t_res() == EpTxResponse::STALL,
            Direction::Out => T::dregs().ep_rx_ctrl(ep_addr.index()).read().mask_uep_r_res() == EpRxResponse::STALL,
        }
    }

    async fn remote_wakeup(&mut self) -> Result<(), Unsupported> {
        todo!()
    }
}

/// USB endpoint.
trait SealedInstance: crate::peripheral::RccPeripheral {
    fn regs() -> crate::pac::usbhs::Usb;
    fn dregs() -> crate::pac::usbhs::Usbd;
    fn hregs() -> crate::pac::usbhs::Usbh;
}

/// UsbHs peripheral instance
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType + 'static {
    /// Regular interrupt for this instance
    type Interrupt: interrupt::typelevel::Interrupt;
    /// Wakeup interrupt for this instance
    type WakeupInterrupt: interrupt::typelevel::Interrupt;
}

foreach_peripheral!(
    (usbhs, $inst:ident) => {
        use crate::peripherals;
        impl SealedInstance for peripherals::$inst {
            fn regs() -> crate::pac::usbhs::Usb {
                crate::pac::$inst
            }

            fn dregs() -> crate::pac::usbhs::Usbd {
                unsafe {
                    crate::pac::usbhs::Usbd::from_ptr(crate::pac::$inst.as_ptr())
                }
            }

            fn hregs() -> crate::pac::usbhs::Usbh {
                unsafe {
                    crate::pac::usbhs::Usbh::from_ptr(crate::pac::$inst.as_ptr())
                }
            }
        }

        impl Instance for peripherals::$inst {
            type Interrupt = crate::_generated::peripheral_interrupts::$inst::GLOBAL;
            type WakeupInterrupt = crate::_generated::peripheral_interrupts::$inst::WAKEUP;
        }
    };
);

pin_trait!(DmPin, Instance);
pin_trait!(DpPin, Instance);

#[cfg(all(test, not(target_os = "none")))]
#[path = "../../tests/usb-buffering/usbhs_tests.rs"]
mod tests;
