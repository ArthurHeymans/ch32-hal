use core::cell::UnsafeCell;
use core::future::Future;
use core::pin::pin;
use core::task::{Context, Waker};

use embassy_usb_driver::{Bus as _, Endpoint as _, EndpointIn as _, EndpointOut as _};

use super::*;

// PAC register enums deliberately do not implement Debug.
macro_rules! assert_eq {
    ($actual:expr, $expected:expr) => {
        assert!(
            $actual == $expected,
            "{} != {}",
            stringify!($actual),
            stringify!($expected)
        );
    };
}

// The PAC has real volatile accesses but RAM does not implement W1C or DMA.
// Tests explicitly inject flags/status and clear simulated W1C writes.
static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
struct Registers(UnsafeCell<[u32; 128]>);
// All accesses are protected by LOCK, held for the lifetime of each test.
unsafe impl Sync for Registers {}
static REGISTERS: Registers = Registers(UnsafeCell::new([0; 128]));
struct Mock;
struct Irq;
impl crate::PeripheralType for Mock {}
impl crate::peripheral::RccPeripheral for Mock {}
impl crate::interrupt::typelevel::Interrupt for Irq {}
impl SealedInstance for Mock {
    fn regs() -> crate::pac::usbhs::Usb {
        unsafe { crate::pac::usbhs::Usb::from_ptr(REGISTERS.0.get().cast()) }
    }
    fn dregs() -> crate::pac::usbhs::Usbd {
        unsafe { crate::pac::usbhs::Usbd::from_ptr(REGISTERS.0.get().cast()) }
    }
    fn hregs() -> crate::pac::usbhs::Usbh {
        unsafe { crate::pac::usbhs::Usbh::from_ptr(REGISTERS.0.get().cast()) }
    }
}
impl Instance for Mock {
    type Interrupt = Irq;
    type WakeupInterrupt = Irq;
}

fn bus() -> (std::sync::MutexGuard<'static, ()>, Bus<'static, Mock>) {
    let lock = LOCK.lock().unwrap_or_else(|e| e.into_inner());
    unsafe { *REGISTERS.0.get() = [0; 128] };
    critical_section::with(|cs| {
        *DOUBLE_BUFFERED.borrow(cs).borrow_mut() = [None; MAX_NR_EP];
        *SINGLE_TOGGLE_RESET.borrow(cs).borrow_mut() = [false; MAX_NR_EP];
    });
    enable_interrupts::<Mock>();
    (
        lock,
        Bus {
            _phantom: PhantomData,
            fake_power_on: true,
        },
    )
}

fn endpoint<'a, D: Dir>(buffer: &'a mut EndpointDataBuffer<64>, dir: Direction) -> Endpoint<'a, Mock, D, 64> {
    Endpoint::new(
        EndpointInfo {
            addr: EndpointAddress::from_parts(1, dir),
            ep_type: EndpointType::Bulk,
            max_packet_size: 64,
            interval_ms: 0,
        },
        EndpointData {
            max_packet_size: 64,
            buffer,
        },
        None,
    )
}

fn poll<F: Future>(future: core::pin::Pin<&mut F>) -> Poll<F::Output> {
    future.poll(&mut Context::from_waker(Waker::noop()))
}

fn completion(token: UsbToken, len: u16) {
    let mut status = crate::pac::usbhs::regs::IntSt::default();
    status.set_endp(1);
    status.set_token(token);
    status.set_tog_ok(true);
    unsafe {
        core::ptr::write_volatile(Mock::regs().int_st().as_ptr(), status);
        core::ptr::write_volatile(Mock::regs().rx_len().as_ptr(), len);
    }
    Mock::regs().int_fg().write(|w| w.set_transfer(true));
}

#[test]
fn unexpected_transfer_tokens_and_fifo_overflow_are_acknowledged() {
    for token in [UsbToken::SETUP, UsbToken::SOF] {
        let (_lock, _bus) = bus();
        completion(token, 0);
        Mock::regs().int_fg().write(|w| {
            w.set_transfer(true);
            w.set_fifo_ov(true);
        });
        // Used to assert/panic, halting the whole bridge.
        unsafe { <InterruptHandler<Mock> as interrupt::typelevel::Handler<Irq>>::on_interrupt() };
        // No endpoint completed: the transfer source stays enabled, and the
        // last write is the transfer W1C acknowledge.
        assert!(Mock::regs().int_en().read().transfer());
        let flags = Mock::regs().int_fg().read();
        assert!(flags.transfer() && !flags.fifo_ov());
    }
}

#[test]
fn simultaneous_reset_masks_all_sources_until_bus_poll() {
    let (_lock, mut bus) = bus();
    Mock::regs().int_fg().write(|w| {
        w.set_bus_rst(true);
        w.set_transfer(true);
        w.set_setup_act(true);
        w.set_suspend(true);
    });
    unsafe { <InterruptHandler<Mock> as interrupt::typelevel::Handler<Irq>>::on_interrupt() };
    assert_eq!(Mock::regs().int_en().read().0, 0);
    assert!(Mock::regs().int_fg().read().transfer());

    let mut buffer = EndpointDataBuffer::default();
    let mut ep: Endpoint<'_, Mock, In, 64> = endpoint(&mut buffer, Direction::In);
    bus.endpoint_set_enabled(ep.info().addr, true);
    let mut write = pin!(ep.write(b"test"));
    assert!(matches!(
        poll(write.as_mut()),
        Poll::Ready(Err(embassy_usb_driver::EndpointError::Disabled))
    ));
    assert_eq!(Mock::regs().int_en().read().0, 0);

    let mut reset = pin!(bus.poll());
    assert!(matches!(poll(reset.as_mut()), Poll::Ready(Event::Reset)));
    let enabled = Mock::regs().int_en().read();
    assert!(enabled.bus_rst() && enabled.transfer() && enabled.setup_act() && enabled.suspend() && enabled.fifo_ov());
}

#[test]
fn single_in_waits_for_halt_and_rearms_pending_write_on_clear() {
    let (_lock, mut bus) = bus();
    let d = Mock::dregs();
    let mut buffer = EndpointDataBuffer::default();
    let mut ep: Endpoint<'_, Mock, In, 64> = endpoint(&mut buffer, Direction::In);
    let addr = ep.info().addr;
    bus.endpoint_set_enabled(addr, true);
    bus.endpoint_set_stalled(addr, true);
    let mut write = pin!(ep.write(b"test"));
    assert!(poll(write.as_mut()).is_pending());
    assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_res(), EpTxResponse::STALL);
    assert_eq!(d.ep_t_len(1).read().len(), 0);
    bus.endpoint_set_stalled(addr, false);
    assert!(poll(write.as_mut()).is_pending());
    assert_eq!(d.ep_t_len(1).read().len(), 4);
    assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_res(), EpTxResponse::ACK);
    bus.endpoint_set_stalled(addr, true);
    assert!(poll(write.as_mut()).is_pending());
    assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_res(), EpTxResponse::STALL);
    bus.endpoint_set_stalled(addr, false);
    assert!(poll(write.as_mut()).is_pending());
    assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_res(), EpTxResponse::ACK);
    assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_tog(), EpTog::DATA0);
    completion(UsbToken::IN, 0);
    assert!(matches!(poll(write.as_mut()), Poll::Ready(Ok(()))));
    assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_tog(), EpTog::DATA1);
}

#[test]
fn single_out_waits_for_clear_and_preserves_stall_on_completion() {
    let (_lock, mut bus) = bus();
    let d = Mock::dregs();
    let mut buffer = EndpointDataBuffer::default();
    buffer.write_volatile(b"test");
    let mut ep: Endpoint<'_, Mock, Out, 64> = endpoint(&mut buffer, Direction::Out);
    let addr = ep.info().addr;
    bus.endpoint_set_enabled(addr, true);
    bus.endpoint_set_stalled(addr, true);
    let mut received = [0; 64];
    let mut read = pin!(ep.read(&mut received));
    assert!(poll(read.as_mut()).is_pending());
    assert_eq!(d.ep_rx_ctrl(1).read().mask_uep_r_res(), EpRxResponse::STALL);
    bus.endpoint_set_stalled(addr, false);
    assert!(poll(read.as_mut()).is_pending());
    assert_eq!(d.ep_rx_ctrl(1).read().mask_uep_r_res(), EpRxResponse::ACK);
    completion(UsbToken::OUT, 4);
    bus.endpoint_set_stalled(addr, true);
    assert!(matches!(poll(read.as_mut()), Poll::Ready(Ok(4))));
    assert_eq!(d.ep_rx_ctrl(1).read().mask_uep_r_res(), EpRxResponse::STALL);
}

#[test]
fn clear_halt_with_pending_completion_keeps_next_toggle_data0() {
    let (_lock, mut bus) = bus();
    let d = Mock::dregs();
    for dir in [Direction::In, Direction::Out] {
        let addr = EndpointAddress::from_parts(1, dir);
        bus.endpoint_set_enabled(addr, true);
        Mock::regs().int_fg().write_value(Default::default());
        completion(
            if dir == Direction::In {
                UsbToken::IN
            } else {
                UsbToken::OUT
            },
            0,
        );
        bus.endpoint_set_stalled(addr, true);
        bus.endpoint_set_stalled(addr, false);
        let mut buffer = EndpointDataBuffer::default();
        // Exercise completion helpers directly: the packet was already armed.
        let mut ep: Endpoint<'_, Mock, In, 64> = endpoint(&mut buffer, dir);
        if dir == Direction::In {
            let mut transfer = pin!(ep.data_in_transfer());
            assert!(matches!(poll(transfer.as_mut()), Poll::Ready(Ok(()))));
            assert_eq!(d.ep_tx_ctrl(1).read().mask_uep_t_tog(), EpTog::DATA0);
        } else {
            let mut received = [0; 64];
            let mut transfer = pin!(ep.data_out(&mut received));
            assert!(matches!(poll(transfer.as_mut()), Poll::Ready(Ok(0))));
            assert_eq!(d.ep_rx_ctrl(1).read().mask_uep_r_tog(), EpTog::DATA0);
        }
        Mock::regs().int_fg().write_value(Default::default());
    }
}
