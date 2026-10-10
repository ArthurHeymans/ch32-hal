//! Two-packet queues shared by the USB drivers.
//!
//! Adapted from Embassy's STM32 USB-v1 double-buffer implementation.
//! Only one packet is advertised at a time. The ISR can hand off the second
//! buffer without waiting for the application, and completions remain unambiguous.

#[derive(Clone, Copy)]
pub(crate) struct TxQueue {
    queued: u8,
    next: u8,
}

impl TxQueue {
    pub(crate) const fn new() -> Self {
        Self { queued: 0, next: 0 }
    }

    pub(crate) fn free_buffer(&self) -> Option<usize> {
        (self.queued < 2).then_some(self.next as usize)
    }

    #[cfg(any(usbhs_v3, test))]
    pub(crate) fn next_packet(&self) -> Option<usize> {
        (self.queued != 0).then_some((self.next ^ (self.queued & 1)) as usize)
    }

    /// Call after filling free_buffer(). Returns whether to advertise it now.
    pub(crate) fn enqueue(&mut self) -> bool {
        assert!(self.queued < 2);
        self.queued += 1;
        self.next ^= 1;
        self.queued == 1
    }

    /// Returns whether another prepared buffer should be advertised.
    pub(crate) fn complete(&mut self) -> bool {
        if self.queued != 0 {
            self.queued -= 1;
        }
        self.queued != 0
    }
}

#[derive(Clone, Copy)]
pub(crate) struct RxQueue {
    ready: u8,
    head: u8,
    armed: bool,
}

impl RxQueue {
    pub(crate) const fn new() -> Self {
        Self {
            ready: 0,
            head: 0,
            armed: true,
        }
    }

    pub(crate) fn next_packet(&self) -> Option<usize> {
        (self.ready != 0).then_some(self.head as usize)
    }

    /// Buffer currently advertised to the peripheral.
    #[cfg(any(usbhs_v3, test))]
    pub(crate) fn active_buffer(&self) -> Option<usize> {
        self.armed.then_some((self.head ^ (self.ready & 1)) as usize)
    }

    fn arm_if_free(&mut self) -> bool {
        if !self.armed && self.ready < 2 {
            self.armed = true;
            true
        } else {
            false
        }
    }

    /// Returns whether to advertise another buffer after this completion.
    pub(crate) fn complete(&mut self) -> bool {
        if !self.armed {
            return false;
        }
        self.armed = false;
        self.ready += 1;
        self.arm_if_free()
    }

    /// Call after copying the packet. Returns whether to rearm reception.
    pub(crate) fn consume(&mut self) -> bool {
        assert!(self.ready != 0);
        self.ready -= 1;
        self.head ^= 1;
        self.arm_if_free()
    }
}

#[cfg(test)]
mod tests {
    use super::{RxQueue, TxQueue};

    #[test]
    fn transmit_fifo_and_backpressure() {
        let mut q = TxQueue::new();
        assert_eq!(q.next_packet(), None);
        assert_eq!(q.free_buffer(), Some(0));
        assert!(q.enqueue());
        assert_eq!(q.next_packet(), Some(0));
        assert_eq!(q.free_buffer(), Some(1));
        assert!(!q.enqueue());
        assert_eq!(q.free_buffer(), None);
        assert_eq!(q.next_packet(), Some(0));
        assert!(q.complete());
        assert_eq!(q.next_packet(), Some(1));
        assert_eq!(q.free_buffer(), Some(0));
        assert!(!q.enqueue());
        assert!(q.complete());
        assert_eq!(q.next_packet(), Some(0));
        assert!(!q.complete());
        assert!(!q.complete()); // discarded completion cannot underflow
        assert_eq!(q.next_packet(), None);
        assert_eq!(q.free_buffer(), Some(1));
        q = TxQueue::new();
        assert_eq!(q.free_buffer(), Some(0));
    }

    #[test]
    fn receive_fifo_and_backpressure() {
        let mut q = RxQueue::new();
        assert_eq!(q.active_buffer(), Some(0));
        assert_eq!(q.next_packet(), None);
        assert!(q.complete());
        assert_eq!(q.next_packet(), Some(0));
        assert_eq!(q.active_buffer(), Some(1));
        assert!(!q.complete());
        assert_eq!(q.active_buffer(), None);
        assert!(!q.complete()); // neither unread buffer can be overwritten
        assert!(q.consume());
        assert_eq!(q.next_packet(), Some(1));
        assert_eq!(q.active_buffer(), Some(0));
        assert!(!q.consume()); // buffer 0 is already advertised
        assert_eq!(q.next_packet(), None);
        assert!(q.complete());
        assert_eq!(q.next_packet(), Some(0));
        q = RxQueue::new();
        assert_eq!(q.active_buffer(), Some(0));
        assert_eq!(q.next_packet(), None);
    }

    #[test]
    fn transmit_buffers_match_hardware_selector() {
        let mut q = TxQueue::new();
        let mut buffers = [None; 2];
        let mut hardware = 0;
        let mut software = 0;
        let mut received = 0;
        // Vary packet lengths, including ZLPs. The pending second packet must
        // not overwrite the payload or length of the active DMA/PMA buffer.
        for packet in 0..100 {
            let buffer = q.free_buffer().unwrap();
            assert!(buffers[buffer].is_none());
            buffers[buffer] = Some((packet, [0, 3, 64, 512][packet % 4]));
            if q.enqueue() {
                software ^= 1;
            }
            if q.free_buffer().is_none() {
                assert_ne!(hardware, software);
                assert_eq!(q.next_packet(), Some(hardware));
                assert_eq!(
                    buffers[hardware].take(),
                    Some((received, [0, 3, 64, 512][received % 4]))
                );
                received += 1;
                hardware ^= 1;
                assert_eq!(hardware, software); // NAK until ISR handoff
                assert!(q.complete());
                software ^= 1;
            }
        }
        assert_eq!(q.next_packet(), Some(hardware));
        assert_eq!(
            buffers[hardware].take(),
            Some((received, [0, 3, 64, 512][received % 4]))
        );
        assert!(!q.complete());
        assert_eq!(buffers, [None; 2]);
    }

    #[test]
    fn receive_buffers_never_overwrite_unread_packets() {
        let mut q = RxQueue::new();
        let mut buffers = [None; 2];
        let mut hardware = 0;
        let mut software = 1;
        let mut received = 0;
        for packet in 0..100 {
            assert_ne!(hardware, software);
            assert_eq!(q.active_buffer(), Some(hardware));
            assert!(buffers[hardware].is_none());
            buffers[hardware] = Some(packet);
            hardware ^= 1;
            assert_eq!(hardware, software);
            if q.complete() {
                software ^= 1;
            } else {
                let head = q.next_packet().unwrap();
                // An overflow/retry does not consume the pending packet.
                assert_eq!(q.next_packet(), Some(head));
                assert_eq!(buffers[head].take(), Some(received));
                received += 1;
                assert!(q.consume());
                software ^= 1;
            }
        }
        let head = q.next_packet().unwrap();
        assert_eq!(buffers[head].take(), Some(received));
        assert!(!q.consume());
        assert_eq!(buffers, [None; 2]);
        assert_eq!(q.next_packet(), None);
    }

    #[test]
    fn receive_consumption_before_completion_keeps_buffer_order() {
        let mut q = RxQueue::new();
        for packet in 0..100 {
            assert_eq!(q.active_buffer(), Some(packet % 2));
            assert!(q.complete());
            assert_eq!(q.next_packet(), Some(packet % 2));
            assert!(!q.consume());
            assert_eq!(q.next_packet(), None);
        }
    }
}
