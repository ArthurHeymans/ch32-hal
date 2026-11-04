//! Compile the real USBHS driver against RAM-backed PAC registers.
//! This checks software transitions, not peripheral timing or DMA behavior.
#![allow(dead_code)]

pub use ch32_metapac as pac;

macro_rules! error {
    ($($args:tt)*) => { let _ = format_args!($($args)*); };
}
macro_rules! trace {
    ($($args:tt)*) => { let _ = format_args!($($args)*); };
}
macro_rules! unwrap {
    ($value:expr) => {
        $value.unwrap()
    };
}
macro_rules! foreach_peripheral {
    ($($args:tt)*) => {};
}
macro_rules! pin_trait {
    ($name:ident, $instance:ident) => {
        pub trait $name<T: $instance, const REMAP: u8> {}
    };
}

pub trait PeripheralType {}
pub struct Peri<'d, T>(core::marker::PhantomData<(&'d mut (), T)>);
impl<T> Peri<'_, T> {
    fn set_as_af_output(&self, _: gpio::AFType, _: gpio::Speed) {}
}
mod gpio {
    pub enum AFType {
        OutputPushPull,
    }
    pub enum Speed {
        High,
    }
}
mod peripheral {
    pub trait RccPeripheral {
        fn enable_and_reset() {}
    }
}
mod internal {
    pub fn delay_us(_: u32) {}
}
mod interrupt {
    pub mod typelevel {
        pub trait Interrupt {
            fn unpend() {}
            unsafe fn enable() {}
            fn disable() {}
        }
        pub trait Handler<T: Interrupt> {
            unsafe fn on_interrupt();
        }
        pub trait Binding<T: Interrupt, H: Handler<T>> {}
    }
}

#[path = "../../../src/usb/mod.rs"]
mod usb;
#[path = "../../../src/usbhs/mod.rs"]
mod usbhs;
