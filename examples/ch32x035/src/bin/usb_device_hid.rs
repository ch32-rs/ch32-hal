//! Polled USB HID keyboard example for the CH32X035.
//! Connect an active-low push button between PA7 and GND.
//! PA7 is available on both the WCH evaluation board and the WeAct CoreBoard.

#![no_std]
#![no_main]

use ch32_hal as hal;
use embassy_time::{Duration, Instant};
use hal::gpio::{Input, Pull};
use hal::usb::EndpointDataBuffer64;
use panic_halt as _;
use static_cell::StaticCell;
use usb_device::bus::UsbBusAllocator;
use usb_device::prelude::*;
use usbd_hid::descriptor::{KeyboardReport, KeyboardUsage, SerializedDescriptor};
use usbd_hid::hid_class::HIDClass;

#[qingke_rt::entry]
fn main() -> ! {
    let p = hal::init(hal::Config {
        rcc: hal::rcc::Config::SYSCLK_FREQ_48MHZ_HSI,
        ..Default::default()
    });
    let button = Input::new(p.PA7, Pull::Up);

    // One DMA buffer for EP0 and one for the keyboard interrupt IN endpoint.
    static BUFFERS: StaticCell<[EndpointDataBuffer64; 2]> = StaticCell::new();
    let buffers = BUFFERS.init_with(|| core::array::from_fn(|_| Default::default()));
    let bus = UsbBusAllocator::new(hal::usbfs::polling::Bus::new(p.USBFS, p.PC17, p.PC16, buffers));

    let mut keyboard = HIDClass::new_ep_in(&bus, KeyboardReport::desc(), 10);

    let mut usb = UsbDeviceBuilder::new(&bus, UsbVidPid(0xc0de, 0xcaf2))
        .strings(&[StringDescriptors::default().product("CH32X035 polled USB keyboard")])
        .unwrap()
        .max_packet_size_0(64)
        .unwrap()
        .build();

    let mut pressed = button.is_low();
    let mut changed_at = Instant::now();
    let mut last_report = None;

    loop {
        usb.poll(&mut [&mut keyboard]);

        // Consume host LED reports; this example has no keyboard LEDs.
        let _ = keyboard.pull_raw_report(&mut [0]);

        let now = Instant::now();
        if button.is_low() != pressed {
            pressed = !pressed;
            changed_at = now;
        }

        if usb.state() != UsbDeviceState::Configured {
            last_report = None;
            continue;
        }

        // Debounce without blocking USB polling, and retry if the endpoint is busy.
        if now - changed_at >= Duration::from_millis(15) && last_report != Some(pressed) {
            let mut report = KeyboardReport::default();
            if pressed {
                report.keycodes[0] = KeyboardUsage::KeyboardAa as u8;
            }

            if keyboard.push_input(&report).is_ok() {
                last_report = Some(pressed);
            }
        }
    }
}
