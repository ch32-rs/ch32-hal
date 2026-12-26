//! USB HID keyboard example for the CH32X035.
//! Connect an active-low push button between PA7 and GND.
//! PA7 is available on both the WCH evaluation board and the WeAct CoreBoard.

#![no_std]
#![no_main]

use ch32_hal as hal;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_time::Timer;
use embassy_usb::class::hid::device::{Config, HidWriter, RequestHandler, State};
use embassy_usb::class::hid::{HidBootProtocol, HidSubclass, KeyboardReport, ReportId};
use embassy_usb::control::OutResponse;
use hal::gpio::{Input, Pull};
use hal::usb::EndpointDataBuffer64;
use hal::{bind_interrupts, peripherals};
use panic_halt as _;

bind_interrupts!(struct Irqs {
    USBFS => hal::usbfs::InterruptHandler<peripherals::USBFS>;
});

struct KeyboardRequestHandler;

impl RequestHandler for KeyboardRequestHandler {
    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        // Accept the host's LED report; the example has no keyboard LEDs.
        match (id, data) {
            (ReportId::Out(0), [_]) => OutResponse::Accepted,
            _ => OutResponse::Rejected,
        }
    }
}

const PRESS_A: KeyboardReport = KeyboardReport {
    modifiers: 0,
    keycodes: [0x04, 0, 0, 0, 0, 0], // 'a'
};
const RELEASE: KeyboardReport = KeyboardReport {
    modifiers: 0,
    keycodes: [0; 6],
};

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) {
    let p = hal::init(hal::Config {
        rcc: hal::rcc::Config::SYSCLK_FREQ_48MHZ_HSI,
        ..Default::default()
    });
    let button = Input::new(p.PA7, Pull::Up);

    let mut buffers: [EndpointDataBuffer64; 2] = core::array::from_fn(|_| Default::default());
    let driver = hal::usbfs::Driver::new(p.USBFS, p.PC17, p.PC16, &mut buffers);

    let mut config = embassy_usb::Config::new(0xc0de, 0xcaf0);
    config.product = Some("CH32X035 USB keyboard");
    config.serial_number = Some("X035-HID-KEY");
    config.device_class = 0;
    config.device_sub_class = 0;
    config.device_protocol = 0;
    config.composite_with_iads = false;
    config.max_packet_size_0 = 64;

    let mut descriptors = [0; 128];
    let mut bos = [0; 64];
    let mut control = [0; 64];
    let mut state = State::new();
    let mut keyboard_request_handler = KeyboardRequestHandler;

    let mut builder = embassy_usb::Builder::new(driver, config, &mut descriptors, &mut bos, &mut [], &mut control);

    let mut writer = HidWriter::<_, 8>::new(
        &mut builder,
        &mut state,
        Config {
            report_descriptor: KeyboardReport::DESCRIPTOR,
            request_handler: Some(&mut keyboard_request_handler),
            poll_ms: 10,
            max_packet_size: 8,
            hid_subclass: HidSubclass::No,
            hid_boot_protocol: HidBootProtocol::None,
            interface_name: None,
        },
    );

    let mut usb = builder.build();

    let keys = async {
        loop {
            writer.ready().await;

            // Require a stable release, then a fresh stable press for every pulse.
            for pressed in [false, true] {
                let mut samples = 0;
                while samples < 3 {
                    Timer::after_millis(5).await;
                    samples = if button.is_low() == pressed { samples + 1 } else { 0 };
                }
            }

            if writer.write(&PRESS_A.to_bytes()).await.is_ok() {
                Timer::after_millis(20).await;
                let _ = writer.write(&RELEASE.to_bytes()).await;
            }
        }
    };

    join(usb.run(), keys).await;
}
