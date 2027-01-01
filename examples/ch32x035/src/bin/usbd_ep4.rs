//! Vendor-specific interrupt echo. Write up to 64 bytes to 0x01 and read them
//! back from 0x84. EP4 IN shares UEP0_DMA with the control endpoint.

#![no_std]
#![no_main]

use ch32_hal as hal;
use embassy_executor::Spawner;
use embassy_futures::join::join;
use embassy_usb::driver::{Direction, Endpoint, EndpointAddress, EndpointIn, EndpointOut};
use embassy_usb::{Builder, Config};
use hal::usb::EndpointDataBuffer64;
use hal::usbfs::Driver;
use hal::{bind_interrupts, peripherals};
use panic_halt as _;

bind_interrupts!(struct Irqs {
    USBFS => hal::usbfs::InterruptHandler<peripherals::USBFS>;
});

#[embassy_executor::main(entry = "qingke_rt::entry")]
async fn main(_spawner: Spawner) {
    let p = hal::init(hal::Config {
        rcc: hal::rcc::Config::SYSCLK_FREQ_48MHZ_HSI,
        ..Default::default()
    });

    // DMA order is EP0, EP4 IN, EP1 OUT, regardless of allocation order.
    let mut buffers: [EndpointDataBuffer64; 3] = core::array::from_fn(|_| EndpointDataBuffer64::default());
    let driver = Driver::new(p.USBFS, p.PC17, p.PC16, &mut buffers);
    let mut config = Config::new(0xc0de, 0xcafe);
    config.product = Some("CH32X035 EP4 echo");
    config.device_class = 0;
    config.device_sub_class = 0;
    config.device_protocol = 0;
    config.composite_with_iads = false;

    let mut config_descriptor = [0; 128];
    let mut bos_descriptor = [0; 64];
    let mut control_buf = [0; 64];
    let mut builder = Builder::new(
        driver,
        config,
        &mut config_descriptor,
        &mut bos_descriptor,
        &mut [],
        &mut control_buf,
    );
    let (mut rx, mut tx) = {
        let mut function = builder.function(0xff, 0, 0);
        let mut interface = function.interface();
        let mut alt = interface.alt_setting(0xff, 0, 0, None);
        let rx = alt.endpoint_interrupt_out(Some(EndpointAddress::from_parts(1, Direction::Out)), 64, 1);
        let tx = alt.endpoint_interrupt_in(Some(EndpointAddress::from_parts(4, Direction::In)), 64, 1);
        (rx, tx)
    };
    let mut usb = builder.build();
    let echo = async {
        let mut packet = [0; 64];
        loop {
            rx.wait_enabled().await;
            tx.wait_enabled().await;
            while let Ok(n) = rx.read_transfer(&mut packet).await {
                if tx.write_transfer(&packet[..n], false).await.is_err() {
                    break;
                }
            }
        }
    };
    join(usb.run(), echo).await;
}
