use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::fmt::Write;
use std::path::PathBuf;
use std::{env, fs};

use ch32_metapac::metadata::{ALL_CHIPS, ALL_PERIPHERAL_NAMES, ALL_PERIPHERAL_VERSIONS, METADATA};
use proc_macro2::TokenStream;
use quote::{format_ident, quote};

/// Chip cfgs for a HAL feature or a metapac chip name: the part (`ch32v203`),
/// the family (`ch32v2`), the Qingke core, the H4 hart and, on CH32 parts, the
/// density class (`d8c`). Cargo feature variables spell `-` as `_`, and metapac
/// names the H4 harts `-qingke-v3f`/`-qingke-v5f`.
fn chip_cfgs(chip: &str) -> Vec<String> {
    let chip = chip.to_ascii_lowercase().replace('_', "-").replace("-qingke-", "-");
    let (part, family) = if chip.starts_with("ch32") {
        (&chip[..8], &chip[..6])
    } else {
        // ch641, ch643
        (&chip[..5], &chip[..5])
    };
    let core = match family {
        "ch32v0" | "ch32m0" | "ch641" => "qingke_v2",
        "ch32v1" | "ch32v4" => "qingke_v3",
        _ => "qingke_v4", // v4b, v4c, v4f
    };
    let mut cfgs = vec![part.to_string(), family.to_string(), core.to_string()];

    // A V5F image cannot own the SysTick time driver: its counter interrupts
    // through vector 13, which `qingke-rt` does not expose.
    if chip.ends_with("-v5f") {
        cfgs.push("qingke_v5f".to_string());
    }

    // D(ensity) 6 (2^6) or 8 (2^8), then C(onnectivity) or W(ireless).
    // X035 (USBPD connectivity) is left out.
    if chip.starts_with("ch32") {
        let density = match chip.as_bytes()[9] {
            b'6' | b'7' | b'8' => Some("d6"),
            b'b' | b'c' => Some("d8"),
            _ => None, // undocumented
        };
        let subtype = match &chip[6..8] {
            "03" => Some(""),
            "05" | "07" | "17" => Some("c"),
            "08" => Some("w"),
            _ => None,
        };
        if let (Some(density), Some(subtype)) = (density, subtype) {
            cfgs.push(format!("{density}{subtype}"));
        }
    }
    cfgs
}

fn main() {
    let out_dir = PathBuf::from(env::var("OUT_DIR").unwrap());

    // Check chip name feature flags
    let chip_name = match env::vars()
        .map(|(a, _)| a)
        .filter(|x| x.starts_with("CARGO_FEATURE_CH32") || x.starts_with("CARGO_FEATURE_CH6"))
        .get_one()
    {
        Ok(x) => x,
        Err(GetOneError::None) => panic!("No ch32xx/ch6xx Cargo feature enabled"),
        Err(GetOneError::Multiple) => panic!("Multiple ch32xx/ch6xx Cargo features enabled"),
    }
    .strip_prefix("CARGO_FEATURE_")
    .unwrap()
    .to_ascii_lowercase();

    let selected = chip_cfgs(&chip_name);
    let chip_family = selected[1].clone();
    for cfg in &selected {
        println!("cargo:rustc-cfg={cfg}");
    }

    // Declare every cfg the generated metadata can set on any chip, so
    // `unexpected_cfgs` still catches misspelled gates that are inactive here.
    let declared: BTreeSet<String> = ALL_CHIPS
        .iter()
        .copied()
        .chain([chip_name.as_str()])
        .flat_map(chip_cfgs)
        .chain(ALL_PERIPHERAL_VERSIONS.iter().flat_map(|(kind, versions)| {
            std::iter::once(kind.to_string()).chain(versions.iter().map(move |version| format!("{kind}_{version}")))
        }))
        .chain(
            ALL_PERIPHERAL_NAMES
                .iter()
                .map(|name| format!("peri_{}", name.to_ascii_lowercase())),
        )
        .chain(
            ALL_PERIPHERAL_NAMES
                .iter()
                .filter(|name| name.starts_with("TIM"))
                .map(|name| format!("time_driver_{}", name.to_ascii_lowercase())),
        )
        .chain(["time_driver_timer".to_string()])
        .collect();
    for cfg in &declared {
        println!("cargo:rustc-check-cfg=cfg({cfg})");
    }

    // Add peripheral cfg flags on the fly
    //
    // `i2s` and `i2s_spi2`/`i2s_spi3`: the v3 SPI blocks that also work as I2S, told by their I2S
    // word-select (WS) pin. The CH32V4x7 SPI is another register block (`spi_v4x7`).
    println!("cargo:rustc-check-cfg=cfg(i2s, i2s_spi2, i2s_spi3)");
    for p in METADATA.peripherals {
        if let Some(r) = &p.registers {
            println!("cargo:rustc-cfg={}", r.kind);
            println!("cargo:rustc-cfg={}_{}", r.kind, r.version);
            if r.kind == "spi" && r.version == "v3" && p.pins.iter().any(|pin| pin.signal == "WS") {
                println!("cargo:rustc-cfg=i2s");
                println!("cargo:rustc-cfg=i2s_{}", p.name.to_ascii_lowercase());
            }
        }
    }

    // Whether the pinned PAC already carries an `Mco` enum for RCC_CFGR0.MCO.
    // rcc_v1 and rcc_v4x7 got it later than the others, so `src/rcc/mco.rs`
    // falls back to a local enum when this is unset. The probe reads the
    // generated IR, not the register file, so it tracks the PAC revision for
    // free and drops the fallback once the data catches up.
    println!("cargo:rustc-check-cfg=cfg(ch32_mco_enum)");
    println!("cargo:rustc-check-cfg=cfg(ch32_data_h4_mco_pin)");
    // The RCC loop below sets `mco` on chips with an MCO pin.
    println!("cargo:rustc-check-cfg=cfg(mco)");
    if METADATA
        .peripherals
        .iter()
        .filter_map(|p| p.registers.as_ref())
        .filter(|r| r.kind == "rcc")
        .flat_map(|r| r.ir.fieldsets)
        .flat_map(|fs| fs.fields)
        .any(|f| f.name == "mco" && f.enumm == Some("Mco"))
    {
        println!("cargo:rustc-cfg=ch32_mco_enum");
    }

    let mut gpio_lines = 16;
    match &*chip_family {
        "ch32v0" | "ch32m0" => {
            gpio_lines = 8;
        }
        "ch32x0" => {
            gpio_lines = 24;
        }
        "ch643" => {
            gpio_lines = 24;
        }
        _ => {}
    }

    // ========
    // Generate singletons
    let mut singletons: Vec<String> = Vec::new();
    for p in METADATA.peripherals {
        if let Some(r) = &p.registers {
            println!("cargo:rustc-cfg=peri_{}", p.name.to_ascii_lowercase());
            match r.kind {
                // Generate singletons per pin, not per port
                "gpio" => {
                    let port_letter: &str = p.name.strip_prefix("GPIO").unwrap();
                    for pin_num in 0..gpio_lines {
                        singletons.push(format!("P{}{}", port_letter, pin_num));
                    }
                }

                // No singleton for these, the HAL handles them specially.
                "exti" => {}

                // We *shouldn't* have singletons for these, but the HAL currently requires
                // singletons, for using with RccPeripheral to enable/disable clocks to them.
                "rcc" => {
                    for pin in p.pins {
                        if pin.signal.starts_with("MCO") {
                            let name = pin.signal.replace('_', "").to_string();
                            if !singletons.contains(&name) {
                                println!("cargo:rustc-cfg={}", name.to_ascii_lowercase());
                                singletons.push(name);
                            }
                        }
                    }
                    singletons.push(p.name.to_string());
                }
                // "dma" => {}

                // For other peripherals, one singleton per peri
                _ => singletons.push(p.name.to_string()),
            }
        }
    }

    // One singleton per EXTI line
    for pin_num in 0..gpio_lines {
        singletons.push(format!("EXTI{}", pin_num));
    }

    // One singleton per DMA channel
    for c in METADATA.dma_channels {
        singletons.push(c.name.to_string());
    }

    let mut pin_set = std::collections::HashSet::new();
    for p in METADATA.peripherals {
        for pin in p.pins {
            pin_set.insert(pin.pin);
        }
    }

    // ========
    // Handle time-driver-XXXX features.

    let time_driver = match env::vars()
        .map(|(a, _)| a)
        .filter(|x| x.starts_with("CARGO_FEATURE_TIME_DRIVER_"))
        .get_one()
    {
        Ok(x) => Some(
            x.strip_prefix("CARGO_FEATURE_TIME_DRIVER_")
                .unwrap()
                .to_ascii_lowercase(),
        ),
        Err(GetOneError::None) => None,
        Err(GetOneError::Multiple) => panic!("Multiple ch32xx Cargo features enabled"),
    };

    let supports_time_driver = |name: &str| {
        METADATA.peripherals.iter().any(|p| {
            p.name == name
                && p.registers
                    .as_ref()
                    .is_some_and(|r| r.kind == "timer" && matches!(r.block, "ADTM" | "GPTM" | "GPTM32"))
        })
    };
    let time_driver_singleton = match time_driver.as_ref().map(|x| x.as_ref()) {
        None => "",
        Some("tim1") => "TIM1",
        Some("tim2") => "TIM2",
        Some("tim3") => "TIM3",
        Some("tim4") => "TIM4",
        Some("tim5") => "TIM5",
        // TIM6 and TIM7 are BCTM
        Some("tim8") => "TIM8",
        Some("tim9") => "TIM9",
        Some("tim10") => "TIM10",
        Some("any") => {
            [
                "TIM5", "TIM4", "TIM3", "TIM2", // GP16 / GP32
                "TIM10", "TIM9", "TIM8", "TIM1", //ADV
            ]
            .iter()
            .find(|tim| supports_time_driver(tim))
            .expect("time-driver-any requested, but the chip has no supported timer")
        }
        _ => panic!("unknown time_driver {:?}", time_driver),
    };

    if chip_family == "ch32v4" && !time_driver_singleton.is_empty() {
        panic!("CH32V4x7 TIM time drivers are not supported yet; use the default SysTick driver");
    }

    let embassy = env::var_os("CARGO_FEATURE_EMBASSY").is_some();
    if chip_name.ends_with("_v5f") && embassy && time_driver_singleton.is_empty() {
        panic!("a CH32H4 V5F image cannot use the SysTick time driver; enable a time-driver-timN feature");
    }

    if !time_driver_singleton.is_empty() {
        assert!(
            supports_time_driver(time_driver_singleton),
            "unsupported time-driver timer: {time_driver_singleton}"
        );
        println!("cargo:rustc-cfg=time_driver_{}", time_driver_singleton.to_lowercase());
        println!("cargo:rustc-cfg=time_driver_timer");
    }

    // ========
    // Write singletons

    // _generated.rs
    let mut g = TokenStream::new();

    let singleton_tokens: Vec<_> = singletons.iter().map(|s| format_ident!("{}", s)).collect();

    g.extend(quote! {
        crate::peripherals_definition!(#(#singleton_tokens),*);
    });

    let singleton_tokens: Vec<_> = singletons
        .iter()
        // .filter(|s| *s != &time_driver_singleton.to_string())
        .map(|s| format_ident!("{}", s))
        .collect();

    g.extend(quote! {
        crate::peripherals_struct!(#(#singleton_tokens),*);
    });

    // ========
    // Generate interrupt declarations
    let mut irqs = Vec::new();
    for irq in METADATA.interrupts {
        irqs.push(format_ident!("{}", irq.name));
    }

    g.extend(quote! {
        crate::interrupt_mod!(
            #(
                #irqs,
            )*
        );
    });

    // The time driver listens to the selected timer's update (`UP`) and
    // capture/compare (`CC`) events. On some families those are separate
    // vectors, on others (V1/V2/V3, H4's `GLOBAL`) they share one, so collect
    // the distinct interrupt names instead of binding one handler per signal.
    if !time_driver_singleton.is_empty() {
        let p = METADATA
            .peripherals
            .iter()
            .find(|p| p.name == time_driver_singleton)
            .unwrap_or_else(|| panic!("{} is not a peripheral on this chip", time_driver_singleton));

        let irqs: BTreeSet<_> = p
            .interrupts
            .iter()
            .filter(|irq| matches!(irq.signal, "UP" | "CC" | "GLOBAL"))
            .map(|irq| irq.interrupt.to_ascii_uppercase())
            .collect();
        assert!(
            !irqs.is_empty(),
            "{} has no time driver interrupts",
            time_driver_singleton
        );

        g.extend(irqs.iter().map(|irq| {
            let irq = format_ident!("{}", irq);
            quote! {
                #[cfg(all(feature = "rt", feature = "embassy"))]
                #[qingke_rt::interrupt]
                fn #irq() {
                    crate::embassy::time_driver_impl::on_interrupt()
                }
            }
        }));
    }

    // ========
    // Extract the rcc registers
    // let rcc_registers = METADATA
    //     .peripherals
    //     .iter()
    //     .filter_map(|p| p.registers.as_ref())
    //     .find(|r| r.kind == "rcc")
    //     .unwrap();

    // ========
    // Generate RccPeripheral and RemapPeripheral impls
    for p in METADATA.peripherals {
        if !singletons.contains(&p.name.to_string()) {
            continue;
        }
        let pname = format_ident!("{}", p.name);

        if let Some(rcc) = &p.rcc {
            let en = rcc.enable.as_ref().unwrap();

            let rst = match &rcc.reset {
                Some(rst) => {
                    let rst_reg = format_ident!("{}", rst.register.to_ascii_lowercase());
                    let set_rst_field = format_ident!("set_{}", rst.field.to_ascii_lowercase());
                    quote! {
                        crate::pac::RCC.#rst_reg().modify(|w| w.#set_rst_field(true));
                        crate::pac::RCC.#rst_reg().modify(|w| w.#set_rst_field(false));
                    }
                }
                None => TokenStream::new(),
            };

            // let ptype = if let Some(reg) = &p.registers { reg.kind } else { "" };

            let en_reg = format_ident!("{}", en.register.to_ascii_lowercase());
            let set_en_field = format_ident!("set_{}", en.field.to_ascii_lowercase());

            let clk = format_ident!("{}", rcc.bus_clock.to_ascii_lowercase());

            g.extend(quote! {
                impl crate::peripheral::SealedRccPeripheral for peripherals::#pname {
                    fn frequency() -> crate::time::Hertz {
                        crate::rcc::clocks().#clk
                    }
                    fn enable_and_reset_with_cs(_cs: critical_section::CriticalSection) {
                        crate::pac::RCC.#en_reg().modify(|w| w.#set_en_field(true));
                        #rst
                    }
                    fn disable_with_cs(_cs: critical_section::CriticalSection) {
                        crate::pac::RCC.#en_reg().modify(|w| w.#set_en_field(false));
                    }
                }

                impl crate::peripheral::RccPeripheral for peripherals::#pname {}
            });
        }

        if let Some(remap) = &p.remap {
            let remap_reg = format_ident!("{}", remap.register.to_ascii_lowercase());
            let set_remap_field = format_ident!("set_{}", remap.field.to_ascii_lowercase());

            g.extend(quote! {
                impl crate::peripheral::SealedRemapPeripheral for peripherals::#pname {
                    fn set_remap(remap: u8) {
                        crate::pac::AFIO.#remap_reg().modify(|w| w.#set_remap_field(unsafe { core::mem::transmute(remap) }));
                    }
                }

                impl crate::peripheral::RemapPeripheral for peripherals::#pname {}
            });
        }

        // TODO
        if let Some(regs) = &p.registers {
            let kind = regs.kind.to_string();

            if ["i2c"].contains(&&*kind) {
                g.extend(quote! {
                    //
                })
            }
        }
    }

    // ========
    // Generate fns to enable GPIO, DMA in RCC
    for kind in ["dma", "gpio"] {
        let mut gg = TokenStream::new();

        for p in METADATA.peripherals {
            if p.registers.is_some() && p.registers.as_ref().unwrap().kind == kind {
                if let Some(rcc) = &p.rcc {
                    let en = rcc.enable.as_ref().unwrap();
                    let en_reg = format_ident!("{}", en.register.to_ascii_lowercase());
                    let set_en_field = format_ident!("set_{}", en.field.to_ascii_lowercase());

                    gg.extend(quote! {
                        crate::pac::RCC.#en_reg().modify(|w| w.#set_en_field(true));
                    })
                }
            }
        }

        let fname = format_ident!("init_{}", kind);
        g.extend(quote! {
            pub unsafe fn #fname(){
                #gg
            }
        })
    }

    // ========
    // Generate pin_trait_impl!
    //
    // One row per (kind, signal). The whole table is built unconditionally and
    // the entries whose driver module this chip does not compile are removed
    // afterwards, so the list of modules is written once instead of wrapping
    // half the table in `if`.
    let h4 = chip_family == "ch32h4";
    let v4 = chip_family == "ch32v4";
    let mut pin_signals: HashMap<(&str, &str), TokenStream> = [
        // Compiled on every family, H4 included: `pub mod usart` is ungated
        // (H4's block is `usart_h4`), and the timer and I2C drivers were brought
        // back onto H4 once their register layouts checked out (`i2c` is
        // `version: v3` there).
        // PIOC drives one external pin per IO channel; the firmware picks
        // which of the muxed pins it uses.
        (("pioc", "IO0"), quote!(crate::pioc::Io0Pin)),
        (("pioc", "IO1"), quote!(crate::pioc::Io1Pin)),
        (("usart", "TX"), quote!(crate::usart::TxPin)),
        (("usart", "RX"), quote!(crate::usart::RxPin)),
        (("usart", "CTS"), quote!(crate::usart::CtsPin)),
        (("usart", "RTS"), quote!(crate::usart::RtsPin)),
        (("usart", "CK"), quote!(crate::usart::CkPin)),
        (("timer", "CH1"), quote!(crate::timer::Channel1Pin)),
        (("timer", "CH1N"), quote!(crate::timer::Channel1ComplementaryPin)),
        (("timer", "CH2"), quote!(crate::timer::Channel2Pin)),
        (("timer", "CH2N"), quote!(crate::timer::Channel2ComplementaryPin)),
        (("timer", "CH3"), quote!(crate::timer::Channel3Pin)),
        (("timer", "CH3N"), quote!(crate::timer::Channel3ComplementaryPin)),
        (("timer", "CH4"), quote!(crate::timer::Channel4Pin)),
        (("timer", "CH4N"), quote!(crate::timer::Channel4ComplementaryPin)),
        (("timer", "ETR"), quote!(crate::timer::ExternalTriggerPin)),
        (("timer", "BKIN"), quote!(crate::timer::BreakInputPin)),
        // I2C on CH32H4 is `version: v3` (same register layout as V2/V3), so
        // the V3 driver applies as-is — keep its pin trait impls.
        (("i2c", "SDA"), quote!(crate::i2c::SdaPin)),
        (("i2c", "SCL"), quote!(crate::i2c::SclPin)),
        (("i3c", "SDA"), quote!(crate::i3c::SdaPin)),
        (("i3c", "SCL"), quote!(crate::i3c::SclPin)),
        // H4's SDIO block is `version: v4x7`, so the V4x7 driver applies; the
        // driver only swaps the PCFR group remap for per-pin AF numbers.
        (("sdio", "CK"), quote!(crate::sdio::CkPin)),
        (("sdio", "CMD"), quote!(crate::sdio::CmdPin)),
        (("sdio", "D0"), quote!(crate::sdio::D0Pin)),
        (("sdio", "D1"), quote!(crate::sdio::D1Pin)),
        (("sdio", "D2"), quote!(crate::sdio::D2Pin)),
        (("sdio", "D3"), quote!(crate::sdio::D3Pin)),
        (("sdio", "D4"), quote!(crate::sdio::D4Pin)),
        (("sdio", "D5"), quote!(crate::sdio::D5Pin)),
        (("sdio", "D6"), quote!(crate::sdio::D6Pin)),
        (("sdio", "D7"), quote!(crate::sdio::D7Pin)),
        (("sdio", "D8"), quote!(crate::sdio::D8Pin)),
        (("otg", "DP"), quote!(crate::otg_fs::DpPin)),
        (("otg", "DM"), quote!(crate::otg_fs::DmPin)),
        // H4's USBFS (`kind: usbfs`, version `h4`) is the same device block as
        // OTG FS, so `crate::usbfs` points at the OTG-v2 driver there.
        (("usbfs", "DP"), quote!(crate::usbfs::DpPin)),
        (("usbfs", "DM"), quote!(crate::usbfs::DmPin)),
        (("usb", "DP"), quote!(crate::usbfs::DpPin)),
        (("usb", "DM"), quote!(crate::usbfs::DmPin)),
        (("usbd", "DP"), quote!(crate::usbd::DpPin)),
        (("usbd", "DM"), quote!(crate::usbd::DmPin)),
        (("spi", "MISO"), quote!(crate::spi::MisoPin)),
        (("spi", "SCK"), quote!(crate::spi::SckPin)),
        (("spi", "MOSI"), quote!(crate::spi::MosiPin)),
        (("spi", "NSS"), quote!(crate::spi::CsPin)),
        // I2S signals of the SPI blocks that work as I2S; the loop below keeps them for those blocks
        // only (the `i2s` cfg above).
        (("spi", "WS"), quote!(crate::i2s::WsPin)),
        (("spi", "CK"), quote!(crate::i2s::CkPin)),
        (("spi", "SD"), quote!(crate::i2s::SdPin)),
        (("spi", "MCK"), quote!(crate::i2s::MckPin)),
        (("can", "TX"), quote!(crate::can::TxPin)),
        (("can", "RX"), quote!(crate::can::RxPin)),
        // H4's `usbhs_h4` block keeps the V4x7 layout and reuses that driver.
        (("usbhs", "DP"), quote!(crate::usbhs::DpPin)),
        (("usbhs", "DM"), quote!(crate::usbhs::DmPin)),
        // H4 gigabit Ethernet. FV3x also uses the `emac` kind, so these rows
        // are removed below unless the chip is H4.
        (("emac", "RGMII_GTXC"), quote!(crate::eth::GtxcPin)),
        (("emac", "RGMII_TXEN"), quote!(crate::eth::TxEnPin)),
        (("emac", "RGMII_TXD0"), quote!(crate::eth::Txd0Pin)),
        (("emac", "RGMII_TXD1"), quote!(crate::eth::Txd1Pin)),
        (("emac", "RGMII_TXD2"), quote!(crate::eth::Txd2Pin)),
        (("emac", "RGMII_TXD3"), quote!(crate::eth::Txd3Pin)),
        (("emac", "RGMII_RXC"), quote!(crate::eth::RxcPin)),
        (("emac", "RGMII_RXDV"), quote!(crate::eth::RxdvPin)),
        (("emac", "RGMII_RD0"), quote!(crate::eth::Rd0Pin)),
        (("emac", "RGMII_RD1"), quote!(crate::eth::Rd1Pin)),
        (("emac", "RGMII_RD2"), quote!(crate::eth::Rd2Pin)),
        (("emac", "RGMII_RD3"), quote!(crate::eth::Rd3Pin)),
        (("emac", "MDC"), quote!(crate::eth::MdcPin)),
        (("emac", "MDIO"), quote!(crate::eth::MdioPin)),
        // MCO belongs to the RCC singleton, so it uses its own impl macro
        // below instead of the instance-parameterised pin trait.
        (("rcc", "MCO"), quote!(crate::rcc::McoPin)),
    ]
    .into();

    // WCH USBFS (`kind: usb`) has four register layouts: v1fs / v2fs / l1fs /
    // x0fs (see ch32-data docs/usb_ip.md). v1fs has no driver, so its pin rows
    // would point at a missing module. v2fs rows are left out as well: the
    // CH32V30x datasheet lists USBFS_DM/USBFS_DP on PB6/PB7 and OTG_FS on
    // PA11/PA12, and the V303 data has PA11/PA12, so its pins are not settled;
    // the driver takes any pin. OTG (`kind: otg`) and H4 USBFS (`kind: usbfs`)
    // are the same FS IP with different kind strings and are handled by their
    // own rows above / elsewhere.
    let usb_pin_traits = METADATA.peripherals.iter().any(|p| {
        p.registers
            .as_ref()
            .is_some_and(|r| r.kind == "usb" && matches!(r.version, "l1fs" | "x0fs"))
    });
    if !usb_pin_traits {
        pin_signals.retain(|key, _| key.0 != "usb");
    }
    // `crate::pioc` only exists with the `pioc` feature, and the feature is
    // manual: without this check X035 and CH643 builds would emit impls for a
    // module that is not in the crate.
    let pioc_feature = std::env::var_os("CARGO_FEATURE_PIOC").is_some();
    pin_signals.retain(|key, _| key.0 != "pioc" || pioc_feature);
    // No pin row is dropped on CH32H4 today: SPI is `version: h4` but keeps
    // the V3 layout, and CAN and USBHS reuse the V4x7 drivers. ADC and DAC are
    // not in this table: their pin macros live inside the gated modules and
    // are emitted below.
    // The `emac` rows belong to the H4 gigabit driver. FV3x and V4x7 also use
    // the `emac` kind, but their `crate::eth` is the v1/v4x7 module, which has
    // no RGMII/MDC traits.
    if !h4 {
        pin_signals.retain(|key, _| key.0 != "emac");
    }
    if v4 {
        pin_signals.retain(|key, _| {
            matches!(
                key.0,
                "usart" | "timer" | "i2c" | "i3c" | "spi" | "can" | "usbhs" | "sdio" | "rcc"
            )
        });
    }

    for p in METADATA.peripherals {
        if let Some(regs) = &p.registers {
            for pin in p.pins {
                let key = (regs.kind, pin.signal);

                // I2S pins only on a block that works as I2S: a v3 SPI with a WS pin.
                if regs.kind == "spi"
                    && matches!(pin.signal, "WS" | "CK" | "SD" | "MCK")
                    && !(regs.version == "v3" && p.pins.iter().any(|pin| pin.signal == "WS"))
                {
                    continue;
                }
                if let Some(tr) = pin_signals.get(&key) {
                    let peri = format_ident!("{}", p.name);
                    let pin_name = format_ident!("{}", pin.pin);

                    if key == ("rcc", "MCO") {
                        let n = if h4 { pin.af.unwrap_or(0) } else { 0 };
                        // H4's MCO pin (PB0/AF0) is the one data entry that
                        // arrived after the currently pinned PAC. Flag it so
                        // `src/rcc/mco.rs` can drop its hand-written PB0 impl
                        // once the PAC carries the pin.
                        if h4 {
                            println!("cargo:rustc-cfg=ch32_data_h4_mco_pin");
                        }
                        g.extend(quote! {
                            mco_pin_impl!(#pin_name, #n);
                        });
                        continue;
                    }

                    // H4 pins carry `af` (AFR index). Every other family carries
                    // `remap` (PCFR group). Emit each (signal, pin, value) on
                    // its own — do not collapse a pin's other signals.
                    let n = if h4 {
                        pin.af.unwrap_or(0)
                    } else {
                        pin.remap.unwrap_or(0)
                    };

                    g.extend(quote! {
                        pin_trait_impl!(#tr, #peri, #pin_name, #n);
                    });
                }

                // ADC / DAC pin impls reference the `impl_adc_pin!` /
                // `impl_dac_pin!` macros defined inside whichever driver
                // module `lib.rs` selected for this chip: `adc.rs`/`dac.rs`
                // on V3, `adc/v4x7.rs` on V4x7 and H4, and `dac/h4.rs` on H4.
                // All of them export the macro to the crate root.
                if regs.kind == "adc" {
                    if p.rcc.is_none() {
                        continue;
                    }

                    let peri = format_ident!("{}", p.name);
                    let pin_name = format_ident!("{}", pin.pin);

                    let ch: Option<u8> = if pin.signal.starts_with("IN") {
                        Some(pin.signal.strip_prefix("IN").unwrap().parse().unwrap())
                    } else {
                        None
                    };
                    if let Some(ch) = ch {
                        g.extend(quote! {
                            impl_adc_pin!( #peri, #pin_name, #ch);
                        });
                    }
                }

                if regs.kind == "dac" {
                    let peri = format_ident!("{}", p.name);
                    let pin_name = format_ident!("{}", pin.pin);
                    let ch: u8 = pin.signal.strip_prefix("OUT").unwrap().parse().unwrap();

                    g.extend(quote! {
                        impl_dac_pin!( #peri, #pin_name, #ch);
                    })
                }
            }
        }
    }

    // ========
    // Generate dma_trait_impl!

    let mut dma_signals: HashMap<_, _> = [
        // (kind, signal) => trait
        (("usart", "RX"), quote!(crate::usart::RxDma)),
        (("usart", "TX"), quote!(crate::usart::TxDma)),
        (("spi", "RX"), quote!(crate::spi::RxDma)),
        (("spi", "TX"), quote!(crate::spi::TxDma)),
        (("i2c", "RX"), quote!(crate::i2c::RxDma)),
        (("i2c", "TX"), quote!(crate::i2c::TxDma)),
        (("i3c", "RX"), quote!(crate::i3c::RxDma)),
        (("i3c", "TX"), quote!(crate::i3c::TxDma)),
        (("timer", "CH1"), quote!(crate::timer::Ch1Dma)),
        (("timer", "CH2"), quote!(crate::timer::Ch2Dma)),
        (("timer", "CH3"), quote!(crate::timer::Ch3Dma)),
        (("timer", "CH4"), quote!(crate::timer::Ch4Dma)),
        (("timer", "UP"), quote!(crate::timer::UpDma)),
        (("sdio", "SDIO"), quote!(crate::sdio::SdioDma)),
        (("dac", "CH1"), quote!(crate::dac::DacDma1)),
        (("dac", "CH2"), quote!(crate::dac::DacDma2)),
    ]
    .into();

    // Same rule as the pin table: drop the rows whose driver module `lib.rs`
    // compiles out on CH32H4. SDIO stays — its block is `version: v4x7`.
    if h4 {
        dma_signals.insert(("adc", "ADC1"), quote!(crate::adc::RxDma));
        dma_signals.insert(("adc", "ADC2"), quote!(crate::adc::RxDma));
        dma_signals.insert(("dac", "CH1"), quote!(crate::dac::DacDma1));
        dma_signals.insert(("dac", "CH2"), quote!(crate::dac::DacDma2));
    }
    if v4 {
        dma_signals.retain(|key, _| matches!(key.0, "usart" | "timer" | "i2c" | "i3c" | "spi" | "dac" | "sdio"));
        dma_signals.insert(("adc", "ADC1"), quote!(crate::adc::RxDma));
        dma_signals.insert(("adc", "ADC2"), quote!(crate::adc::RxDma));
    }

    for p in METADATA.peripherals {
        if let Some(regs) = &p.registers {
            let mut dupe = HashSet::new();
            for ch in p.dma_channels {
                // Some chips have multiple request numbers for the same (peri, signal, channel) combos.
                // Ignore the dupes, picking the first one. Otherwise this causes conflicting trait impls
                let key = (ch.signal, ch.channel);
                if !dupe.insert(key) {
                    continue;
                }

                if let Some(tr) = dma_signals.get(&(regs.kind, ch.signal)) {
                    let peri = format_ident!("{}", p.name);

                    let (channel, request) = if let Some(channel) = &ch.channel {
                        // Chip with DMA/BDMA, without DMAMUX: the channel is
                        // hard-wired to the signal, so the request is empty.
                        let channel = format_ident!("{}", channel);
                        (quote!({channel: #channel}), quote!(()))
                    } else if ch.dmamux.is_some() {
                        // CH32H4: any of the 16 mux channels can carry it, and
                        // the request number selects the source.
                        let request = ch.request.expect("DMAMUX signal without a request number") as u8;
                        (quote!({dmamux: DMAMUX}), quote!(#request))
                    } else {
                        panic!(
                            "DMA channel for {} {} has neither a channel nor a DMAMUX",
                            p.name, ch.signal
                        );
                    };

                    g.extend(quote! {
                        dma_trait_impl!(#tr, #peri, #channel, #request);
                    });
                }
            }
        }
    }

    // ========
    // Write peripheral_interrupts module.
    let mut mt = TokenStream::new();
    for p in METADATA.peripherals {
        let mut pt = TokenStream::new();

        for irq in p.interrupts {
            let iname = format_ident!("{}", irq.interrupt);
            let sname = format_ident!("{}", irq.signal);
            pt.extend(quote!(pub type #sname = crate::interrupt::typelevel::#iname;));
        }

        let pname = format_ident!("{}", p.name);
        mt.extend(quote!(pub mod #pname { #pt }));
    }
    g.extend(quote!(#[allow(non_camel_case_types)] pub mod peripheral_interrupts { #mt }));

    // ========
    // Write foreach_foo! macrotables
    let mut peripherals_table: Vec<Vec<String>> = Vec::new();
    let mut interrupts_table: Vec<Vec<String>> = Vec::new();
    let mut pins_table: Vec<Vec<String>> = Vec::new();

    let gpio_base = METADATA.peripherals.iter().find(|p| p.name == "GPIOA").unwrap().address as u32;
    let gpio_stride = 0x400;

    for p in METADATA.peripherals {
        if let Some(regs) = &p.registers {
            if regs.kind == "gpio" {
                let port_letter = p.name.chars().nth(4).unwrap();
                assert_eq!(0, (p.address as u32 - gpio_base) % gpio_stride);
                let port_num = (p.address as u32 - gpio_base) / gpio_stride;

                for pin_num in 0..gpio_lines {
                    let pin_name = format!("P{}{}", port_letter, pin_num);

                    pins_table.push(vec![
                        pin_name.clone(),
                        p.name.to_string(),
                        port_num.to_string(),
                        pin_num.to_string(),
                        format!("EXTI{}", pin_num),
                    ]);
                }
            }

            for irq in p.interrupts {
                let row = vec![
                    p.name.to_string(),
                    regs.kind.to_string(),
                    regs.block.to_string(),
                    irq.signal.to_string(),
                    irq.interrupt.to_ascii_uppercase(),
                ];
                interrupts_table.push(row)
            }

            let row = vec![regs.kind.to_string(), p.name.to_string()];
            peripherals_table.push(row);
        }
    }

    // DMA channel table and per-channel interrupt handlers. H4 uses the same
    // `ChannelInfo` as the other families; its `dma_h4` register block is the
    // same layout under different accessor names, which the driver accounts for.
    {
        let mut dmas = TokenStream::new();
        for (ch_idx, ch) in METADATA.dma_channels.iter().enumerate() {
            let name = format_ident!("{}", ch.name);
            let idx = ch_idx as u8;
            g.extend(quote!(dma_channel_impl!(#name, #idx);));

            // H4 routes every channel through the one DMAMUX, so each channel
            // type is a mux channel. The marker only bounds the signal-trait
            // blanket impls; the mux slot is computed from the controller.
            if h4 {
                g.extend(quote! {
                    impl crate::dma::SealedMuxChannel for crate::peripherals::#name {}
                    impl crate::dma::MuxChannel for crate::peripherals::#name {}
                });
            }

            let dma = format_ident!("{}", ch.dma);
            let ch_num = ch.channel as usize;

            let dma_peri = METADATA.peripherals.iter().find(|p| p.name == ch.dma).unwrap();
            let bi = dma_peri.registers.as_ref().unwrap();

            let dma_info = match bi.kind {
                "dma" if v4 && bi.block == "DMA2" => quote!(crate::dma::DmaInfo::Dma2(crate::pac::#dma)),
                "dma" => quote!(crate::dma::DmaInfo::Dma(crate::pac::#dma)),
                "bdma" => quote!(crate::dma::DmaInfo::Bdma(crate::pac::#dma)),
                "gpdma" => quote!(crate::pac::#dma),
                _ => panic!("bad dma channel kind {}", bi.kind),
            };

            // The interrupt this one channel is delivered on, so a transfer can
            // unmask just that and not every channel of the controller. The
            // signal name is `CHn` and the channel number is 1-based.
            let signal = format!("CH{}", ch.channel + 1);
            let ch_irq = dma_peri
                .interrupts
                .iter()
                .find(|i| i.signal == signal)
                .map(|i| {
                    let irq = format_ident!("{}", i.interrupt.to_ascii_uppercase());
                    quote!(Some(crate::pac::Interrupt::#irq))
                })
                .unwrap_or_else(|| quote!(None));

            let dmamux = quote!();

            dmas.extend(quote! {
                crate::dma::ChannelInfo {
                    dma: #dma_info,
                    num: #ch_num,
                    irq: #ch_irq,
                    #dmamux
                },
            });
        }

        let mut dma_irqs: BTreeMap<&str, Vec<String>> = BTreeMap::new();
        for p in METADATA.peripherals {
            if let Some(r) = &p.registers {
                if r.kind == "dma" {
                    for irq in p.interrupts {
                        let ch_name = format!("{}_{}", p.name, irq.signal);
                        dma_irqs.entry(irq.interrupt).or_default().push(ch_name);
                    }
                }
            }
        }
        let dma_irqs: TokenStream = dma_irqs
            .iter()
            .map(|(irq, channels)| {
                let irq = format_ident!("{}", irq);
                let channels = channels.iter().map(|c| format_ident!("{}", c));
                quote! {
                    #[cfg(feature = "rt")]
                    #[qingke_rt::interrupt]
                    unsafe fn #irq () {
                        #(
                            <crate::peripherals::#channels as crate::dma::ChannelInterrupt>::on_irq();
                        )*
                    }
                }
            })
            .collect();
        g.extend(dma_irqs);

        g.extend(quote! {
            pub(crate) const DMA_CHANNELS: &[crate::dma::ChannelInfo] = &[#dmas];
        });
    }

    // ...

    // _macros.rs
    let mut m = String::new();

    make_table(&mut m, "foreach_peripheral", &peripherals_table);
    // name, kind, block, signal, interrupt
    make_table(&mut m, "foreach_interrupt", &interrupts_table);
    // pin, port, exti
    make_table(&mut m, "foreach_pin", &pins_table);

    // ========
    // Write generated.rs

    let out_file = out_dir.join("_generated.rs").to_string_lossy().to_string();
    fs::write(out_file, g.to_string()).unwrap();

    let out_file = out_dir.join("_macros.rs").to_string_lossy().to_string();
    fs::write(out_file, m).unwrap();

    // =======
    // Write memory.x

    // Put the linker script somewhere the linker can find it.
    //fs::write(out_dir.join("memory.x"), include_bytes!("memory.x")).unwrap();
    //println!("cargo:rustc-link-search={}", out_dir.display());
    //println!("cargo:rerun-if-changed=memory.x");

    println!("cargo:rerun-if-changed=build.rs");
}

enum GetOneError {
    None,
    Multiple,
}

trait IteratorExt: Iterator {
    fn get_one(self) -> Result<Self::Item, GetOneError>;
}

impl<T: Iterator> IteratorExt for T {
    fn get_one(mut self) -> Result<Self::Item, GetOneError> {
        match self.next() {
            None => Err(GetOneError::None),
            Some(res) => match self.next() {
                Some(_) => Err(GetOneError::Multiple),
                None => Ok(res),
            },
        }
    }
}

fn make_table(out: &mut String, name: &str, data: &Vec<Vec<String>>) {
    write!(
        out,
        "#[allow(unused)]
macro_rules! {} {{
    ($($pat:tt => $code:tt;)*) => {{
        macro_rules! __{}_inner {{
            $(($pat) => $code;)*
            ($_:tt) => {{}}
        }}
",
        name, name
    )
    .unwrap();

    for row in data {
        writeln!(out, "        __{}_inner!(({}));", name, row.join(",")).unwrap();
    }

    write!(
        out,
        "    }};
}}"
    )
    .unwrap();
}
