#![no_std]
#![no_main]

use rusty_probe as _;

#[rtic::app(device = rp2040_hal::pac, dispatchers = [XIP_IRQ, CLOCKS_IRQ])]
mod app {
    use core::mem::MaybeUninit;
    use dap_rs::usb_device::class_prelude::*;
    use rp2040_hal::usb::UsbBus;
    use rtic_monotonics::rp2040::prelude::*;
    use rusty_probe::{
        leds::{LedManager, Vtarget},
        serial::VirtualComPort,
        setup::*,
    };

    const VCP_QUEUE_SIZE: usize = 4096;
    const BUS_PIRATE_QUEUE_SIZE: usize = 256;

    #[shared]
    struct Shared {
        probe_usb: rusty_probe::usb::ProbeUsb,
        #[lock_free]
        vcp: VirtualComPort<VCPDevice, VCPPins>,
        #[lock_free]
        queues: VCPQueues<'static, VCP_QUEUE_SIZE>,
    }

    #[local]
    struct Local {
        dap_handler: DapHandler,
        bus_pirate_p: bbqueue::Producer<'static, BUS_PIRATE_QUEUE_SIZE>,
        bus_pirate_c: bbqueue::Consumer<'static, BUS_PIRATE_QUEUE_SIZE>,
    }

    #[init(local = [
        usb_bus: MaybeUninit<UsbBusAllocator<UsbBus>> = MaybeUninit::uninit(),
        delay: MaybeUninit<rusty_probe::systick_delay::Delay> = MaybeUninit::uninit(),
        usb_to_uart: bbqueue::BBBuffer<VCP_QUEUE_SIZE> = bbqueue::BBBuffer::new(),
        uart_to_usb: bbqueue::BBBuffer<VCP_QUEUE_SIZE> = bbqueue::BBBuffer::new(),
        bus_pirate: bbqueue::BBBuffer<BUS_PIRATE_QUEUE_SIZE> = bbqueue::BBBuffer::new(),
    ])]
    fn init(cx: init::Context) -> (Shared, Local) {
        let (leds, probe_usb, dap_handler, vcp, queues, reader) = setup(
            cx.device,
            cx.core,
            cx.local.usb_bus,
            cx.local.delay,
            cx.local.usb_to_uart,
            cx.local.uart_to_usb,
        );

        let (bus_pirate_p, bus_pirate_c) = cx.local.bus_pirate.try_split().unwrap();

        #[cfg(feature = "defmt-bbq")]
        log_pump::spawn().ok();

        led_driver::spawn(leds).ok();

        vcc_reader::spawn(reader).ok();

        (
            Shared {
                probe_usb,
                vcp,
                queues,
            },
            Local {
                dap_handler,
                bus_pirate_p,
                bus_pirate_c,
            },
        )
    }

    #[task]
    async fn led_driver(_: led_driver::Context, mut leds: LedManager) {
        leds.run().await;
    }

    #[task(shared = [probe_usb])]
    async fn log_pump(mut ctx: log_pump::Context) {
        loop {
            ctx.shared
                .probe_usb
                .lock(|probe_usb| probe_usb.flush_logs());
            Mono::delay(100.millis()).await;
        }
    }

    #[task]
    async fn vcc_reader(_: vcc_reader::Context, mut reader: VccReader) {
        loop {
            if reader.read_mv() > 3000 {
                LedManager::set_current_vtarget(Some(Vtarget::Voltage3V3));
            } else {
                // 1.8V here is a lie, but at least this way when it's disconnected
                // we'll still get an LED
                LedManager::set_current_vtarget(Some(Vtarget::Voltage1V8));
            }

            Mono::delay(100.millis()).await;
        }
    }

    #[task(binds = UART0_IRQ, priority = 2, shared = [ vcp, queues ])]
    fn on_uart(mut ctx: on_uart::Context) {
        match ctx.shared.vcp.interrupt(
            &mut ctx.shared.queues,
            rp2040_hal::pac::Interrupt::USBCTRL_IRQ,
        ) {
            Ok(_) => {}
            Err(e) => defmt::error!("UART receive error: {:?}", defmt::Debug2Format(&e)),
        }
    }

    #[task(binds = USBCTRL_IRQ, priority = 2, shared = [ probe_usb, vcp, queues ], local = [bus_pirate_p])]
    fn on_usb(mut ctx: on_usb::Context) {
        let mut probe_usb = ctx.shared.probe_usb;

        probe_usb.lock(|probe_usb| {
            match dap_handler::spawn(probe_usb.interrupt(
                &mut ctx.local.bus_pirate_p,
                &mut ctx.shared.queues,
                rp2040_hal::pac::Interrupt::UART0_IRQ,
                |coding| {
                    ctx.shared
                        .vcp
                        .update_coding(coding, rp2040_hal::pac::Interrupt::UART1_IRQ)
                },
            )) {
                Ok(_) => {}
                Err(_) => {
                    defmt::info!("dap_handler already running, waiting for it to complete");
                }
            }
        });
    }

    #[task(priority = 1, shared = [ probe_usb ], local = [dap_handler, resp_buf: [u8; 64] = [0; 64], bus_pirate_c])]
    async fn dap_handler(ctx: dap_handler::Context, request: Option<dap_rs::usb::Request>) {
        use dap_rs::usb::Request;

        let mut probe_usb = ctx.shared.probe_usb;
        let dap = ctx.local.dap_handler;
        let resp_buf = ctx.local.resp_buf;

        let mut handle_vendor =
            |req: &dap_rs::dap::Request, _resp: &mut dap_rs::dap::ResponseWriter| {
                if let dap_rs::dap::Command::Vendor(0x81) = req.command {
                    // adc
                }
            };

        match request {
            Some(Request::DAP1Command((report, n))) => {
                let len = dap.process_command(&report[..n], resp_buf, &mut handle_vendor);

                if len > 0 {
                    probe_usb.lock(|probe_usb| probe_usb.dap1_reply(&resp_buf[..len]));
                }
            }
            Some(Request::DAP2Command((report, n))) => {
                let len = dap.process_command(&report[..n], resp_buf, &mut handle_vendor);

                if len > 0 {
                    probe_usb.lock(|probe_usb| probe_usb.dap2_reply(&resp_buf[..len]));
                }
            }
            Some(Request::Suspend) => {
                defmt::info!("Got USB suspend command");
                dap.suspend();
            }
            None => {}
        }

        match ctx.local.bus_pirate_c.split_read() {
            Ok(split_grant) => {
                let mut iter = rusty_probe::usb::SplitGrantIterator::new(&split_grant);
                let mut resp_buf = [0u8; 128 * 5];
                probe_usb.lock(|probe_usb| {
                    match probe_usb.handle_bus_pirate(&mut iter, &mut resp_buf, dap) {
                        Err(b) => {
                            defmt::warn!("Bus Pirate parse or execute error: {}", b);
                            iter.next(); // consume it
                        } // and keep looking
                        Ok(None) => {
                            // No full command; wait and retry from here
                        }
                        Ok(Some(len)) => {
                            let _ = probe_usb.bus_pirate_reply(&resp_buf[..len]);
                        }
                    }
                });
                let to_release = split_grant.combined_len() - iter.len();
                split_grant.release(to_release);
            }
            Err(bbqueue::Error::InsufficientSize) => {
                // Nothing to do
            }
            Err(_) => {
                defmt::unreachable!();
            }
        }
    }
}
