use dap_rs::usb::{dap_v1::CmsisDapV1, dap_v2::CmsisDapV2, winusb::MicrosoftDescriptors, Request};
use dap_rs::usb_device::{
    bus::UsbBus as UsbBusTrait, class_prelude::*, prelude::*, LangID, Result as UsbResult,
};
use defmt::*;
use rp2040_hal::usb::UsbBus;
use usbd_serial::{CdcAcmClass, LineCoding};

pub struct DebugInterface<'a, B: UsbBusTrait> {
    interface: InterfaceNumber,
    name_index: StringIndex,
    read_ep: EndpointOut<'a, B>,
    write_ep: EndpointIn<'a, B>,

    #[cfg(feature = "defmt-bbq")]
    defmt_consumer: defmt_brtt::DefmtConsumer,
    #[cfg(feature = "defmt-bbq")]
    last_packet_size: usize,
    packet_size: u16,
}

impl<'a, B: UsbBusTrait> DebugInterface<'a, B> {
    pub fn new(
        alloc: &'a UsbBusAllocator<B>,
        packet_size: u16,
        #[cfg(feature = "defmt-bbq")] defmt_consumer: defmt_brtt::DefmtConsumer,
    ) -> Self {
        Self {
            interface: alloc.interface(),
            name_index: alloc.string(),
            read_ep: alloc.bulk(packet_size),
            write_ep: alloc.bulk(packet_size),
            #[cfg(feature = "defmt-bbq")]
            defmt_consumer,
            #[cfg(feature = "defmt-bbq")]
            last_packet_size: 0,
            packet_size,
        }
    }

    pub fn write(&mut self, data: &[u8]) -> UsbResult<usize> {
        self.write_ep.write(data)
    }

    pub fn read(&mut self, data: &mut [u8]) -> UsbResult<usize> {
        self.read_ep.read(data)
    }

    pub fn packet_size(&self) -> u16 {
        self.packet_size
    }

    #[cfg(feature = "defmt-bbq")]
    pub fn pump_consumer(&mut self) {
        match self.defmt_consumer.read() {
            Ok(grant) => {
                let usb_packet = if grant.len() > self.write_ep.max_packet_size().into() {
                    &grant[0..usize::from(self.write_ep.max_packet_size())]
                } else {
                    &grant
                };
                // fixme: are we doing packets right?
                let bytes_written = if let Ok(bytes_written) = self.write_ep.write(usb_packet) {
                    self.last_packet_size = bytes_written;
                    bytes_written
                } else {
                    0
                };
                grant.release(bytes_written);
            }
            Err(defmt_brtt::BBQError::Bbq(bbqueue::Error::InsufficientSize)) => {
                // When we have no more defmt data, we might still need a ZLP to
                // signal to the USB host that we're done.  "Done" means a packet
                // whose size is less than the endpoint's packet size.
                if self.last_packet_size == self.write_ep.max_packet_size().into() {
                    let _ = self.write_ep.write(&[]);
                }
            }
            Err(defmt_brtt::BBQError::Bbq(_)) => {
                defmt::unreachable!();
            }
            Err(_) => {
                defmt::unreachable!();
            }
        }
    }
}

impl<B: UsbBusTrait> UsbClass<B> for DebugInterface<'_, B> {
    fn get_configuration_descriptors(&self, writer: &mut DescriptorWriter) -> UsbResult<()> {
        // altsetting 0; default.  We use interface_alt to pass the string descriptor.
        // 0xff: vendor-specific class; subclass 0, protocol 0
        writer.interface_alt(self.interface, 0, 0xff, 0x00, 0x00, Some(self.name_index))?;

        writer.endpoint(&self.read_ep)?;
        writer.endpoint(&self.write_ep)?;

        Ok(())
    }

    fn get_string(&self, index: StringIndex, _langid: LangID) -> Option<&str> {
        if index == self.name_index {
            Some("Rusty-Probe Debug Interface")
        } else {
            None
        }
    }

    // fn reset(&mut self) {}

    #[cfg(feature = "defmt-bbq")]
    fn endpoint_in_complete(&mut self, addr: EndpointAddress) {
        if addr == self.write_ep.address() {
            self.pump_consumer();
        }
    }
}

#[derive(Clone)]
pub struct SplitGrantIterator<'a> {
    iter1: core::slice::Iter<'a, u8>,
    iter2: core::slice::Iter<'a, u8>,
    swapped: bool,
}

impl<'a> SplitGrantIterator<'a> {
    pub fn new<const N: usize>(grant: &'a bbqueue::SplitGrantR<'_, N>) -> Self {
        let (slice1, slice2) = grant.bufs();
        Self {
            iter1: slice1.iter(),
            iter2: slice2.iter(),
            swapped: false,
        }
    }
}

impl<'a> Iterator for SplitGrantIterator<'a> {
    type Item = u8;

    #[inline(always)]
    fn next(&mut self) -> Option<Self::Item> {
        match (self.iter1.next(), self.swapped) {
            (Some(&val), _) => Some(val),
            (None, false) => {
                core::mem::swap(&mut self.iter1, &mut self.iter2);
                self.iter1.next().copied()
            }
            (None, true) => None,
        }
    }

    #[inline(always)]
    fn size_hint(&self) -> (usize, Option<usize>) {
        let len = self.iter1.len() + self.iter2.len();
        (len, Some(len))
    }
}

impl<'a> ExactSizeIterator for SplitGrantIterator<'a> {}

pub enum BusPirateError {
    WrongStart(u8),
    Timeout,
    I2cError(rp2040_hal::i2c::Error),
}

impl defmt::Format for BusPirateError {
    fn format(&self, fmt: defmt::Formatter<'_>) {
        match self {
            BusPirateError::WrongStart(b) => defmt::write!(fmt, "WrongStart({})", b),
            BusPirateError::Timeout => defmt::write!(fmt, "Timeout"),
            BusPirateError::I2cError(e) => {
                defmt::write!(fmt, "I2cError({:?})", defmt::Debug2Format(&e))
            }
        }
    }
}

pub struct CdcAcmTracking<'a, B: dap_rs::usb_device::bus::UsbBus> {
    base: CdcAcmClass<'a, B>,
    last_written_size: usize,
}

/// Implements the CMSIS DAP descriptors.
pub struct ProbeUsb {
    device: UsbDevice<'static, UsbBus>,
    device_state: UsbDeviceState,
    winusb: MicrosoftDescriptors,
    dap_v1: CmsisDapV1<'static, UsbBus>,
    dap_v2: CmsisDapV2<'static, UsbBus>,
    serial: CdcAcmTracking<'static, UsbBus>,
    debug: DebugInterface<'static, UsbBus>,
    leds: crate::leds::HostStatusToken,
}

const MANUFACTURER: &'static str = "Probe-rs development team";
const PRODUCT: &'static str = "Rusty Probe with CMSIS-DAP v1/v2 Support";

impl ProbeUsb {
    #[inline(always)]
    pub fn new(
        usb_bus: &'static UsbBusAllocator<UsbBus>,
        leds: crate::leds::HostStatusToken,
        #[cfg(feature = "defmt-bbq")] defmt_consumer: defmt_brtt::DefmtConsumer,
    ) -> Self {
        let winusb = MicrosoftDescriptors;

        let dap_v1 = CmsisDapV1::new(64, usb_bus);
        let dap_v2 = CmsisDapV2::new(64, usb_bus);
        let serial = CdcAcmTracking {
            base: CdcAcmClass::new(&usb_bus, /*max_packet_size=*/ 64),
            last_written_size: 0,
        };
        let debug = DebugInterface::new(
            &usb_bus,
            64,
            #[cfg(feature = "defmt-bbq")]
            defmt_consumer,
        );

        let id = crate::device_signature::device_id_hex();
        info!("Device ID: {}", id);

        let descriptors_en = StringDescriptors::new(LangID::EN)
            .manufacturer(MANUFACTURER)
            .product(PRODUCT)
            .serial_number(id);

        let descriptors_en_us = StringDescriptors::new(LangID::EN_US)
            .manufacturer(MANUFACTURER)
            .product(PRODUCT)
            .serial_number(id);

        let device = UsbDeviceBuilder::new(usb_bus, UsbVidPid(0x1209, 0x4853))
            .strings(&[descriptors_en, descriptors_en_us])
            .unwrap() // unwrap: Error is returned only if more than 16 languages are supplied.
            .device_class(0)
            .max_packet_size_0(64)
            .unwrap() // unwrap: 64 is a valid packet size
            .max_power(500)
            .unwrap() // unwrap: 500 is a valid power value
            .build();

        let device_state = device.state();

        ProbeUsb {
            device,
            device_state,
            winusb,
            dap_v1,
            dap_v2,
            serial,
            debug,
            leds,
        }
    }

    pub fn flush_logs(&mut self) {
        #[cfg(feature = "defmt-bbq")]
        {
            if self.device.state() == UsbDeviceState::Configured {
                self.debug.pump_consumer();
            }
        }
    }

    fn hex_val(b: u8) -> Option<u8> {
        match b {
            b'0'..=b'9' => Some(b - b'0'),
            b'A'..=b'F' => Some(b - b'A' + 10),
            b'a'..=b'f' => Some(b - b'a' + 10),
            _ => None,
        }
    }

    fn hex_digit(b: u8) -> Option<u8> {
        match b {
            0x0..=0x9 => Some(b + b'0'),
            0xa..=0xf => Some(b - 10 + b'A'),
            _ => None,
        }
    }

    fn run_or_timeout<F>(fut: F, cx: &mut core::task::Context) -> Result<(), BusPirateError>
    where
        F: core::future::Future<Output = Result<(), rp2040_hal::i2c::Error>>,
    {
        use crate::setup::Mono;
        use core::pin::pin;
        use core::task::Poll;
        use rtic_monotonics::Monotonic;

        let start_time = Mono::now();
        let mut fut = pin!(fut);
        loop {
            match fut.as_mut().poll(cx) {
                Poll::Ready(Ok(_)) => {
                    break Ok(());
                }
                Poll::Ready(Err(r)) => {
                    break Err(BusPirateError::I2cError(r));
                }
                Poll::Pending => {
                    // 400 khz, 10 bits/byte, is 40 kbytes/sec,
                    // so 5ms is enough to transfer 200 bytes
                    if (Mono::now() - start_time).to_micros() > 5000 {
                        break Err(BusPirateError::Timeout);
                    }
                }
            }
        }
    }

    fn send_recv(
        dap: &mut crate::setup::DapHandler,
        addr: u8,
        tx_buf: &[u8],
        rx_buf: &mut [u8],
    ) -> Result<(), BusPirateError> {
        use crate::setup::DynPin;
        use core::task::{Context, Waker};
        use embedded_hal::digital::OutputPin;
        use embedded_hal_async::i2c::I2c;
        use rp2040_hal::gpio::{FunctionSioOutput, Pin, PullNone};
        use rp2040_hal::{fugit, I2C};

        let ctx = dap.mutable_deps();
        let (i2c1, swdio, swclk, mut swclk_pulldown, mut resets, cpu_frequency) = ctx.take_pins();

        let cycles_per_usec = cpu_frequency / 1_000_000;

        let mut swclk: Pin<_, FunctionSioOutput, PullNone> = swclk.take().into_pull_type();
        swclk.set_low();
        let mut swdio: Pin<_, FunctionSioOutput, PullNone> = swdio.take().into_pull_type();
        swdio.set_low();
        for _ in 0..8 {
            cortex_m::asm::delay(cycles_per_usec * 2);
            let clk = swclk.into_floating_input();
            cortex_m::asm::delay(cycles_per_usec * 2);
            swclk = clk.into_push_pull_output();
        }
        cortex_m::asm::delay(cycles_per_usec * 2);
        let clk = swclk.into_floating_input();
        cortex_m::asm::delay(cycles_per_usec);
        let swdio = swdio.into_floating_input();
        cortex_m::asm::delay(cycles_per_usec);
        swclk = clk.into_push_pull_output();

        // disconnect the strong pulldown that swd needs
        swclk_pulldown.into_input();

        let mut i2c = I2C::i2c1_with_external_pull_up(
            i2c1,
            swdio.into_function(),
            swclk.into_function(),
            fugit::HertzU32::from_raw(400_000),
            &mut resets,
            fugit::HertzU32::from_raw(cpu_frequency),
        );

        let mut cx = Context::from_waker(Waker::noop());
        let ret = if rx_buf.is_empty() {
            Self::run_or_timeout(i2c.write(addr, tx_buf), &mut cx)
        } else {
            Self::run_or_timeout(i2c.write_read(addr, tx_buf, rx_buf), &mut cx)
        };

        let (i2c1, (sda, scl)) = i2c.free(&mut resets);

        swclk_pulldown.into_output();

        ctx.give_pins(
            i2c1,
            DynPin::Input(sda.into_floating_input().into_pull_type()),
            DynPin::Input(scl.into_floating_input().into_pull_type()),
            swclk_pulldown,
            resets,
        );

        ret
    }

    // The error case here holds the first byte we saw that wasn't a start
    pub fn handle_bus_pirate(
        &mut self,
        buf: &mut (impl ExactSizeIterator<Item = u8> + Clone),
        resp_buf: &mut [u8],
        dap: &mut crate::setup::DapHandler,
    ) -> Result<Option<usize>, BusPirateError> {
        // Consume any leading whitespace
        loop {
            let mut peek = buf.clone();
            match peek.next() {
                Some(b' ') => *buf = peek,
                Some(b'\t') => *buf = peek,
                Some(b'\n') => *buf = peek,
                Some(b'\r') => *buf = peek,
                Some(b'[') => {
                    break;
                }
                Some(x) => {
                    return Err(BusPirateError::WrongStart(x));
                }
                None => {
                    // We got to the end and only saw whitespace
                    return Ok(None);
                }
            }
        }
        let mut rx_buf = [0u8; 64];
        let mut rx_count = 0;
        let mut tx_buf = [0u8; 64];
        let mut tx_len = 0;
        let mut address = 0;
        let mut is_read = false;
        let mut resp_offset = 0;
        loop {
            match buf.next() {
                Some(b' ') | Some(b'\n') | Some(b'\r') | Some(b'\t') => {
                    // ignore whitespace
                }
                Some(b'[') => {
                    // start or repeated start
                    // Here, we assume the user only sends a repeated start
                    // if they're doing the write/read sequence, so we'll
                    // flip the direction in the i2c peripheral when we stop
                    // doing write bytes and start doing reads.  We assume
                    // there's only one such transition.
                }
                Some(b']') => {
                    self.leds.record_i2c();
                    // stop condition: send the buffer
                    Self::send_recv(dap, address, &tx_buf[..tx_len], &mut rx_buf[..rx_count])?;
                    for &b in &rx_buf[..rx_count] {
                        resp_buf[resp_offset] = b'0';
                        resp_buf[resp_offset + 1] = b'x';
                        resp_buf[resp_offset + 2] = Self::hex_digit(b >> 4).unwrap();
                        resp_buf[resp_offset + 3] = Self::hex_digit(b & 0xf).unwrap();
                        resp_buf[resp_offset + 4] = b' ';
                        resp_offset += 5;
                    }
                    if resp_offset > 0 {
                        resp_offset -= 1;
                    }
                    return Ok(Some(resp_offset));
                }
                Some(b'r') => {
                    let mut peek = buf.clone();
                    if let (Some(b':'), Some(digit)) = (peek.next(), peek.next()) {
                        // we accept "r:N" for single hex digit N, meaning
                        // "receive N bytes"
                        if let Some(n) = Self::hex_val(digit) {
                            rx_count += usize::from(n);
                        } // but if it's not a valid hex digit, skip it all
                        *buf = peek;
                    } else {
                        rx_count += 1;
                    }
                }
                Some(b'0') => {
                    let mut peek = buf.clone();
                    if let (Some(b'x'), Some(h), Some(l)) = (
                        peek.next(),
                        peek.next().map(Self::hex_val).flatten(),
                        peek.next().map(Self::hex_val).flatten(),
                    ) {
                        let val = (h << 4) | l;
                        if tx_len == 0 && !is_read && address == 0 {
                            address = val >> 1;
                            is_read = (val & 1) != 0;
                        } else if tx_len < tx_buf.len() {
                            tx_buf[tx_len] = val;
                            tx_len += 1;
                        }
                        *buf = peek;
                    }
                }
                Some(_) => {}
                None => {
                    break;
                }
            }
        }
        Ok(None)
    }

    pub fn interrupt<F: FnOnce(&LineCoding), const M: usize, const N: usize>(
        &mut self,
        bus_pirate_p: &mut bbqueue::Producer<'static, M>,
        queues: &mut crate::setup::VCPQueues<'static, N>,
        interrupt: rp2040_hal::pac::Interrupt,
        update_baud: F,
    ) -> Option<Request> {
        let req = if self.device.poll(&mut [
            &mut self.winusb,
            &mut self.dap_v1,
            &mut self.dap_v2,
            &mut self.serial.base,
            &mut self.debug,
        ]) {
            let old_state = self.device_state;
            let new_state = self.device.state();
            self.device_state = new_state;

            if (old_state != new_state) && (new_state != UsbDeviceState::Configured) {
                return Some(Request::Suspend);
            }

            update_baud(self.serial.base.line_coding());

            self.dap_v1.process().or_else(|| self.dap_v2.process())
        } else {
            None
        };

        // Forward data from the serial interface
        let mut buf = [0; 64 as usize];
        if let Ok(mut grant) = queues.usb_to_uart_p.grant_exact(buf.len()) {
            if let Ok(read_data) = self.serial.base.read_packet(&mut buf) {
                grant.buf()[0..read_data].copy_from_slice(&buf[0..read_data]);
                grant.commit(read_data);
                // Kick the UART in case we disabled tx interrupts due to an empty queue
                rtic::pend(interrupt);
            } // else drop the grant, committing zero bytes
        } // else exert backpressure on the USB side

        if let Ok(grant) = queues.uart_to_usb_c.read() {
            let buf = if grant.buf().len() > 64 {
                &grant.buf()[0..64]
            } else {
                grant.buf()
            };
            match self.serial.base.write_packet(buf) {
                Ok(written_data) => {
                    grant.release(written_data);
                    self.serial.last_written_size = written_data;
                }
                Err(UsbError::WouldBlock) => {
                    grant.release(0);
                }
                Err(e) => {
                    error!("Serial interface ep write: {:?}", defmt::Debug2Format(&e));
                    grant.release(0); // try again
                }
            }
        } else {
            // Assume an InvalidSize error, i.e. no data for the consumer
            if self.serial.last_written_size == self.serial.base.max_packet_size().into() {
                let _ = self.serial.base.write_packet(&[]);
                self.serial.last_written_size = 0;
            }
        }

        #[cfg(feature = "usb-serial-reboot")]
        match bus_pirate_p.grant_exact(self.debug.packet_size().into()) {
            Ok(mut grant) => {
                match self.debug.read(&mut buf) {
                    Ok(read_data) => {
                        let read = &buf[..read_data];
                        if read == &0xDABAD000u32.to_be_bytes() {
                            rp2040_hal::rom_data::reset_to_usb_boot(0, 0);
                        }
                        // The magic baud rate is almost pi (just missing a 1 digit), and is also
                        // 0x12c04d8d, i.e. "I2C0"
                        if self.serial.base.line_coding().data_rate() == 314592653 {
                            grant.buf()[..read_data].copy_from_slice(&read[..read_data]);
                            grant.commit(read_data);
                        }
                    }
                    Err(UsbError::WouldBlock) => {}
                    Err(e) => {
                        error!("Debug Interface ep read: {:?}", defmt::Debug2Format(&e));
                    }
                }
            }
            Err(bbqueue::Error::InsufficientSize) => {
                // If the low priority caller hasn't gotten a chance to finish yet, NAK the USB
                // packets until it does.
            }
            Err(_) => {
                defmt::unreachable!();
            }
        }

        req
    }

    /// Transmit a DAP report back over the DAPv1 HID interface
    pub fn dap1_reply(&mut self, data: &[u8]) {
        self.dap_v1
            .write_packet(data)
            .expect("DAPv1 EP write failed");
    }

    /// Transmit a DAP report back over the DAPv2 bulk interface
    pub fn dap2_reply(&mut self, data: &[u8]) {
        self.dap_v2
            .write_packet(data)
            .expect("DAPv2 EP write failed");
    }

    pub fn bus_pirate_reply(&mut self, reply: &[u8]) -> UsbResult<usize> {
        self.debug.write(reply)
    }
}
