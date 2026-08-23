use crate::dap::{Context, Jtag, Swd, Swo, Wait};
use crate::leds::{BoardLeds, HostStatusToken, LedManager};
use crate::serial::VirtualComPort;
use crate::systick_delay::Delay;
use crate::{dap, usb::ProbeUsb};
use bbqueue::{BBBuffer, Consumer, Producer};
use core::mem::MaybeUninit;
use dap_rs::usb_device::class_prelude::UsbBusAllocator;
use embedded_hal::digital::{InputPin, OutputPin, StatefulOutputPin};
use embedded_hal_02::adc::OneShot;
use replace_with::replace_with_or_abort_unchecked;
use rp2040_hal::adc::AdcPin;
use rp2040_hal::gpio::bank0::{
    Gpio0, Gpio1, Gpio12, Gpio16, Gpio17, Gpio26, Gpio27, Gpio29, Gpio6, Gpio7,
};
use rp2040_hal::gpio::{
    FunctionPio0, FunctionSioInput, FunctionSioOutput, FunctionUart, OutputDriveStrength,
    OutputSlewRate, Pin, PinId, PinState, Pins, PullDown, PullNone, PullType, ValidFunction,
};
use rp2040_hal::{
    clocks::init_clocks_and_plls,
    fugit::{MicrosDurationU32, TimerInstantU64},
    pac,
    pio::{PIOExt, SM0},
    rom_data,
    usb::UsbBus,
    watchdog::Watchdog,
    Adc, Clock, Sio,
};
use rtic_monotonics::rp2040::prelude::*;

const XOSC_CRYSTAL_FREQ: u32 = 12_000_000;

pub type DapHandler = dap_rs::dap::Dap<'static, Context, HostStatusToken, Wait, Jtag, Swd, Swo>;
rp2040_timer_monotonic!(Mono);

pub type ResetPin = DynPin<Gpio26, PullNone>;
pub type SwdioPin = DynPin<Gpio6, PullDown>;
pub type SwclkPin = DynPin<Gpio7, PullDown>;
pub type TdoSwoPin = DynPin<Gpio16, PullDown>;
pub type TdiPin = DynPin<Gpio17, PullDown>;
pub type VcpTxPin = Pin<Gpio0, FunctionUart, PullNone>;
pub type VcpRxPin = Pin<Gpio1, FunctionUart, PullNone>;
pub type Ws2812Pin = Pin<Gpio12, FunctionPio0, PullNone>;
pub type Ws2812Driver = ws2812_pio::Ws2812<pac::PIO0, SM0, MonoCountDown, Ws2812Pin>;
pub type VCPDevice = pac::UART0;
pub type VCPPins = (VcpTxPin, VcpRxPin);
pub type AdcPinType = Pin<Gpio29, FunctionSioInput, PullNone>;
pub type SwclkPullDownPin = DynPin<Gpio27, PullNone>;

/// The linker will place this boot block at the start of our program image. We
/// need this to help the ROM bootloader get our code up and running.
#[link_section = ".boot2"]
#[used]
pub static BOOT2: [u8; 256] = rp2040_boot2::BOOT_LOADER_W25Q080;

pub struct VCPQueues<'a, const N: usize> {
    pub usb_to_uart_p: Producer<'a, N>,
    pub usb_to_uart_c: Consumer<'a, N>,
    pub uart_to_usb_p: Producer<'a, N>,
    pub uart_to_usb_c: Consumer<'a, N>,
}

impl<'a, const N: usize> VCPQueues<'a, N> {
    pub fn new(usb_to_uart: &'a mut BBBuffer<N>, uart_to_usb: &'a mut BBBuffer<N>) -> Self {
        let (p1, c1) = usb_to_uart.try_split().unwrap();
        let (p2, c2) = uart_to_usb.try_split().unwrap();

        Self {
            usb_to_uart_p: p1,
            usb_to_uart_c: c1,
            uart_to_usb_p: p2,
            uart_to_usb_c: c2,
        }
    }
}

pub struct MonoCountDown {
    // Mono runs at 1MHz
    wait_until: TimerInstantU64<1_000_000>,
}

impl MonoCountDown {
    fn new() -> Self {
        Self {
            wait_until: Mono::now(),
        }
    }
}

impl embedded_hal_02::timer::CountDown for MonoCountDown {
    type Time = MicrosDurationU32;

    fn start<T: Into<Self::Time>>(&mut self, count: T) {
        self.wait_until = Mono::now() + count.into();
    }

    fn wait(&mut self) -> nb::Result<(), void::Void> {
        if Mono::now() >= self.wait_until {
            Ok(())
        } else {
            Err(nb::Error::WouldBlock)
        }
    }
}

#[inline(always)]
pub fn setup<'a, const N: usize>(
    pac: pac::Peripherals,
    core: cortex_m::Peripherals,
    usb_bus: &'static mut MaybeUninit<UsbBusAllocator<UsbBus>>,
    delay: &'static mut MaybeUninit<Delay>,
    usb_to_uart: &'a mut BBBuffer<N>,
    uart_to_usb: &'a mut BBBuffer<N>,
) -> (
    LedManager,
    ProbeUsb,
    DapHandler,
    VirtualComPort<VCPDevice, VCPPins>,
    VCPQueues<'a, N>,
    VccReader,
) {
    let mut resets = pac.RESETS;
    let mut watchdog = Watchdog::new(pac.WATCHDOG);
    let clocks = if let Ok(clocks) = init_clocks_and_plls(
        XOSC_CRYSTAL_FREQ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut resets,
        &mut watchdog,
    ) {
        clocks
    } else {
        defmt::unreachable!()
    };

    let usb_bus: &'static _ = usb_bus.write(UsbBusAllocator::new(UsbBus::new(
        pac.USBCTRL_REGS,
        pac.USBCTRL_DPRAM,
        clocks.usb_clock,
        true,
        &mut resets,
    )));

    #[cfg(feature = "defmt-bbq")]
    let consumer = defmt_brtt::init().ok().unwrap();

    let rom_version = rom_data::rom_version_number();
    let git_revision = rom_data::git_revision();
    let copyright = rom_data::copyright_string();

    defmt::info!(
        "RP2040-B{=u8} (ROM {=u32:x}) {=str}",
        rom_version,
        git_revision,
        copyright
    );

    let sio = Sio::new(pac.SIO);
    let pins = Pins::new(pac.IO_BANK0, pac.PADS_BANK0, sio.gpio_bank0, &mut resets);

    // enable ws2812 led
    pins.gpio11.into_push_pull_output().set_high();
    // set up PIO for the ws2812
    let (mut pio, sm0, _, _, _) = pac.PIO0.split(&mut resets);

    // Enable ADC
    let adc = Adc::new(pac.ADC, &mut resets);

    // Enable the temperature sense channel
    // let mut temperature_sensor = adc.enable_temp_sensor();

    // Configure GPIO29 as an ADC input
    let adc_pin_0 = AdcPin::new(pins.gpio29.into_floating_input()).expect("Not an ADC pin");
    // Output GND on GPIO28, next to it, for the low-pass input filter
    pins.gpio28.into_push_pull_output().set_low();
    // And GND on GPIO27, next in line as well, to enable a strong pulldown for SWCLK
    let mut swclk_pulldown = pins.gpio27.into_push_pull_output().into_pull_type();
    swclk_pulldown.set_low();

    let reader = VccReader {
        pin: adc_pin_0,
        adc,
    };

    // let pwm_slices = pwm::Slices::new(pac.PWM, &mut resets);

    ///////////////////////////////////
    // Voltage translator power
    ///////////////////////////////////

    // let pwm = pwm_slices.pwm2;

    // let mut translator_power = TranslatorPower::new(pins.gpio5.into_push_pull_output(), pwm);

    // translator_power.set_translator_vcc(1800);

    ///////////////////////////////////
    // Target power
    ///////////////////////////////////

    // Configure PWM
    // let pwm = pwm_slices.pwm0;

    // let mut target_power = TargetPower::new(
    //     pins.gpio3.into_push_pull_output(),
    //     pins.gpio7.into_push_pull_output(),
    //     pins.gpio6.into_push_pull_output(),
    //     pins.gpio0.into_push_pull_output(),
    //     pwm,
    // );

    // // target_power.enable_vtgt();
    // target_power.set_vtgt(1800);

    // XXX: ?
    cortex_m::asm::delay(1_000_000);

    let mut io = pins.gpio6;
    let mut ck = pins.gpio7;
    let reset = pins.gpio26;

    let _tdi = pins.gpio17;
    let _dir_tdi = pins.gpio23;

    let vcp_rx = pins.gpio1.into_function().into_pull_type();
    let vcp_tx = pins.gpio0.into_function().into_pull_type();

    // High speed IO
    io.set_drive_strength(OutputDriveStrength::TwelveMilliAmps);
    io.set_slew_rate(OutputSlewRate::Fast);
    ck.set_drive_strength(OutputDriveStrength::TwelveMilliAmps);
    ck.set_slew_rate(OutputSlewRate::Fast);

    let git_version: &'static str = git_version::git_version!();
    let delay = delay.write(Delay::new(core.SYST, clocks.system_clock.freq().raw()));

    let driver: Ws2812Driver = ws2812_pio::Ws2812::new(
        pins.gpio12.into_function().into_pull_type(),
        &mut pio,
        sm0,
        clocks.peripheral_clock.freq(),
        MonoCountDown::new(),
    );
    let board_leds = BoardLeds::new(driver);
    let mut led_manager = LedManager::new(board_leds);
    let host_status_token = led_manager.host_status_token();

    let vcp = VirtualComPort::new(
        pac.UART0,
        (vcp_tx, vcp_rx),
        &mut resets,
        clocks.peripheral_clock.freq(),
    );

    let probe_usb = ProbeUsb::new(
        &usb_bus,
        led_manager.host_status_token(),
        #[cfg(feature = "defmt-bbq")]
        consumer,
    );

    Mono::start(pac.TIMER, &mut resets);

    let dap_hander = dap::create_dap(
        git_version,
        pac.I2C1,
        DynPin::Input(io.into_pull_down_input()),
        DynPin::Input(ck.into_pull_down_input()),
        DynPin::Output(swclk_pulldown),
        DynPin::Input(reset.into_floating_input()),
        clocks.system_clock.freq().raw(),
        delay,
        host_status_token,
        resets,
        64, // only because we don't reassemble multiple USB packets
    );

    let queues = VCPQueues::new(usb_to_uart, uart_to_usb);

    (led_manager, probe_usb, dap_hander, vcp, queues, reader)
}

/// A simple Dynamic pin, meaning it can be output or input.
pub enum DynPin<P, InputPull>
where
    P: PinId,
    InputPull: PullType,
{
    /// The pin is in input mode.
    Input(Pin<P, FunctionSioInput, InputPull>),
    /// The pin is in output mode.
    Output(Pin<P, FunctionSioOutput, InputPull>),
}

#[inline(always)]
pub fn replace_with<T, F: FnOnce(T) -> T>(dest: &mut T, f: F) {
    // SAFETY: We have panic = "abort".
    unsafe { replace_with_or_abort_unchecked(dest, f) }
}

impl<P, InputPull> DynPin<P, InputPull>
where
    P: ValidFunction<FunctionSioInput>,
    P: ValidFunction<FunctionSioOutput>,
    InputPull: PullType,
{
    pub fn into_input(&mut self) {
        replace_with(self, |p| match p {
            DynPin::Input(_) => p,
            DynPin::Output(o) => DynPin::Input(o.into_function().into_pull_type()),
        })
    }

    pub fn into_output(&mut self) {
        replace_with(self, |p| match p {
            DynPin::Input(i) => DynPin::Output(i.into_push_pull_output()),
            DynPin::Output(_) => p,
        })
    }

    pub fn into_output_in_state(&mut self, state: PinState) {
        replace_with(self, |p| {
            match p {
                DynPin::Input(i) => {
                    //
                    DynPin::Output(i.into_push_pull_output_in_state(state))
                }
                DynPin::Output(_) => p,
            }
        })
    }

    /// Note: This function panics if the pin is in the wrong mode.
    pub fn set_high(&mut self) {
        match self {
            DynPin::Input(_) => defmt::panic!("Output operation on input pin"),
            DynPin::Output(o) => {
                o.set_high().ok();
            }
        }
    }

    /// Note: This function panics if the pin is in the wrong mode.
    pub fn set_low(&mut self) {
        match self {
            DynPin::Input(_) => defmt::panic!("Output operation on input pin"),
            DynPin::Output(o) => {
                o.set_low().ok();
            }
        }
    }

    /// Note: If the pin is an output this will only reflect the set state, NOT electrical state.
    pub fn is_high(&mut self) -> bool {
        match self {
            DynPin::Input(i) => i.is_high() == Ok(true),
            DynPin::Output(o) => o.is_set_high() == Ok(true),
        }
    }

    pub fn take<F: rp2040_hal::gpio::Function>(self) -> Pin<P, F, InputPull>
    where
        P: rp2040_hal::gpio::ValidFunction<F>,
    {
        match self {
            DynPin::Input(p) => p.into_function(),
            DynPin::Output(p) => p.into_function(),
        }
    }
}

pub struct VccReader {
    pin: AdcPin<AdcPinType>,
    adc: Adc,
}

impl VccReader {
    pub fn read_mv(&mut self) -> u16 {
        let raw: u16 = nb::block!(self.adc.read(&mut self.pin)).unwrap();

        u16::try_from((u32::from(raw) * 3300) / 4095).expect("overflow u16")
    }
}

pub struct AllIOs {
    pub io: SwdioPin,
    pub ck: SwclkPin,
    pub tdi: TdiPin,
    pub tdo_swo: TdoSwoPin,
    pub reset: ResetPin,
    pub vcp_rx: VcpRxPin,
    pub vcp_tx: VcpTxPin,
}
