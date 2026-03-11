use core::marker::PhantomData;
use core::num::NonZeroU8;
use core::sync::atomic::{AtomicU8, Ordering};
use core::task::Poll;
use portable_atomic::{AtomicBool, Ordering as PAOrdering};

use dap_rs::dap::DapLeds;
use rtic_common::waker_registration::CriticalSectionWakerRegistration;
use rtic_monotonics::fugit::ExtU64;
use rtic_monotonics::Monotonic;
use smart_leds::{SmartLedsWrite, RGB8};

use crate::setup::Mono;

#[derive(Debug, Clone, Copy, PartialEq, defmt::Format)]
enum HostStatus {
    Connected(bool),
    Running(bool),
}

impl From<dap_rs::dap::HostStatus> for HostStatus {
    fn from(value: dap_rs::dap::HostStatus) -> Self {
        match value {
            dap_rs::dap::HostStatus::Connected(c) => Self::Connected(c),
            dap_rs::dap::HostStatus::Running(c) => Self::Running(c),
        }
    }
}

impl From<HostStatus> for NonZeroU8 {
    fn from(value: HostStatus) -> Self {
        let val = match value {
            HostStatus::Connected(false) => 1,
            HostStatus::Connected(true) => 2,
            HostStatus::Running(false) => 3,
            HostStatus::Running(true) => 4,
        };
        unsafe { NonZeroU8::new_unchecked(val) }
    }
}

impl From<NonZeroU8> for HostStatus {
    fn from(value: NonZeroU8) -> Self {
        match value.get() {
            1 => HostStatus::Connected(false),
            2 => HostStatus::Connected(true),
            3 => HostStatus::Running(false),
            4 => HostStatus::Running(true),
            _ => panic!("Invalid value"),
        }
    }
}

pub struct BoardLeds {
    led_driver: crate::setup::Ws2812Driver,
    rgb: RGB8,
}

impl BoardLeds {
    pub fn new(led_driver: crate::setup::Ws2812Driver) -> Self {
        let mut me = Self {
            led_driver,
            rgb: RGB8::new(0, 0, 0),
        };
        me.drive();
        me
    }

    fn drive(&mut self) {
        let _ = self.led_driver.write([self.rgb].iter().copied());
    }

    pub fn state(&self) -> RGB8 {
        self.rgb
    }

    pub fn rgb(&mut self, r: u8, g: u8, b: u8) {
        self.rgb = (r, g, b).into();
        self.drive();
    }

    pub fn red(&mut self) {
        self.rgb(0xff, 0, 0);
    }

    /// R + G = yellow
    pub fn yellow(&mut self) {
        self.rgb(0xff, 0xff, 0);
    }

    pub fn green(&mut self) {
        self.rgb(0, 0xff, 0);
    }

    // G + B = light blue
    pub fn light_blue(&mut self) {
        self.rgb(0, 0xff, 0xff);
    }

    pub fn blue(&mut self) {
        self.rgb(0, 0, 0xff);
    }

    // R + B = purple-ish
    pub fn pink(&mut self) {
        self.rgb(0xff, 0, 0xff);
    }

    // R + G + B = white/purple
    pub fn white(&mut self) {
        self.rgb(0xff, 0xff, 0xff);
    }

    /// Off
    pub fn off(&mut self) {
        self.rgb(0, 0, 0);
    }
}

#[derive(Debug, Clone, Copy, PartialEq, defmt::Format)]
pub enum Vtarget {
    Voltage1V8,
    Voltage3V3,
}

/// A struct that manages the onboard LEDs
///
/// Current color scheme:
/// * Host not connected
///     * No Vtarget detected: Red
///     * 1.8V Vtarget detected: Pink
///     * 3.3V Vtarget detected: White
/// * Host Connected: Yellow
/// * Not running: blue
/// * Running: green
/// * 50ms after starting an I2C transaction: cyan
///
/// After each state change a short delay is introduced to ensure that
/// the color can be noticed, unless it updates to a new state other than
/// Host not connected.
pub struct LedManager {
    leds: BoardLeds,
}

impl LedManager {
    pub fn new(leds: BoardLeds) -> Self {
        Self { leds }
    }

    fn vtarget_storage() -> &'static AtomicU8 {
        static VTARGET_STORAGE: AtomicU8 = AtomicU8::new(0);
        &VTARGET_STORAGE
    }

    fn waker() -> &'static CriticalSectionWakerRegistration {
        static REG: CriticalSectionWakerRegistration = CriticalSectionWakerRegistration::new();
        &REG
    }

    fn host_status_storage() -> &'static AtomicU8 {
        static HOST_STATUS_STORAGE: AtomicU8 = AtomicU8::new(0);
        &HOST_STATUS_STORAGE
    }

    fn i2c_active_storage() -> &'static AtomicBool {
        static I2C_ACTIVE_STORAGE: AtomicBool = AtomicBool::new(false);
        &I2C_ACTIVE_STORAGE
    }

    fn current_host_status() -> Option<HostStatus> {
        let value = Self::host_status_storage().load(Ordering::Relaxed);

        NonZeroU8::new(value).map(HostStatus::from)
    }

    pub fn set_host_status(host_status: Option<dap_rs::dap::HostStatus>) {
        let host_status: Option<HostStatus> = host_status.map(Into::into);
        let value: u8 = host_status
            .map(NonZeroU8::from)
            .map(NonZeroU8::get)
            .unwrap_or(0);

        Self::host_status_storage().store(value, Ordering::Relaxed);

        defmt::debug!("Host status is now {}", host_status);

        // Updating the host status is always a state transition,
        // so we want to wake the waker.
        Self::waker().wake();
    }

    pub fn host_status_token(&mut self) -> HostStatusToken {
        HostStatusToken {
            _phantom: Default::default(),
        }
    }

    pub fn current_vtarget() -> Option<Vtarget> {
        let value = Self::vtarget_storage().load(Ordering::Relaxed);

        if value == 1 {
            Some(Vtarget::Voltage1V8)
        } else if value == 2 {
            Some(Vtarget::Voltage3V3)
        } else {
            None
        }
    }

    pub fn set_current_vtarget(vtarget: Option<Vtarget>) {
        let new_value = if vtarget == Some(Vtarget::Voltage1V8) {
            1
        } else if vtarget == Some(Vtarget::Voltage3V3) {
            2
        } else {
            0
        };

        Self::vtarget_storage().store(new_value, Ordering::Relaxed);

        Self::waker().wake();
    }

    pub fn i2c_active() -> bool {
        Self::i2c_active_storage().load(PAOrdering::Relaxed)
    }

    pub fn set_i2c_active(active: Option<bool>) {
        Self::i2c_active_storage().store(active.unwrap_or(false), PAOrdering::Relaxed);
        Self::waker().wake();
    }

    fn set(&mut self) -> bool {
        let current_vtarget = Self::current_vtarget();
        let current_host_status = Self::current_host_status();

        let is_activity = match (current_vtarget, current_host_status) {
            (Some(current_vtarget), None)
            | (Some(current_vtarget), Some(HostStatus::Connected(false))) => {
                match current_vtarget {
                    Vtarget::Voltage1V8 => self.leds.pink(),
                    Vtarget::Voltage3V3 => self.leds.white(),
                }
                false
            }
            (_, Some(HostStatus::Connected(true))) => {
                self.leds.yellow();
                true
            }
            (_, Some(HostStatus::Running(false))) => {
                self.leds.blue();
                true
            }
            (_, Some(HostStatus::Running(true))) => {
                self.leds.green();
                true
            }
            (None, _) => {
                self.leds.red();
                false
            }
        };

        is_activity
    }

    async fn update(&mut self) {
        use futures_util::{future::select, pin_mut};

        let old_i2c_active = Self::i2c_active_storage().swap(false, PAOrdering::Relaxed);
        if old_i2c_active {
            self.leds.light_blue();
            let wait = self.wait_for_change();
            pin_mut!(wait);
            let timeout = Mono::delay(50.millis());
            pin_mut!(timeout);
            let _ = select(wait, timeout).await;
            return;
        }
        let is_activity = self.set();
        if is_activity {
            // Wait for a little bit so the status can actually be seen, unless
            // it changes to another non-idle state.

            let wait_for_nonactive_status = async {
                loop {
                    let new_status = self.wait_for_change().await;
                    if new_status != Some(HostStatus::Connected(false))
                        && new_status != Some(HostStatus::Running(false))
                    {
                        break;
                    }
                }
            };
            pin_mut!(wait_for_nonactive_status);

            let timeout = Mono::delay(100.millis());
            pin_mut!(timeout);

            select(wait_for_nonactive_status, timeout).await;
        } else {
            let _ = self.wait_for_change().await;
        }
    }

    #[must_use]
    async fn wait_for_change(&mut self) -> Option<HostStatus> {
        let current_vtarget = Self::current_vtarget();
        let current_host_status = Self::current_host_status();

        // Wait for an update to occur
        core::future::poll_fn(|ctx| {
            Self::waker().register(ctx.waker());

            let new_vtarget = Self::current_vtarget();
            let new_host_status = Self::current_host_status();

            if Self::i2c_active() {
                // just wake up the loop
                Poll::Ready(new_host_status)
            } else if new_vtarget != current_vtarget {
                // A change in Vtarget means that a cable was re- or disconnected, in
                // which case knowing the core status is impossible, so we just reset
                // it to the default.
                Self::set_host_status(None);

                Poll::Ready(new_host_status)
            } else if new_host_status != current_host_status {
                Poll::Ready(new_host_status)
            } else {
                Poll::Pending
            }
        })
        .await
    }

    pub async fn run(&mut self) -> ! {
        loop {
            // Set the LEDs to whatever the current state is.
            self.update().await;
        }
    }
}

/// A token that can be used to update the DAP Host
/// status.
#[derive(Debug, Clone, Copy)]
pub struct HostStatusToken {
    _phantom: PhantomData<()>,
}

impl HostStatusToken {
    pub fn record_i2c(&mut self) {
        LedManager::set_i2c_active(Some(true));
    }
}

impl DapLeds for HostStatusToken {
    fn react_to_host_status(&mut self, host_status: dap_rs::dap::HostStatus) {
        LedManager::set_host_status(Some(host_status));
    }
}
