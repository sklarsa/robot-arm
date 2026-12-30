#![no_std]
#![no_main]

//! Minimal ESP32-C6 bench-centering firmware (no Wi-Fi / no env vars required).
//! Drives GPIO18, GPIO19, GPIO20, and GPIO21 at exact 50 Hz / 1500 us so you can
//! plug in servos one-by-one (or all 4 at once) to center them before fitting horns.

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_backtrace as _;
use esp_hal::{
    analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation},
    clock::CpuClock,
    gpio::{DriveMode, Input, InputConfig, Pull},
    ledc::{
        LSGlobalClkSource, Ledc, LowSpeed,
        channel::{self, ChannelHW, ChannelIFace},
        timer::{self, TimerIFace},
    },
    peripherals::ADC1,
    time::Rate,
    timer::timg::TimerGroup,
};
use log::info;
use robot_arm::us_to_duty;

esp_bootloader_esp_idf::esp_app_desc!();

#[unsafe(no_mangle)]
fn custom_halt() -> ! {
    esp_hal::system::software_reset()
}

#[esp_rtos::main]
async fn main(_spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    // 4x ADC1 inputs (optional pot-wiper readout on GPIO0..3)
    let mut adc_cfg = AdcConfig::new();
    let mut adc_p0 = adc_cfg.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO0,
        Attenuation::_11dB,
    );
    let mut adc_p1 = adc_cfg.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO1,
        Attenuation::_11dB,
    );
    let mut adc_p2 = adc_cfg.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO2,
        Attenuation::_11dB,
    );
    let mut adc_p3 = adc_cfg.enable_pin_with_cal::<_, AdcCalCurve<ADC1<'static>>>(
        peripherals.GPIO3,
        Attenuation::_11dB,
    );
    let mut adc = Adc::new(peripherals.ADC1, adc_cfg);

    // 50 Hz 14-bit LEDC PWM on GPIO18..21 (with esp-hal 1.2.3 ESP32-C6 PLL_F80M/40MHz workaround)
    let mut ledc = Ledc::new(peripherals.LEDC);
    ledc.set_global_slow_clock(LSGlobalClkSource::APBClk);
    let mut lstimer0 = ledc.timer::<LowSpeed>(timer::Number::Timer0);
    lstimer0
        .configure(timer::config::Config {
            duty: timer::config::Duty::Duty14Bit,
            clock_source: timer::LSClockSource::APBClk,
            frequency: Rate::from_hz(50),
        })
        .unwrap();
    let reported_clk = lstimer0.freq().map(|r| r.as_hz()).unwrap_or(0);
    if reported_clk == 40_000_000 {
        lstimer0
            .configure(timer::config::Config {
                duty: timer::config::Duty::Duty14Bit,
                clock_source: timer::LSClockSource::APBClk,
                frequency: Rate::from_hz(25),
            })
            .unwrap();
    }

    let boot_btn = Input::new(peripherals.GPIO9, InputConfig::default().with_pull(Pull::Up));

    let duty_1300 = us_to_duty(1300.0);
    let duty_1700 = us_to_duty(1700.0);
    let duty_1500 = us_to_duty(1500.0);
    let mut ch0 = ledc.channel(channel::Number::Channel0, peripherals.GPIO18);
    let mut ch1 = ledc.channel(channel::Number::Channel1, peripherals.GPIO19);
    let mut ch2 = ledc.channel(channel::Number::Channel2, peripherals.GPIO20);
    let mut ch3 = ledc.channel(channel::Number::Channel3, peripherals.GPIO21);
    for ch in [&mut ch0, &mut ch1, &mut ch2, &mut ch3] {
        ch.configure(channel::config::Config {
            timer: &lstimer0,
            duty_pct: 0,
            drive_mode: DriveMode::PushPull,
        })
        .unwrap();
    }

    macro_rules! set_all {
        ($duty:expr) => {{
            ch0.set_duty_hw($duty);
            ch1.set_duty_hw($duty);
            ch2.set_duty_hw($duty);
            ch3.set_duty_hw($duty);
        }};
    }

    // Wiggle 1300 -> 1700 -> 1500 us on boot so you can see/hear the servo move and confirm centering
    info!("center: wiggle test 1300 -> 1700 -> 1500 us");
    set_all!(duty_1300);
    Timer::after_millis(450).await;
    set_all!(duty_1700);
    Timer::after_millis(450).await;
    set_all!(duty_1500);
    Timer::after_millis(50).await;

    // Measure actual GPIO18 pulse width to confirm exact 1500 / 20000 us
    {
        let io_mux = unsafe { &*esp_hal::peripherals::IO_MUX::ptr() };
        io_mux.gpio(18).modify(|_, w| w.fun_ie().set_bit());
        let gpio = unsafe { &*esp_hal::peripherals::GPIO::ptr() };
        let read18 = || (gpio.in_().read().bits() >> 18) & 1 != 0;
        let deadline = Instant::now() + Duration::from_millis(60);
        while read18() && Instant::now() < deadline {}
        while !read18() && Instant::now() < deadline {}
        let t_rise1 = Instant::now();
        while read18() && Instant::now() < deadline {}
        let t_fall = Instant::now();
        while !read18() && Instant::now() < deadline {}
        let t_rise2 = Instant::now();
        info!(
            "center: GPIO18..21 holding 1500 us (measured GPIO18: {}/{} us). Press BOOT to re-wiggle.",
            t_fall.saturating_duration_since(t_rise1).as_micros(),
            t_rise2.saturating_duration_since(t_rise1).as_micros()
        );
    }

    macro_rules! read_ch {
        ($pin:expr) => {{
            loop {
                if let Ok(v) = adc.read_oneshot(&mut $pin) {
                    break v;
                }
            }
        }};
    }

    let mut ticks = 0u32;
    loop {
        if boot_btn.is_low() {
            info!("center: BOOT pressed -> wiggle 1300 -> 1700 -> 1500 us");
            set_all!(duty_1300);
            Timer::after_millis(450).await;
            set_all!(duty_1700);
            Timer::after_millis(450).await;
            set_all!(duty_1500);
            while boot_btn.is_low() {
                Timer::after_millis(20).await;
            }
            info!("center: holding 1500 us");
        }
        if ticks % 50 == 0 {
            let r0 = read_ch!(adc_p0);
            let r1 = read_ch!(adc_p1);
            let r2 = read_ch!(adc_p2);
            let r3 = read_ch!(adc_p3);
            info!("center: 1500 us active | ADC GPIO0..3 = [{r0}, {r1}, {r2}, {r3}] mV");
        }
        ticks = ticks.wrapping_add(1);
        Timer::after_millis(20).await;
    }
}
