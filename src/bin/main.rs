#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

//! ESP32-C6 v0.5 robot arm firmware:
//! - Direct 14-bit LEDC PWM on GPIO18..21 (yaw, shoulder, elbow, gripper) — no PCA9685
//! - 4x ADC1 pot-wiper real-angle feedback on GPIO0..3 (via 10k/10k dividers)
//! - Zero-jump boot from live ADC angles (staggered soft-start fallback for uncalibrated joints)
//! - 50 Hz live `arm_joints` + 1 Hz `health` telemetry to QuestDB over QWP
//! - Minimal HTTP control server on port 80 (`/`, `/state`, `/cmd`, `/rec`, `/play`)

use core::cell::{Cell, RefCell};
use core::mem::MaybeUninit;
use core::net::{IpAddr, SocketAddr};
use core::sync::atomic::{AtomicBool, AtomicI32, AtomicU32, Ordering::Relaxed};

use embassy_executor::Spawner;
use embassy_net::{
    Runner, Stack, StackResources,
    dns::DnsQueryType,
    tcp::TcpSocket,
    udp::{PacketMetadata, UdpSocket},
};
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use embassy_time::{Duration, Instant, Ticker, Timer, with_timeout};
use esp_backtrace as _;
use esp_hal::{
    analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation},
    clock::CpuClock,
    gpio::DriveMode,
    ledc::{
        LSGlobalClkSource, Ledc, LowSpeed,
        channel::{self, ChannelHW, ChannelIFace},
        timer::{self, TimerIFace},
    },
    peripherals::ADC1,
    rng::Rng,
    time::Rate,
    timer::timg::TimerGroup,
};
use esp_radio::wifi::{
    AuthenticationMethodConfig, Config, ControllerConfig, Interface, PowerSaveMode, WifiController,
    sta::StationConfig,
};
use log::{error, info, warn};
use qwp_embedded::Ring;
use qwp_embedded::sender::{self, Buffers, SharedRing, Stats};
use robot_arm::{
    Arm, BOOT_ORDER, Cal, DEVICE, DT_S, FRAME_MS, HEALTH_COLUMNS, N, Rec, SYMBOLS, WEB_UI_HTML,
    decode_query_param, encode, us_to_duty,
};
use sntpc::{NtpContext, NtpTimestampGenerator, get_time};
use sntpc_net_embassy::UdpSocketWrapper;

esp_bootloader_esp_idf::esp_app_desc!();

macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write($val);
        x
    }};
}

const SSID: &str = env!("WIFI_SSID");
const PASSWORD: &str = env!("WIFI_PASSWORD");
const QUESTDB: &str = env!("QUESTDB_ADDR"); // ip:port of QuestDB's HTTP/QWP endpoint
const NTP_SERVER: &str = "pool.ntp.org";

// Ring buffer budget for ESP32-C6 (~512 KB RAM shared with WiFi)
const RING_RECS: usize = 512; // ~10 s of 50 Hz joint telemetry
const SCRATCH_RECS: usize = 64;
const BODY_LEN: usize = 16 * 1024;
const TCP_TX_LEN: usize = 16 * 1024;

static OFFSET_US: critical_section::Mutex<Cell<i64>> = critical_section::Mutex::new(Cell::new(0));
static SYNCED: AtomicBool = AtomicBool::new(false);
static QWP_STATS: Stats = Stats::new();
static RSSI_DBM: AtomicI32 = AtomicI32::new(0);
static AP_BSSID: critical_section::Mutex<Cell<u64>> = critical_section::Mutex::new(Cell::new(0));
static WIFI_CHANNEL: AtomicU32 = AtomicU32::new(0);
static WIFI_DISCONNECTS: AtomicU32 = AtomicU32::new(0);
static LATEST_HEALTH: critical_section::Mutex<Cell<Option<Rec>>> =
    critical_section::Mutex::new(Cell::new(None));

static ARM: Mutex<CriticalSectionRawMutex, RefCell<Arm>> = Mutex::new(RefCell::new(Arm::new(Cal::new())));
static LAST_ADC_MV: Mutex<CriticalSectionRawMutex, Cell<[f32; N]>> =
    Mutex::new(Cell::new([0.0; N]));

/// A panic reboots cleanly instead of leaving servos frozen.
#[unsafe(no_mangle)]
fn custom_halt() -> ! {
    esp_hal::system::software_reset()
}

fn now_us() -> i64 {
    Instant::now().as_micros() as i64 + critical_section::with(|cs| OFFSET_US.borrow(cs).get())
}

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    esp_println::logger::init_logger_from_env();
    let reset_reason = esp_hal::system::reset_reason().map_or(0, |r| r as i32);
    let peripherals = esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    esp_alloc::heap_allocator!(size: 96 * 1024);
    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    // ---- 4x ADC1 pot-wiper feedback inputs (GPIO0..3, via 10k/10k dividers) ----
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

    // Workaround for esp-hal 1.2.3 + esp-radio on ESP32-C6:
    // Wi-Fi PHY sets APB_SARADC.ctrl.saradc2_pwdet_drv = 1 for PA power detection, which
    // muxes the shared SARADC block away from GPIO pins so ADC1 reads rail at 4095 (~4046 mV).
    // Temporarily clear saradc2_pwdet_drv inside a short (~50 us) critical section per sample
    // and restore it immediately so Wi-Fi TX power control and ADC1 coexist cleanly.
    let mut sample_adcs = || -> [f32; N] {
        const SAMPLES: u32 = 4;
        let sar = unsafe { &*esp_hal::peripherals::APB_SARADC::ptr() };
        macro_rules! read_ch {
            ($pin:expr) => {{
                critical_section::with(|_| {
                    let pwdet = sar.ctrl().read().saradc2_pwdet_drv().bit();
                    if pwdet {
                        sar.ctrl().modify(|_, w| w.saradc2_pwdet_drv().clear_bit());
                    }
                    let v = loop {
                        if let Ok(v) = adc.read_oneshot(&mut $pin) {
                            break v as u32;
                        }
                    };
                    if pwdet {
                        sar.ctrl().modify(|_, w| w.saradc2_pwdet_drv().set_bit());
                    }
                    v
                })
            }};
        }
        let mut s = [0u32; N];
        for _ in 0..SAMPLES {
            s[0] += read_ch!(adc_p0);
            s[1] += read_ch!(adc_p1);
            s[2] += read_ch!(adc_p2);
            s[3] += read_ch!(adc_p3);
        }
        [
            s[0] as f32 / SAMPLES as f32,
            s[1] as f32 / SAMPLES as f32,
            s[2] as f32 / SAMPLES as f32,
            s[3] as f32 / SAMPLES as f32,
        ]
    };

    // ---- 4x direct 14-bit LEDC PWM outputs (GPIO18..21, 50 Hz = 1.22 us/step) ----
    // Workaround for esp-hal 1.2.3 ESP32-C6 bug: set_global_slow_clock(APBClk) selects
    // PLL_F80M (80 MHz, ledc_sclk_sel=1) in hardware, but ls_freq_hw() computes the divisor
    // from apb_clk_frequency() (40 MHz at 160 MHz CPU), running PWM at 2x frequency (100 Hz)
    // and half pulse width. Requesting 25 Hz when freq_hw()==40 MHz yields exact 50.000 Hz,
    // and automatically adapts if a future esp-hal fixes ls_freq_hw() to 80 MHz.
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
        info!("{DEVICE}: LEDC reported_clk=40 MHz (actual PLL_F80M=80 MHz) -> reconfiguring for 25 Hz (50 Hz actual)");
        lstimer0
            .configure(timer::config::Config {
                duty: timer::config::Duty::Duty14Bit,
                clock_source: timer::LSClockSource::APBClk,
                frequency: Rate::from_hz(25),
            })
            .unwrap();
    } else {
        info!("{DEVICE}: LEDC reported_clk={reported_clk} Hz -> 50 Hz");
    }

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
        ch.set_duty_hw(0);
    }

    // ---- Zero-jump boot from live ADC pot feedback (staggered soft-start) ----
    let boot_mv = sample_adcs();
    let booted_from_adc = ARM.lock(|a| a.borrow_mut().init_from_adc(boot_mv));
    if booted_from_adc {
        info!("{DEVICE}: zero-jump boot from live ADC pot feedback");
    } else {
        info!("{DEVICE}: staggered soft-start from park pose (ADC uncalibrated)");
    }
    for j in BOOT_ORDER {
        let us = ARM.lock(|a| {
            let mut arm = a.borrow_mut();
            arm.enabled[j] = true;
            arm.output_us()[j]
        });
        let duty = us_to_duty(us);
        match j {
            0 => ch0.set_duty_hw(duty),
            1 => ch1.set_duty_hw(duty),
            2 => ch2.set_duty_hw(duty),
            _ => ch3.set_duty_hw(duty),
        }
        Timer::after_millis(300).await;
    }

    // Boot self-check: measure actual GPIO18 PWM at 1500 us, 1000 us, and 2000 us to verify set_duty_hw updates cleanly!
    {
        let io_mux = unsafe { &*esp_hal::peripherals::IO_MUX::ptr() };
        io_mux.gpio(18).modify(|_, w| w.fun_ie().set_bit());
        let gpio = unsafe { &*esp_hal::peripherals::GPIO::ptr() };
        let read18 = || (gpio.in_().read().bits() >> 18) & 1 != 0;
        let measure18 = || -> (u64, u64) {
            let deadline = Instant::now() + Duration::from_millis(60);
            while read18() && Instant::now() < deadline {}
            while !read18() && Instant::now() < deadline {}
            let t_rise1 = Instant::now();
            while read18() && Instant::now() < deadline {}
            let t_fall = Instant::now();
            while !read18() && Instant::now() < deadline {}
            let t_rise2 = Instant::now();
            (
                t_fall.saturating_duration_since(t_rise1).as_micros(),
                t_rise2.saturating_duration_since(t_rise1).as_micros(),
            )
        };
        let (h15, p15) = measure18();
        ch0.set_duty_hw(us_to_duty(1000.0));
        Timer::after_millis(25).await;
        let (h10, p10) = measure18();
        ch0.set_duty_hw(us_to_duty(2000.0));
        Timer::after_millis(25).await;
        let (h20, p20) = measure18();
        ch0.set_duty_hw(us_to_duty(1500.0));
        info!("{DEVICE}: GPIO18 PWM verify: 1500->{h15}/{p15} us, 1000->{h10}/{p10} us, 2000->{h20}/{p20} us");
    }

    // ---- QWP ring, Wi-Fi, SNTP, QuestDB sender, HTTP control server ----
    static RING_MEM: static_cell::StaticCell<[MaybeUninit<Rec>; RING_RECS]> =
        static_cell::StaticCell::new();
    let slots = unsafe { RING_MEM.uninit().assume_init_mut() };
    let ring: &'static SharedRing<Rec> = mk_static!(
        SharedRing<Rec>,
        Mutex::new(RefCell::new(Ring::new(&mut slots[..])))
    );

    let station = Config::Station(
        StationConfig::default()
            .with_ssid(SSID.try_into().unwrap())
            .with_authentication(AuthenticationMethodConfig::Wpa2Personal(
                PASSWORD.try_into().unwrap(),
            )),
    );
    let mut controller = WifiController::new(
        peripherals.WIFI,
        ControllerConfig::default().with_initial_config(station),
    )
    .unwrap();
    controller.set_power_saving(PowerSaveMode::None).unwrap();
    let rng = Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;
    let (stack, runner) = embassy_net::new(
        Interface::station(),
        embassy_net::Config::dhcpv4(Default::default()),
        mk_static!(StackResources<6>, StackResources::<6>::new()),
        seed,
    );
    spawner.spawn(connection(controller).unwrap());
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(sntp_task(stack).unwrap());
    let buffers = Buffers {
        body: mk_static!([u8; BODY_LEN], [0; BODY_LEN]),
        tcp_tx: mk_static!([u8; TCP_TX_LEN], [0; TCP_TX_LEN]),
        tcp_rx: mk_static!([u8; 2048], [0; 2048]),
        scratch: mk_static!(
            [MaybeUninit<Rec>; SCRATCH_RECS],
            [const { MaybeUninit::uninit() }; SCRATCH_RECS]
        ),
    };
    spawner.spawn(qwp_task(stack, ring, buffers).unwrap());
    spawner.spawn(http_task(stack).unwrap());

    // ---- 50 Hz control + telemetry loop ----
    info!("{DEVICE}: control loop running at 50 Hz");
    let mut ticker = Ticker::every(Duration::from_millis(FRAME_MS));
    let mut next_health = Instant::now();
    let mut last_duty = [u32::MAX; N];
    loop {
        let now_ms = Instant::now().as_millis();
        let mv = sample_adcs();
        LAST_ADC_MV.lock(|c| c.set(mv));
        let (out_us, snap) = ARM.lock(|a| {
            let mut arm = a.borrow_mut();
            arm.update_adc(mv);
            arm.tick(now_ms, DT_S);
            (
                arm.output_us(),
                (arm.pos, arm.meas, arm.target, arm.stopped),
            )
        });
        let duties = [
            us_to_duty(out_us[0]),
            us_to_duty(out_us[1]),
            us_to_duty(out_us[2]),
            us_to_duty(out_us[3]),
        ];
        if duties[0] != last_duty[0] { ch0.set_duty_hw(duties[0]); last_duty[0] = duties[0]; }
        if duties[1] != last_duty[1] { ch1.set_duty_hw(duties[1]); last_duty[1] = duties[1]; }
        if duties[2] != last_duty[2] { ch2.set_duty_hw(duties[2]); last_duty[2] = duties[2]; }
        if duties[3] != last_duty[3] { ch3.set_duty_hw(duties[3]); last_duty[3] = duties[3]; }

        let synced = SYNCED.load(Relaxed);
        if synced {
            record(
                ring,
                Rec::Joints {
                    t_us: now_us(),
                    pos: snap.0,
                    meas: snap.1,
                    target: snap.2,
                    stopped: snap.3,
                },
            );
            if Instant::now() >= next_health {
                next_health += Duration::from_secs(1);
                report_health(ring, reset_reason);
            }
        } else {
            next_health = Instant::now();
        }
        ticker.next().await;
    }
}

fn record(ring: &SharedRing<Rec>, rec: Rec) {
    ring.lock(|r| r.borrow_mut().push(rec));
}

fn report_health(ring: &SharedRing<Rec>, reset_reason: i32) {
    ring.lock(|r| {
        let mut r = r.borrow_mut();
        let s = &QWP_STATS;
        let values: [i32; HEALTH_COLUMNS.len()] = [
            r.dropped as i32,
            s.tx_bytes.swap(0, Relaxed) as i32,
            s.encode_us.swap(0, Relaxed) as i32,
            RSSI_DBM.load(Relaxed),
            WIFI_CHANNEL.load(Relaxed) as i32,
            esp_alloc::HEAP.free() as i32,
            WIFI_DISCONNECTS.load(Relaxed) as i32,
            s.reconnects.load(Relaxed) as i32,
            r.len() as i32,
            s.acks.load(Relaxed) as i32,
            s.rejected.load(Relaxed) as i32,
            s.last_error.load(Relaxed) as i32,
            Instant::now().as_secs() as i32,
            reset_reason,
        ];
        let health = Rec::Health {
            t_us: now_us(),
            ap_bssid: critical_section::with(|cs| AP_BSSID.borrow(cs).get()),
            values,
        };
        if r.len() == r.capacity() {
            critical_section::with(|cs| LATEST_HEALTH.borrow(cs).set(Some(health)));
        } else {
            r.push(health);
        }
    });
}

/// Minimal embedded HTTP server on port 80: serves the browser UI (`/`) and JSON/text control API.
#[embassy_executor::task]
async fn http_task(stack: Stack<'static>) {
    stack.wait_config_up().await;
    if let Some(cfg) = stack.config_v4() {
        info!("http: open http://{}/", cfg.address.address());
    }
    let mut rx_buf = [0u8; 1024];
    let mut tx_buf = [0u8; 2048];
    let mut req_buf = [0u8; 512];
    let mut json_buf = [0u8; 384];
    let mut cmd_buf = [0u8; 96];

    loop {
        let mut sock = TcpSocket::new(stack, &mut rx_buf, &mut tx_buf);
        sock.set_timeout(Some(Duration::from_secs(5)));
        if sock.accept(80).await.is_err() {
            continue;
        }
        if let Ok(n) = sock.read(&mut req_buf).await
            && n > 0
            && let Ok(req) = core::str::from_utf8(&req_buf[..n])
            && let Some(first_line) = req.lines().next()
            && let Some(path) = first_line.split_whitespace().nth(1)
        {
            let now_ms = Instant::now().as_millis();
            if path == "/" {
                let _ = write_http(&mut sock, "text/html", WEB_UI_HTML.as_bytes()).await;
            } else if path.starts_with("/adc") {
                let mv = LAST_ADC_MV.lock(|c| c.get());
                let len = format_adc_json(&mut json_buf, mv);
                let _ = write_http(&mut sock, "application/json", &json_buf[..len]).await;
            } else if path.starts_with("/state") {
                let len = ARM.lock(|a| a.borrow().state_json(&mut json_buf));
                let _ = write_http(&mut sock, "application/json", &json_buf[..len]).await;
            } else if path.starts_with("/cmd") {
                let reply = match decode_query_param(path, "c", &mut cmd_buf) {
                    Some(c) => ARM.lock(|a| a.borrow_mut().handle_command(c, now_ms)),
                    None => "error: missing c",
                };
                let _ = write_http(&mut sock, "text/plain", reply.as_bytes()).await;
            } else if path.starts_with("/rec") {
                let on = decode_query_param(path, "on", &mut cmd_buf) == Some("1");
                ARM.lock(|a| {
                    if on {
                        a.borrow_mut().start_recording(now_ms);
                    } else {
                        a.borrow_mut().stop_recording(now_ms);
                    }
                });
                let _ = write_http(&mut sock, "text/plain", b"ok").await;
            } else if path.starts_with("/play") {
                ARM.lock(|a| a.borrow_mut().start_playback(now_ms));
                let _ = write_http(&mut sock, "text/plain", b"ok").await;
            } else {
                let _ = write_all(&mut sock, b"HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n").await;
            }
        }
        let _ = sock.flush().await;
        sock.close();
    }
}

async fn write_http(sock: &mut TcpSocket<'_>, content_type: &str, body: &[u8]) -> Result<(), ()> {
    let mut hdr = [0u8; 160];
    let n = format_header(&mut hdr, content_type, body.len());
    write_all(sock, &hdr[..n]).await?;
    write_all(sock, body).await
}

fn format_adc_json(buf: &mut [u8], mv: [f32; N]) -> usize {
    use core::fmt::Write;
    struct W<'a>(&'a mut [u8], usize);
    impl Write for W<'_> {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let end = self.1 + s.len();
            if end > self.0.len() {
                return Err(core::fmt::Error);
            }
            self.0[self.1..end].copy_from_slice(s.as_bytes());
            self.1 = end;
            Ok(())
        }
    }
    let mut w = W(buf, 0);
    let _ = write!(
        w,
        "{{\"mv\":[{:.1},{:.1},{:.1},{:.1}]}}",
        mv[0], mv[1], mv[2], mv[3]
    );
    w.1
}

fn format_header(buf: &mut [u8], ct: &str, len: usize) -> usize {
    use core::fmt::Write;
    struct W<'a>(&'a mut [u8], usize);
    impl Write for W<'_> {
        fn write_str(&mut self, s: &str) -> core::fmt::Result {
            let end = self.1 + s.len();
            if end > self.0.len() {
                return Err(core::fmt::Error);
            }
            self.0[self.1..end].copy_from_slice(s.as_bytes());
            self.1 = end;
            Ok(())
        }
    }
    let mut w = W(buf, 0);
    let _ = write!(
        w,
        "HTTP/1.1 200 OK\r\nContent-Type: {ct}\r\nContent-Length: {len}\r\nConnection: close\r\n\r\n"
    );
    w.1
}

async fn write_all(sock: &mut TcpSocket<'_>, mut data: &[u8]) -> Result<(), ()> {
    while !data.is_empty() {
        match sock.write(data).await {
            Ok(0) | Err(_) => return Err(()),
            Ok(n) => data = &data[n..],
        }
    }
    Ok(())
}

#[embassy_executor::task]
async fn qwp_task(stack: Stack<'static>, ring: &'static SharedRing<Rec>, buffers: Buffers<Rec>) {
    let rng = Rng::new();
    let config = sender::Config {
        addr: QUESTDB.parse().expect("QUESTDB_ADDR must be ipv4:port"),
        client_id: concat!("robot-arm/", env!("CARGO_PKG_VERSION")),
        symbols: &SYMBOLS,
        batch_interval: Duration::from_millis(200),
        stats: &QWP_STATS,
    };
    sender::run(
        stack,
        ring,
        buffers,
        &config,
        || rng.random(),
        || critical_section::with(|cs| LATEST_HEALTH.borrow(cs).take()),
        encode,
    )
    .await
}

#[embassy_executor::task]
async fn connection(mut controller: WifiController<'static>) {
    loop {
        match controller.connect_async().await {
            Ok(_) => {
                info!("wifi connected");
                let gone = loop {
                    if let Ok(r) = with_timeout(
                        Duration::from_secs(1),
                        controller.wait_for_disconnect_async(),
                    )
                    .await
                    {
                        break r;
                    }
                    RSSI_DBM.store(controller.rssi().unwrap_or(0), Relaxed);
                    if let Ok(ap) = controller.ap_info() {
                        let bssid = ap.bssid.iter().fold(0u64, |a, b| a << 8 | *b as u64);
                        critical_section::with(|cs| AP_BSSID.borrow(cs).set(bssid));
                        WIFI_CHANNEL.store(ap.channel as u32, Relaxed);
                    }
                };
                RSSI_DBM.store(0, Relaxed);
                critical_section::with(|cs| AP_BSSID.borrow(cs).set(0));
                WIFI_CHANNEL.store(0, Relaxed);
                WIFI_DISCONNECTS.fetch_add(1, Relaxed);
                warn!("wifi disconnected: {gone:?}");
            }
            Err(e) => error!("wifi connect failed: {e:?}"),
        }
        Timer::after_secs(5).await
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, Interface>) {
    runner.run().await
}

#[derive(Clone, Copy)]
struct NtpNow(i64);

impl NtpTimestampGenerator for NtpNow {
    fn init(&mut self) {
        self.0 = now_us();
    }
    fn timestamp_sec(&self) -> u64 {
        (self.0 / 1_000_000) as u64
    }
    fn timestamp_subsec_micros(&self) -> u32 {
        (self.0 % 1_000_000) as u32
    }
}

#[embassy_executor::task]
async fn sntp_task(stack: Stack<'static>) {
    let (mut rx_meta, mut tx_meta) = ([PacketMetadata::EMPTY; 4], [PacketMetadata::EMPTY; 4]);
    let (mut rx, mut tx) = ([0u8; 512], [0u8; 512]);
    stack.wait_config_up().await;
    let mut sock = UdpSocket::new(stack, &mut rx_meta, &mut rx, &mut tx_meta, &mut tx);
    sock.bind(123).unwrap();
    let sock = UdpSocketWrapper::new(sock);
    loop {
        let synced = match stack.dns_query(NTP_SERVER, DnsQueryType::A).await {
            Ok(addrs) if !addrs.is_empty() => {
                let server = SocketAddr::from((IpAddr::from(addrs[0]), 123));
                match get_time(server, &sock, NtpContext::new(NtpNow(0))).await {
                    Ok(t) => {
                        critical_section::with(|cs| {
                            let o = OFFSET_US.borrow(cs);
                            o.set(o.get() + t.offset());
                        });
                        info!("sntp: offset step {} µs", t.offset());
                        SYNCED.store(true, Relaxed);
                        true
                    }
                    Err(e) => {
                        warn!("sntp: {e:?}");
                        false
                    }
                }
            }
            r => {
                warn!("sntp dns: {r:?}");
                false
            }
        };
        Timer::after_secs(if synced { 300 } else { 5 }).await;
    }
}
