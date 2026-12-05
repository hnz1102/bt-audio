
//! A2DP sink for the original ESP32: receives audio from a phone/PC over
//! Bluetooth Classic and plays it out through two TAS5754M amplifiers (main
//! L/R and woofer) fed by the same I2S line.
//!
//! The 2.1ch crossover (150 Hz, LR4) runs on the ESP32. Each 32-bit I2S slot
//! carries two 16-bit samples: the high-passed main signal in the upper half
//! and the low-passed mono woofer signal in the lower half. The main amplifier
//! reads the upper half; the woofer amplifier skips 16 SCLKs (P0-R41 I2S
//! shift) and reads the lower half.
//!
//! BT data callback -> bounded channel -> I2S writer thread, so a slow I2S
//! write never stalls the Bluetooth stack. A second thread reads the two
//! volume knobs (master, and bass relative to it) and writes the amplifiers'
//! digital volume over I2C.
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Hiroshi Nakajima
#![allow(non_upper_case_globals)]

use std::ffi::CString;
use std::slice;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicI8, AtomicU32, AtomicU8, AtomicUsize, Ordering};
use std::sync::mpsc::{sync_channel, SyncSender};
use std::sync::{Arc, Mutex, OnceLock};
use std::thread;
use std::time::{Duration, Instant};

use anyhow::Result;
use esp_idf_svc::hal::cpu::Core;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::task::thread::ThreadSpawnConfiguration;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys::bt_shim::*;
use esp_idf_svc::sys::*;
use log::{error, info, warn};

mod bt;
mod clock;
mod config;
mod crash;
mod crossover;
mod net;
mod syslog;
mod usbpd;
mod web;

const DEFAULT_SAMPLE_RATE: u32 = 44_100;
// Crossover between the main speakers and the woofer, Hz: the main high-pass
// and the woofer low-pass (the same unless unlinked in the web UI). Set from
// the `crossover_hz` / `crossover_lp_hz` settings; the writer thread picks up
// changes.
static CROSSOVER_HZ: AtomicU32 = AtomicU32::new(150);
static CROSSOVER_LP_HZ: AtomicU32 = AtomicU32::new(150);

pub fn set_crossover_hz(hp_hz: u32, lp_hz: u32) {
    CROSSOVER_HZ.store(hp_hz, Ordering::Relaxed);
    CROSSOVER_LP_HZ.store(lp_hz, Ordering::Relaxed);
}
// Subsonic high-pass on the woofer in Hz (0 = off): below this the woofer
// cannot play, and the content only makes the cone buzz at high volume. Set
// from the `subsonic_hz` setting; the writer thread picks up changes.
static SUBSONIC_HZ: AtomicU32 = AtomicU32::new(30);

// Woofer bass EQ (peaking boost): centre frequency in Hz and boost in dB
// (0 = off). Set from the `bass_eq_hz` / `bass_eq_db` settings.
static BASS_EQ_HZ: AtomicU32 = AtomicU32::new(60);
static BASS_EQ_DB: AtomicU32 = AtomicU32::new(6);

pub fn set_bass_eq(hz: u32, db: u32) {
    BASS_EQ_HZ.store(hz, Ordering::Relaxed);
    BASS_EQ_DB.store(db, Ordering::Relaxed);
}

// Graphic EQ band gains in 0.5 dB units (25 Hz band first), from the `geq`
// setting; the writer thread picks up changes.
static GEQ_HALF_DB: [AtomicI8; 30] = [const { AtomicI8::new(0) }; 30];

pub fn set_geq(gains_db: &[f32; 30]) {
    for (a, g) in GEQ_HALF_DB.iter().zip(gains_db) {
        a.store((g * 2.0).round().clamp(-24.0, 24.0) as i8, Ordering::Relaxed);
    }
}

pub fn set_subsonic_hz(hz: u32) {
    SUBSONIC_HZ.store(hz, Ordering::Relaxed);
}

// Processing mode, set from the `direct_mode` setting; switching crossfades
// over one packet.
// - MODE_21: 2.1 crossover, filters, EQ and limiters.
// - MODE_DIRECT: the Bluetooth PCM goes to the main amplifier's L/R with only
//   the main volume applied (no software gain, crossover, filters, EQ or
//   limiter); the woofer is silent. At full volume the samples pass bit for
//   bit.
// - MODE_DIRECT_WOOFER: L/R as in MODE_DIRECT, and the woofer plays the
//   (L+R)/2 low-pass with the subsonic filter, bass EQ, bass knob and limiter
//   as in 2.1 (without the software gain, so it keeps its level against the
//   direct L/R). Needs split I2S slots; otherwise it is MODE_DIRECT.
pub const MODE_21: u8 = 0;
pub const MODE_DIRECT: u8 = 1;
pub const MODE_DIRECT_WOOFER: u8 = 2;
pub static MODE: AtomicU8 = AtomicU8::new(MODE_21);

pub fn set_mode(mode: u8) {
    if MODE.swap(mode, Ordering::Relaxed) != mode {
        info!(
            "audio: {}",
            match mode {
                MODE_DIRECT => "direct mode (L/R only, volume only)",
                MODE_DIRECT_WOOFER => "direct mode with woofer (L/R direct, woofer low-pass)",
                _ => "2.1 mode (crossover)",
            }
        );
    }
}

/// Main L/R bypass the processing (either direct mode).
fn main_direct() -> bool {
    MODE.load(Ordering::Relaxed) != MODE_21
}

/// The woofer plays (2.1, or direct with woofer on split slots).
fn woofer_on() -> bool {
    match MODE.load(Ordering::Relaxed) {
        MODE_21 => true,
        MODE_DIRECT_WOOFER => SPLIT_WOOFER,
        _ => false,
    }
}

// Software gain in Q8 fixed point (256 = 1.0x). Samples are clamped, so large
// values clip loud material. Set from the web UI settings.
static GAIN_Q8: AtomicI32 = AtomicI32::new(256);
// Jitter buffer between the BT task and the I2S writer. A2DP packets (about
// 4 KB / 23 ms each at 44.1 kHz) are queued as 16-bit PCM, which costs half
// the memory of the 32-bit I2S DMA buffers (~43 ms). Some sources (Windows)
// pause and then send a burst; the buffer rides that out.
// Playback starts, and restarts after the buffer ran dry, once PREFILL_MS of
// audio is queued (or after PREFILL_MAX, e.g. for a short sound). Kept below
// what the heap allows (~25 KB of buffer) so a burst on top still fits.
const PREFILL_MS: usize = 80;
const PREFILL_MAX: Duration = Duration::from_millis(400);
// Most PCM bytes queued (~185 ms at 44.1 kHz); a packet beyond it is dropped.
const QUEUE_MAX_BYTES: usize = 32 * 1024;
// A packet is dropped rather than queued when the free heap would fall below
// this, so WiFi and Bluetooth keep enough memory.
const HEAP_FLOOR: usize = 12 * 1024;
// Channel slots; the byte limit above is what bounds the queue.
const QUEUE_SLOTS: usize = 16;
// No packet for this long: the DMA (~43 ms) has run dry, so buffer again.
const GAP: Duration = Duration::from_millis(60);

// I2S pins for the amplifiers. MCLK (256 x fs) must be GPIO0, 1 or 3 on the ESP32.
const PIN_BCK: i32 = 26;
const PIN_WS: i32 = 25;
const PIN_DOUT: i32 = 22;
const PIN_MCLK: i32 = 0;

// I2C bus shared by both amplifiers, with external pull-ups.
const PIN_SDA: i32 = 21;
const PIN_SCL: i32 = 18;
// The AP33772S USB PD sink controller (0x52) shares this bus; it supplies PVDD.
// The highest voltage the source offers up to the `pd_max_mv` setting is
// requested; the TAS5754M is rated for PVDD up to 26.4 V.
// How often the measured USB PD output is logged (and so sent to syslog).
const PD_LOG_INTERVAL: Duration = Duration::from_secs(60);
// How often usbpd::poll measures the USB PD output (and retries a failed
// negotiation every minute).
const PD_POLL_INTERVAL: Duration = Duration::from_secs(5);
// How often the USB PD output current is sampled for the average / maximum in
// the periodic log (one 1-byte I2C read each).
const CURRENT_SAMPLE_INTERVAL: Duration = Duration::from_millis(200);
// 7-bit addresses, set by the ADR0/ADR1 straps (0x98 / 0x9A in 8-bit form).
const AMP_MAIN: u8 = 0x4C; // U400: main L/R
const AMP_WOOFER: u8 = 0x4D; // U401: woofer

// SPK_MUTE of both amplifiers: high = play, low = soft mute. A 100k pull-down
// keeps them muted until the firmware drives the pin.
const PIN_MUTE: i32 = 13;
// SPK_FAULT of both amplifiers, wired together, active low (external pull-up).
const PIN_FAULT: i32 = 34;

// Volume knobs (ADC1): 10k potentiometers between 3.3 V and GND.
const PIN_VOL_MAIN: i32 = 33;
const PIN_VOL_WOOFER: i32 = 35;
const ADC_SAMPLES: i32 = 16;
// After a failed I2C access to a fitted amplifier it is left alone this long,
// so it is not hammered with transfers that are never acknowledged.
const AMP_RETRY: Duration = Duration::from_secs(5);
// Volume knobs are 10k B-taper (linear) pots: fraction of the full voltage at
// half rotation (0.5 for a linear B pot, 0.15 for the common 15 % A curve).
const POT_TAPER_MID: f32 = 0.5;
// Each pot has 1 kOhm between its low end and GND, so its counter-clockwise
// stop reads about 0.3 V (0.25-0.37 V with the pot's tolerance), clear of the
// ESP32 ADC's dead zone below ~0.15 V. That stop reading (the knob's floor) is
// learned: the lowest reading seen, kept in NVS. Readings below floor +
// KNOB_MUTE_MARGIN mute; a muted knob unmutes only above floor +
// KNOB_UNMUTE_MARGIN, so noise around the threshold cannot switch the sound
// on and off. Until the knob has been at its stop the floor is
// KNOB_FLOOR_DEFAULT, above the expected stop reading. The ADC saturates near
// ADC_MAX. At the stop the reading still wanders about 35 counts above the
// floor (the floor is its lowest value), so the mute point sits above that
// band and the unmute point a further 40 counts up (more than
// KNOB_RAW_HYSTERESIS): a knob left at its stop never toggles the mute.
const KNOB_FLOOR_DEFAULT: i32 = 500;
// Readings below this are not learned as the floor: with the 1 kOhm fitted
// the stop never reads this low, so it can only be a glitch (or a pot
// without the resistor, which then still mutes below KNOB_FLOOR_MIN + margin).
const KNOB_FLOOR_MIN: i32 = 100;
const KNOB_MUTE_MARGIN: i32 = 60;
const KNOB_UNMUTE_MARGIN: i32 = 100;
// A learned floor is written to NVS once it is this far below the stored one.
const KNOB_FLOOR_SAVE_STEP: i32 = 4;
// Knob movement (fraction of the rotation) needed before the volume follows.
const KNOB_HYSTERESIS: f32 = 0.01;
// A volume register is rewritten only when the target moves this many 0.5 dB
// steps away from it.
const VOL_HYSTERESIS: f32 = 1.0;
// Smoothing of the knob ADC readings (one-pole, per 20 ms poll).
const KNOB_SMOOTHING: f32 = 0.15;
// ADC counts (of 4095) a smoothed reading must move before the knob counts as
// turned.
const KNOB_RAW_HYSTERESIS: f32 = 16.0;
const KNOB_SETTLE: u32 = 2;
// While checking the knob floor: log the knob readings this often (None
// turns the log off).
const KNOB_LOG_INTERVAL: Option<Duration> = None;
// Bass knob: woofer level relative to the master volume, +-12 dB around
// mid rotation, in 0.5 dB steps.
const BASS_RANGE_STEPS: i32 = 24;
// Most woofer boost (0.5 dB steps) applied digitally when the amplifier is
// already at the PVDD ceiling; set by the controls thread.
const WOOFER_BOOST_MAX_STEPS: i32 = 12;
// Digital volume (linear gain as f32 bits) for the main and woofer paths, set
// by the controls thread and ramped by the audio path. 0 = muted.
static MAIN_VOL_GAIN: AtomicU32 = AtomicU32::new(0);
static WOOFER_VOL_GAIN: AtomicU32 = AtomicU32::new(0);
const ADC_MAX: i32 = 4000;

// TAS5754M registers (page 0). Volume is 0.5 dB per step: 0x30 = 0 dB.
const REG_PAGE: u8 = 0x00;
const REG_BOOK: u8 = 0x7F;
const REG_MUTE: u8 = 0x03;
const REG_FORMAT: u8 = 0x28;
const REG_I2S_SHIFT: u8 = 0x29;
const REG_VOL_LINK: u8 = 0x3C;
const REG_VOL_B: u8 = 0x3D;
const REG_CLOCK_STATUS: u8 = 0x5E;
const VOL_0DB: i32 = 0x30;
// SCLKs the woofer amplifier skips to reach the lower half of each slot.
const WOOFER_SHIFT: u8 = 16;
/// true: 32-bit I2S slots carrying a separate low-passed woofer word (read by
/// the woofer amplifier through R41), so the crossover runs on the ESP32.
/// false: plain 16-bit I2S (BCK 32 fs), both amplifiers play the same full-range
/// stereo signal and the crossover is off.
const SPLIT_WOOFER: bool = true;
// The master knob spans 0 dB (fully clockwise) down by the `vol_range_db`
// setting, in 0.5 dB steps.
static VOL_RANGE_STEPS: AtomicI32 = AtomicI32::new(120);
// Speaker amplifier gain set by the SPK_GAIN/FREQ divider (150k from GVDD_REG,
// 750k to GND: ~5.8 V = 26 dBV mode). At 26.4 dBV digital full scale would
// need a ~30 V peak, more than PVDD, so the amplifier output clips on loud
// passages (heard as crackling, mostly on the woofer).
const AMP_GAIN_DBV: f32 = 26.427;
// Fraction of PVDD the BTL output can swing to before clipping (output stage
// drop under load).
const PVDD_SWING: f32 = 0.9;
// Extra attenuation (0.5 dB steps) applied on top of the knob so full scale
// stays below PVDD; recalculated from the measured PVDD.
static VOL_CEIL_STEPS: AtomicI32 = AtomicI32::new(0);

/// Applies the audio settings (the web UI's Audio tab) at once.
pub fn apply_audio(c: &config::Config) {
    set_gain_q8(c.gain_q8());
    set_vol_range_db(c.vol_range_db());
    set_subsonic_hz(c.subsonic_hz());
    set_crossover_hz(c.crossover_hz(), c.crossover_lp_hz());
    set_bass_eq(c.bass_eq_hz(), c.bass_eq_db());
    set_mode(c.mode());
    set_geq(&c.geq());
}

pub fn set_gain_q8(gain: i32) {
    GAIN_Q8.store(gain, Ordering::Relaxed);
}

pub fn set_vol_range_db(db: i32) {
    VOL_RANGE_STEPS.store(db * 2, Ordering::Relaxed);
}

enum Msg {
    Pcm(Vec<u8>),
    Rate(u32),
}

static AUDIO_TX: OnceLock<SyncSender<Msg>> = OnceLock::new();

fn main() -> Result<()> {
    link_patches();
    syslog::init();
    crash::install();

    // Bluetooth and the settings are stored in NVS.
    let _nvs = EspDefaultNvsPartition::take()?;
    crash::collect();
    let cfg = Arc::new(Mutex::new(config::Config::load()));
    let (device_name, pd_max_mv) = {
        let c = cfg.lock().unwrap();
        clock::set_timezone(&c.timezone);
        apply_audio(&c);
        config::init_profiles(&c);
        (c.bt_name.clone(), c.pd_max_mv())
    };

    // Stay muted until the amplifiers are configured and audio starts.
    init_gpio()?;

    // The I2C interrupt is allocated on the core that installs the driver.
    // Keep it off CPU0, where the Bluetooth controller and WiFi run: there it
    // stalled in its handler and tripped the interrupt watchdog.
    ThreadSpawnConfiguration { name: Some(b"i2c-init\0"), pin_to_core: Some(Core::Core1), ..Default::default() }
        .set()?;
    let i2c = thread::spawn(|| esp!(unsafe { bt_shim_i2c_start(PIN_SDA, PIN_SCL) }));
    ThreadSpawnConfiguration::default().set()?;
    i2c.join().map_err(|_| anyhow::anyhow!("I2C init thread panicked"))??;

    // Bring up the supply first so PVDD is present when the amplifiers start.
    match usbpd::enable_output(pd_max_mv) {
        Ok(mv) => info!("USB PD output on at {mv} mV"),
        Err(e) => error!("USB PD output not enabled: {e}"),
    }
    esp!(unsafe { bt_shim_adc_add(PIN_VOL_MAIN) })?;
    esp!(unsafe { bt_shim_adc_add(PIN_VOL_WOOFER) })?;
    esp!(unsafe { bt_shim_i2s_start(DEFAULT_SAMPLE_RATE, PIN_BCK, PIN_WS, PIN_DOUT, PIN_MCLK, if SPLIT_WOOFER { 32 } else { 16 }) })?;

    // The amplifiers detect their clocks from MCLK / BCK / LRCK, so configure
    // them once the I2S clocks are running.
    thread::sleep(Duration::from_millis(100));
    // An amplifier that does not answer here is treated as not fitted and is
    // left alone until the next boot; the other one runs on its own.
    for (i, addr) in [AMP_MAIN, AMP_WOOFER].into_iter().enumerate() {
        match amp_init(addr) {
            Ok(()) => AMP_PRESENT[i].store(true, Ordering::Relaxed),
            Err(e) => warn!("amp {addr:#04x} not answering ({e}), running without it"),
        }
    }
    thread::Builder::new()
        .name("controls".into())
        .stack_size(4096)
        .spawn(controls_loop)?;

    // Audio path benchmark on the writer's core and priority, in its own
    // thread: it needs more stack than the writer has, and only once.
    let heap_before = unsafe { esp_get_free_heap_size() };
    ThreadSpawnConfiguration { name: Some(b"bench\0"), pin_to_core: Some(Core::Core1), priority: 15, ..Default::default() }
        .set()?;
    let bench = thread::Builder::new().stack_size(16 * 1024).spawn(render_bench);
    ThreadSpawnConfiguration::default().set()?;
    if bench?.join().is_err() {
        warn!("bench: panicked");
    }
    // The idle task frees the finished thread's stack.
    thread::sleep(Duration::from_millis(50));
    crash::remember(&format!(
        "bench: free heap {heap_before} bytes before, {} after",
        unsafe { esp_get_free_heap_size() }
    ));

    let (tx, rx) = sync_channel::<Msg>(QUEUE_SLOTS);
    AUDIO_TX.set(tx).ok();
    // Bluetooth and WiFi run on CPU0 at high priority; a burst of packets kept
    // an unpinned writer from running and the DMA ran dry with audio still
    // buffered. Give it CPU1 and a priority above the other app threads.
    ThreadSpawnConfiguration { name: Some(b"i2s-writer\0"), pin_to_core: Some(Core::Core1), priority: 15, ..Default::default() }
        .set()?;
    let writer = thread::Builder::new().stack_size(4096).spawn(move || i2s_writer(rx));
    ThreadSpawnConfiguration::default().set()?;
    writer?;
    thread::sleep(Duration::from_millis(50));
    crash::remember(&format!("heap: {} bytes free after the audio writer started", unsafe { esp_get_free_heap_size() }));

    esp!(unsafe { bt_shim_controller_start() })?;
    esp!(unsafe { esp_bluedroid_init() })?;
    esp!(unsafe { esp_bluedroid_enable() })?;

    let name = CString::new(device_name.as_str())?;
    esp!(unsafe { esp_bt_dev_set_device_name(name.as_ptr()) })?;
    esp!(unsafe { esp_bt_gap_register_callback(Some(gap_cb)) })?;

    esp!(unsafe { esp_a2d_register_callback(Some(a2d_cb)) })?;
    esp!(unsafe { esp_a2d_sink_register_data_callback(Some(a2d_data_cb)) })?;
    // Completion is reported via ESP_A2D_PROF_STATE_EVT in a2d_cb.
    esp!(unsafe { esp_a2d_sink_init() })?;

    info!("A2DP sink started as \"{device_name}\"");

    // Last: WiFi and the web UI take their memory after Bluetooth and I2S.
    net::start(cfg, Peripherals::take()?.modem)?;
    Ok(())
}

pub static PLAYING: AtomicBool = AtomicBool::new(false);
// Status for the web UI.
pub static BT_CONNECTED: AtomicBool = AtomicBool::new(false);
pub static SAMPLE_RATE: AtomicU32 = AtomicU32::new(0);
/// A2DP packets dropped: [buffer full, heap short].
static DROPPED_PACKETS: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];
const DROP_FULL: usize = 0;
const DROP_HEAP: usize = 1;
/// Lowest free heap seen at a heap-short drop since the last log.
static DROP_HEAP_FREE: AtomicU32 = AtomicU32::new(u32::MAX);

fn drop_packet(reason: usize) {
    DROPPED_PACKETS[reason].fetch_add(1, Ordering::Relaxed);
    if reason == DROP_HEAP {
        DROP_HEAP_FREE.fetch_min(unsafe { esp_get_free_heap_size() }, Ordering::Relaxed);
    }
}
/// Time spent in `render` since the last log: total µs, frames rendered, and
/// the slowest packet (µs and its frames). Logged every minute while playing,
/// as the share of real time on CPU1 and cycles per stereo frame.
static RENDER_US: AtomicU32 = AtomicU32::new(0);
static RENDER_FRAMES: AtomicU32 = AtomicU32::new(0);
static RENDER_MAX: AtomicU32 = AtomicU32::new(0);
static RENDER_MAX_FRAMES: AtomicU32 = AtomicU32::new(0);

/// Samples at which the main / woofer limiter turned the level down.
static LIMITED: [AtomicU32; 2] = [AtomicU32::new(0), AtomicU32::new(0)];

/// Volume register of the main and woofer amplifier; VOLUME_MUTED at the
/// knob's minimum, VOLUME_UNKNOWN until written.
pub static VOLUME: [AtomicI32; 2] = [AtomicI32::new(VOLUME_UNKNOWN), AtomicI32::new(VOLUME_UNKNOWN)];
pub const VOLUME_MUTED: i32 = -1;
/// Main and woofer amplifier answered at boot.
pub static AMP_PRESENT: [AtomicBool; 2] = [AtomicBool::new(false), AtomicBool::new(false)];
pub const VOLUME_UNKNOWN: i32 = -2;

/// Volume in dB for a register value, None while muted or unknown.
pub fn volume_db(reg: i32) -> Option<f32> {
    (reg >= 0).then(|| (VOL_0DB - reg) as f32 / 2.0)
}

/// True while an amplifier pulls SPK_FAULT low.
pub fn amp_fault() -> bool {
    unsafe { gpio_get_level(PIN_FAULT) == 0 }
}

/// Sets up SPK_MUTE as an output driven low (muted) and SPK_FAULT as an input,
/// both without internal pulls (the board has its own). `gpio_config` also
/// routes the pads to the GPIO matrix: GPIO13 starts out as the JTAG MTCK
/// pin, where setting the level alone does not reach the pad.
fn init_gpio() -> Result<(), EspError> {
    let pin = |mode, gpio: i32| gpio_config_t {
        pin_bit_mask: 1u64 << gpio,
        mode,
        pull_up_en: gpio_pullup_t_GPIO_PULLUP_DISABLE,
        pull_down_en: gpio_pulldown_t_GPIO_PULLDOWN_DISABLE,
        intr_type: gpio_int_type_t_GPIO_INTR_DISABLE,
    };
    unsafe {
        // Low before the output is enabled, so the amplifiers never see a
        // high pulse.
        esp!(gpio_set_level(PIN_MUTE, 0))?;
        esp!(gpio_config(&pin(gpio_mode_t_GPIO_MODE_OUTPUT, PIN_MUTE)))?;
        esp!(gpio_config(&pin(gpio_mode_t_GPIO_MODE_INPUT, PIN_FAULT)))
    }
}

/// Drives SPK_MUTE of both amplifiers: low soft-mutes them, high plays.
fn set_amp_mute(mute: bool) -> Result<(), EspError> {
    esp!(unsafe { gpio_set_level(PIN_MUTE, if mute { 0 } else { 1 }) })
}

fn amp_write(addr: u8, reg: u8, val: u8) -> Result<(), EspError> {
    esp!(unsafe { bt_shim_i2c_write_reg(addr, reg, val) })
}

fn amp_read(addr: u8, reg: u8) -> Result<u8, EspError> {
    let mut val = 0u8;
    esp!(unsafe { bt_shim_i2c_read_reg(addr, reg, &mut val) })?;
    Ok(val)
}

/// Sets I2S 16-bit input and links both channels to one volume register. The
/// volume starts at -60 dB until the knob has been read.
fn amp_init(addr: u8) -> Result<(), EspError> {
    amp_write(addr, REG_PAGE, 0x00)?;
    amp_write(addr, REG_BOOK, 0x00)?;
    amp_write(addr, REG_FORMAT, 0x00)?; // I2S, 16-bit words (in 32-bit slots)
    amp_write(addr, REG_I2S_SHIFT, if SPLIT_WOOFER && addr == AMP_WOOFER { WOOFER_SHIFT } else { 0 })?;
    amp_write(addr, REG_VOL_LINK, 0x01)?; // channel A follows channel B
    amp_write(addr, REG_VOL_B, (VOL_0DB + VOL_RANGE_STEPS.load(Ordering::Relaxed)) as u8)?;
    let status = amp_read(addr, REG_CLOCK_STATUS)?;
    info!("amp {addr:#04x} ready, clock status {status:#04x}");
    Ok(())
}

/// Knob rotation (0..1) from a pot reading. For a B-taper (linear) pot it is
/// the reading itself. For an A-taper (audio, log) pot the
/// wiper voltage follows v = (A^x - 1) / (A - 1), where A is chosen so the
/// voltage is POT_TAPER_MID at half rotation; this inverts it. The volume in
/// dB is then linear in rotation, instead of crowding into the last half.
fn knob_rotation(raw: i32) -> f32 {
    let v = (raw as f32 / ADC_MAX as f32).clamp(0.0, 1.0);
    let m = POT_TAPER_MID;
    if (m - 0.5).abs() < 0.01 {
        return v; // linear (B) taper
    }
    // v(0.5) = 1 / (sqrt(A) + 1) = m  =>  A = ((1 - m) / m)^2
    let a = ((1.0 - m) / m).powi(2);
    (1.0 + v * (a - 1.0)).ln() / a.ln()
}

/// Knob position 0..1, counted from the unmute point `unmute` (between the
/// mute and unmute points it stays 0).
fn knob_position(raw: i32, unmute: i32) -> f32 {
    let low = knob_rotation(unmute);
    ((knob_rotation(raw) - low) / (1.0 - low)).clamp(0.0, 1.0)
}

/// Sets the volume ceiling for a measured PVDD so the amplifier output
/// cannot clip. A one-step change upward is ignored so measurement noise does
/// not keep moving it.
fn update_volume_ceiling(pvdd_mv: u16) {
    if pvdd_mv < 1000 {
        return;
    }
    let full_scale_peak = 10f32.powf(AMP_GAIN_DBV / 20.0) * std::f32::consts::SQRT_2;
    let db = 20.0 * (PVDD_SWING * pvdd_mv as f32 / 1000.0 / full_scale_peak).log10();
    let steps = ((-db * 2.0).ceil() as i32).max(0);
    let old = VOL_CEIL_STEPS.load(Ordering::Relaxed);
    if steps > old || steps < old - 1 {
        VOL_CEIL_STEPS.store(steps, Ordering::Relaxed);
        info!("PVDD {pvdd_mv} mV: maximum volume {:.1} dB", -steps as f32 / 2.0);
    }
}

/// A volume knob, read with hysteresis so ADC noise does not move it.
struct Knob {
    pin: i32,
    // Position 0..1, None in the mute zone; None until first read.
    pos: Option<f32>,
    read: bool,
    // Smoothed ADC reading.
    filtered: Option<f32>,
    // Reading in use, changed only past KNOB_RAW_HYSTERESIS.
    held: Option<i32>,
    // Consecutive polls the smoothed reading has been past the hysteresis.
    away: u32,
    // Last ADC reading (trimmed mean), for the knob log.
    last_raw: i32,
    // Reading at the counter-clockwise stop (learned), and the value in NVS.
    floor: i32,
    saved_floor: i32,
}

impl Knob {
    fn new(pin: i32) -> Self {
        let floor = config::load_value(&Self::floor_key(pin))
            .and_then(|v| v.parse::<i32>().ok())
            .map_or(KNOB_FLOOR_DEFAULT, |f| f.clamp(KNOB_FLOOR_MIN, KNOB_FLOOR_DEFAULT));
        info!("knob GPIO{pin}: floor {floor}");
        Self { pin, pos: None, read: false, filtered: None, held: None, away: 0, last_raw: -1, floor, saved_floor: floor }
    }

    fn floor_key(pin: i32) -> String {
        format!("knob_floor{pin}")
    }

    /// Lowers the floor to a reading below it; stores it when it moved enough.
    fn learn_floor(&mut self, held: i32) {
        if held < self.floor {
            self.floor = held.max(KNOB_FLOOR_MIN);
        }
        if self.floor <= self.saved_floor - KNOB_FLOOR_SAVE_STEP {
            if config::save_value(&Self::floor_key(self.pin), &self.floor.to_string()) {
                info!("knob GPIO{}: floor {} stored", self.pin, self.floor);
            }
            self.saved_floor = self.floor;
        }
    }

    /// Reads the ADC; returns the (filtered) position, or None when muted.
    fn update(&mut self) -> Option<f32> {
        let raw = unsafe { bt_shim_adc_read_avg(self.pin, ADC_SAMPLES) };
        self.last_raw = raw;
        if raw >= 0 {
            let raw = match self.filtered {
                Some(f) => f + (raw as f32 - f) * KNOB_SMOOTHING,
                None => raw as f32,
            };
            self.filtered = Some(raw);
            // Hold the reading until it moves KNOB_RAW_HYSTERESIS away, so ADC
            // noise never reaches the volume (with an A-taper pot the inversion
            // multiplies it near the bottom of the knob).
            // A move must also last KNOB_SETTLE polls in a row, so a single
            // noise burst is ignored.
            // A move across the mute or unmute point always counts, however
            // small: the hysteresis is close to the gap between them, so a
            // held value just above the unmute point could otherwise keep the
            // knob from muting at its stop.
            let (mute_at, unmute_at) = (self.floor + KNOB_MUTE_MARGIN, self.floor + KNOB_UNMUTE_MARGIN);
            let crosses = |h: i32| {
                [mute_at, unmute_at].iter().any(|&t| (raw < t as f32) != (h < t))
            };
            let raw = match self.held {
                Some(h) if (raw - h as f32).abs() < KNOB_RAW_HYSTERESIS && !crosses(h) => {
                    self.away = 0;
                    h
                }
                Some(h) if self.away + 1 < KNOB_SETTLE => {
                    self.away += 1;
                    h
                }
                _ => {
                    self.away = 0;
                    raw.round() as i32
                }
            };
            self.held = Some(raw);
            self.learn_floor(raw);
            let (mute_at, unmute_at) = (self.floor + KNOB_MUTE_MARGIN, self.floor + KNOB_UNMUTE_MARGIN);
            // Mute near the stop; once muted, stay muted up to the unmute point.
            let muted = raw < mute_at || (self.read && self.pos.is_none() && raw < unmute_at);
            let pos = (!muted).then(|| knob_position(raw, unmute_at));
            let moved = match (pos, self.pos) {
                (Some(p), Some(l)) => (p - l).abs() >= KNOB_HYSTERESIS || (p == 0.0 || p == 1.0) && p != l,
                (None, None) => false,
                _ => true,
            };
            if moved || !self.read {
                self.pos = pos;
                self.read = true;
            }
        }
        self.pos
    }

    /// Current readings for the knob log: raw ADC, smoothed, held, position.
    fn describe(&self) -> String {
        let pos = self.pos.map_or("mute".to_string(), |p| format!("{:.3}", p));
        format!(
            "raw {} filt {:.0} held {} floor {} pos {pos}",
            self.last_raw,
            self.filtered.unwrap_or(-1.0),
            self.held.unwrap_or(-1),
            self.floor
        )
    }
}

/// Writes one amplifier's volume register when its target changes.
struct AmpOut {
    amp: u8,
    // Last volume register written, None while muted.
    last: Option<u8>,
    known: bool,
    // No I2C access before this instant, after a failure.
    retry_at: Option<Instant>,
    error_logged: bool,
}

impl AmpOut {
    fn new(amp: u8) -> Self {
        Self { amp, last: None, known: false, retry_at: None, error_logged: false }
    }

    /// `target` is the volume register as a fraction; it is rounded and written
    /// only once it is VOL_HYSTERESIS away from the register, so knob noise
    /// around a step boundary does not rewrite the register every cycle.
    fn apply(&mut self, target: Option<f32>) {
        if self.retry_at.is_some_and(|t| Instant::now() < t) {
            return;
        }
        let vol = match (target, self.last) {
            (Some(t), Some(l)) if self.known && (t - l as f32).abs() < VOL_HYSTERESIS => return,
            // Move one 0.5 dB step per poll (25 dB/s): a jump of several dB
            // at once clicks audibly while the knob turns.
            (Some(t), Some(l)) if self.known => Some(if t > l as f32 { l + 1 } else { l - 1 }),
            (None, None) if self.known => return,
            (t, _) => t.map(|t| t.round() as u8),
        };
        let result = match vol {
            Some(v) if self.known && self.last.is_some() => amp_write(self.amp, REG_VOL_B, v),
            Some(v) => amp_write(self.amp, REG_VOL_B, v).and_then(|_| amp_write(self.amp, REG_MUTE, 0x00)),
            None => amp_write(self.amp, REG_MUTE, 0x11),
        };
        match result {
            Ok(()) => {
                self.retry_at = None;
                self.known = true;
                self.last = vol;
                if self.error_logged {
                    info!("amp {:#04x} answering again", self.amp);
                    self.error_logged = false;
                }
            }
            Err(e) => {
                self.retry_at = Some(Instant::now() + AMP_RETRY);
                if !self.error_logged {
                    warn!("amp {:#04x} not answering ({e}), retrying every {} s", self.amp, AMP_RETRY.as_secs());
                    self.error_logged = true;
                }
            }
        }
    }
}

/// Volume for both amplifiers. The main knob is the master volume for both.
/// The bass knob sets the woofer level against it:
/// - lower half: from -12 dB (BASS_RANGE_STEPS) below the master up to the
///   master level at mid rotation (fully down mutes the woofer);
/// - upper half: from the master level up to the woofer's full output at the
///   top, whatever the master is, so the woofer can play at full even with the
///   main speakers quiet. Full output is the PVDD ceiling plus up to
///   WOOFER_BOOST_MAX_STEPS of digital boost (the woofer limiter holds peaks).
///
/// The volume itself is digital (MAIN_VOL_GAIN / WOOFER_VOL_GAIN, ramped per
/// sample by the audio path) so turning a knob never clicks; the amplifier
/// registers stay at the PVDD ceiling and only mute. Returns the register
/// targets for (main, woofer), None = mute.
fn volume_targets(master: Option<f32>, bass: Option<f32>) -> (Option<f32>, Option<f32>) {
    let top = (VOL_0DB + VOL_CEIL_STEPS.load(Ordering::Relaxed)) as f32;
    let range = VOL_RANGE_STEPS.load(Ordering::Relaxed) as f32;
    let set = |gain: &AtomicU32, vol: &AtomicI32, steps: Option<f32>| {
        // 0.5 dB per step below the ceiling register.
        let g = steps.map_or(0.0, |s| 10f32.powf(-(s - top) / 40.0));
        gain.store(g.to_bits(), Ordering::Relaxed);
        vol.store(steps.map_or(VOLUME_MUTED, |s| s.round() as i32), Ordering::Relaxed);
    };
    let main = master.map(|m| top + (1.0 - m) * range);
    let full = top - WOOFER_BOOST_MAX_STEPS as f32;
    let woofer = main.zip(bass).map(|(main, b)| {
        let w = if b < 0.5 {
            main + (0.5 - b) * 2.0 * BASS_RANGE_STEPS as f32
        } else {
            main + (full - main) * (b - 0.5) * 2.0
        };
        w.clamp(full, 254.0)
    });
    if !woofer_on() {
        // L/R only: the woofer gets digital silence. With split slots its
        // register stays as for the main amplifier, so switching back does not
        // click; with shared 16-bit data it plays the same signal and is muted.
        set(&MAIN_VOL_GAIN, &VOLUME[0], main);
        set(&WOOFER_VOL_GAIN, &VOLUME[1], None);
        let woofer_reg = if SPLIT_WOOFER { main.map(|_| top) } else { None };
        (main.map(|_| top), woofer_reg)
    } else if SPLIT_WOOFER {
        set(&MAIN_VOL_GAIN, &VOLUME[0], main);
        set(&WOOFER_VOL_GAIN, &VOLUME[1], woofer);
        (main.map(|_| top), woofer.map(|_| top))
    } else {
        // Both amplifiers get the same data: the main volume is digital, the
        // woofer register sets the woofer's level relative to it.
        set(&MAIN_VOL_GAIN, &VOLUME[0], main);
        set(&WOOFER_VOL_GAIN, &VOLUME[1], woofer);
        let rel = main.zip(woofer).map(|(m, w)| (top + w - m).clamp(top, 254.0));
        (main.map(|_| top), rel)
    }
}

/// Polls the volume knobs and SPK_FAULT, and logs the USB PD output every
/// PD_LOG_INTERVAL. A latched fault is cleared by toggling SPK_MUTE.
fn controls_loop() {
    let mut master = Knob::new(PIN_VOL_MAIN);
    let mut bass = Knob::new(PIN_VOL_WOOFER);
    // Only the amplifiers that answered at boot are written.
    let mut outs = [(AMP_MAIN, 0), (AMP_WOOFER, 1)]
        .map(|(amp, i)| AMP_PRESENT[i].load(Ordering::Relaxed).then(|| AmpOut::new(amp)));
    let mut last_clear: Option<Instant> = None;
    let mut next_pd_log = Instant::now() + PD_LOG_INTERVAL;
    // Measure PVDD right away so the volume ceiling is set before playback.
    let mut next_pd_poll = Instant::now();
    let mut next_current = Instant::now();
    let mut next_knob_log = Instant::now();
    loop {
        bt::tick();
        if Instant::now() >= next_pd_poll {
            usbpd::poll();
            if let Some(r) = usbpd::measure() {
                update_volume_ceiling(r.voltage_mv);
            }
            // A retried negotiation can take seconds; do not catch up after it.
            next_pd_poll = Instant::now() + PD_POLL_INTERVAL;
        }
        if Instant::now() >= next_current {
            usbpd::sample_current();
            next_current = Instant::now() + CURRENT_SAMPLE_INTERVAL;
        }
        if Instant::now() >= next_pd_log {
            usbpd::log_output();
            let full = DROPPED_PACKETS[DROP_FULL].swap(0, Ordering::Relaxed);
            let heap = DROPPED_PACKETS[DROP_HEAP].swap(0, Ordering::Relaxed);
            let heap_free = DROP_HEAP_FREE.swap(u32::MAX, Ordering::Relaxed);
            if full > 0 || heap > 0 {
                let at = if heap > 0 { format!(" (free heap down to {heap_free} bytes)") } else { String::new() };
                warn!(
                    "audio: packets dropped in the last {} s: {full} buffer full, {heap} heap short{at}",
                    PD_LOG_INTERVAL.as_secs()
                );
            }
            let main = LIMITED[0].swap(0, Ordering::Relaxed);
            let woofer = LIMITED[1].swap(0, Ordering::Relaxed);
            if main > 0 || woofer > 0 {
                info!(
                    "audio: limiter engaged on {main} main / {woofer} woofer samples in the last {} s",
                    PD_LOG_INTERVAL.as_secs()
                );
            }
            let (us, frames) = (RENDER_US.swap(0, Ordering::Relaxed), RENDER_FRAMES.swap(0, Ordering::Relaxed));
            let (max_us, max_frames) = (RENDER_MAX.swap(0, Ordering::Relaxed), RENDER_MAX_FRAMES.swap(0, Ordering::Relaxed));
            let rate = SAMPLE_RATE.load(Ordering::Relaxed);
            if frames > 0 && rate > 0 {
                let audio_us = frames as f64 * 1e6 / rate as f64;
                let mhz = esp_idf_svc::sys::CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ as f64;
                info!(
                    "audio: render {:.1}% of CPU1 ({:.0} cycles/frame at {} MHz, {} Hz, {}); slowest packet {max_us} us for {max_frames} frames",
                    us as f64 * 100.0 / audio_us,
                    us as f64 * mhz / frames as f64,
                    mhz,
                    rate,
                    match MODE.load(Ordering::Relaxed) {
                        MODE_DIRECT => "direct",
                        MODE_DIRECT_WOOFER => "direct + woofer",
                        _ => "2.1",
                    }
                );
            }
            // The DMA also underruns while idle or filling the buffer; count
            // only the ones during playback.
            let mut underruns = PLAY_UNDERRUNS.swap(0, Ordering::Relaxed);
            if !PREFILLING.load(Ordering::Relaxed) {
                underruns += unsafe { bt_shim_i2s_underruns() };
            }
            let rebuffers = REBUFFERS.swap(0, Ordering::Relaxed);
            let peak = QUEUE_PEAK.swap(0, Ordering::Relaxed);
            // Buffer level only when something went wrong in this interval.
            let trouble = full > 0 || heap > 0 || underruns > 0 || rebuffers > 0;
            if trouble && PLAYING.load(Ordering::Relaxed) {
                info!(
                    "audio: buffer {} bytes now, peak {peak}; free heap {} bytes",
                    QUEUED_BYTES.load(Ordering::Relaxed),
                    unsafe { esp_get_free_heap_size() }
                );
            }
            if (underruns > 0 || rebuffers > 0) && PLAYING.load(Ordering::Relaxed) {
                warn!(
                    "audio: {underruns} I2S underruns, {rebuffers} rebuffers in the last {} s (heap min {} bytes)",
                    PD_LOG_INTERVAL.as_secs(),
                    unsafe { esp_get_minimum_free_heap_size() }
                );
            }
            next_pd_log += PD_LOG_INTERVAL;
        }
        let (main_vol, woofer_vol) = volume_targets(master.update(), bass.update());
        if let Some(interval) = KNOB_LOG_INTERVAL {
            if Instant::now() >= next_knob_log {
                info!("knobs: main {}, woofer {}", master.describe(), bass.describe());
                next_knob_log = Instant::now() + interval;
            }
        }
        for (out, vol) in outs.iter_mut().zip([main_vol, woofer_vol]) {
            if let Some(out) = out {
                out.apply(vol);
            }
        }
        if amp_fault() {
            let due = last_clear.map_or(true, |t| t.elapsed() >= Duration::from_secs(1));
            if due {
                warn!("amplifier fault (SPK_FAULT low), toggling SPK_MUTE");
                let _ = set_amp_mute(true);
                thread::sleep(Duration::from_millis(20));
                let _ = set_amp_mute(!PLAYING.load(Ordering::Relaxed));
                last_clear = Some(Instant::now());
            }
        } else {
            last_clear = None;
        }
        thread::sleep(Duration::from_millis(20));
    }
}

/// PCM bytes queued for the I2S writer (in the channel or its prefill buffer).
static QUEUED_BYTES: AtomicUsize = AtomicUsize::new(0);
/// Most PCM bytes queued since the last log.
static QUEUE_PEAK: AtomicUsize = AtomicUsize::new(0);
/// Times the buffer ran dry during playback and was filled again.
static REBUFFERS: AtomicU32 = AtomicU32::new(0);
/// The writer is filling its buffer; the DMA underruns meanwhile.
static PREFILLING: AtomicBool = AtomicBool::new(true);
/// DMA underruns counted while playing, collected when prefilling starts.
static PLAY_UNDERRUNS: AtomicU32 = AtomicU32::new(0);

/// Takes packets from the BT task, holds PREFILL_MS of them before playing,
/// and renders them to the I2S DMA.
/// Boot benchmark of the audio path, run once on the writer's core (CPU1) and
/// priority before playback: `render` in each mode and a 30-band graphic EQ on a fixed
/// noise signal. The minimum of several runs is the cost without interrupts.
/// Results go to the log and again to syslog once it starts.
fn render_bench() {
    const FRAMES: usize = 1024;
    const RUNS: usize = 12;
    let rate = DEFAULT_SAMPLE_RATE;
    let mhz = esp_idf_svc::sys::CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ as f64;
    // Pseudo-random stereo noise at about -12 dBFS.
    let mut seed = 0x2468_ace1u32;
    let mut pcm = Vec::with_capacity(FRAMES * 4);
    for _ in 0..FRAMES * 2 {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        pcm.extend_from_slice(&((seed >> 16) as i16 / 4).to_le_bytes());
    }
    let now = || unsafe { esp_timer_get_time() };
    let report = |name: &str, best: i64, avg: i64| {
        let cycles = best as f64 * mhz / FRAMES as f64;
        let line = format!(
            "bench: {name}: {cycles:.0} cycles/frame, {:.1}% of CPU1 at 44.1 kHz ({:.1}% at 48 kHz); {best} us best, {avg} us avg per {FRAMES} frames at {mhz} MHz",
            best as f64 * 100.0 / (FRAMES as f64 * 1e6 / 44_100.0),
            best as f64 * 100.0 / (FRAMES as f64 * 1e6 / 48_000.0),
        );
        crash::remember(&line);
    };
    let time = |f: &mut dyn FnMut()| {
        let (mut best, mut total) = (i64::MAX, 0);
        for _ in 0..RUNS {
            let t0 = now();
            f();
            let dt = now() - t0;
            best = best.min(dt);
            total += dt;
        }
        (best, total / RUNS as i64)
    };

    let saved_mode = MODE.load(Ordering::Relaxed);
    let mut out = Vec::with_capacity(FRAMES * 8);
    let mut buf = crossover::Buffers::new();
    for (name, mode, with_eq) in [
        ("render direct", MODE_DIRECT, true),
        ("render 2.1 + graphic EQ (30 bands)", MODE_21, true),
        ("render 2.1 without graphic EQ", MODE_21, false),
        ("render direct + woofer", MODE_DIRECT_WOOFER, true),
    ] {
        // Set without the mode log; restored below, before playback starts.
        MODE.store(mode, Ordering::Relaxed);
        let mut xover = crossover::Crossover::new(150, 150, 30, rate);
        let mut geq = crossover::GraphicEq::new(rate);
        // Some bands moved, as in use (the cost does not depend on it).
        let mut gains = [0.0; 30];
        (gains[3], gains[12], gains[25]) = (4.0, -3.0, 2.5);
        geq.set_gains(&gains);
        let mut lm = crossover::Limiter::new(rate, crossover::CEILING);
        let mut lw = crossover::Limiter::new(rate, crossover::CEILING);
        let mut st = RenderState::new();
        let mut run = |out: &mut Vec<u8>| {
            out.clear();
            render(&pcm, out, Some(&mut xover), with_eq.then_some(&mut *geq), &mut buf, &mut st, &mut lm, &mut lw);
        };
        // The first run settles the mode crossfade.
        run(&mut out);
        let (best, avg) = time(&mut || run(&mut out));
        report(name, best, avg);
    }
    MODE.store(saved_mode, Ordering::Relaxed);
}

fn i2s_writer(rx: std::sync::mpsc::Receiver<Msg>) {
    // Without the woofer amplifier the main one plays the full range.
    let woofer = SPLIT_WOOFER && AMP_PRESENT[1].load(Ordering::Relaxed);
    if !SPLIT_WOOFER {
        info!("16-bit I2S: crossover off, both amplifiers play full range");
    } else if !woofer {
        warn!("woofer amplifier missing: crossover off, main amplifier plays full range");
    }
    let mut w = Writer {
        woofer,
        xover: crossover::Crossover::new(
            CROSSOVER_HZ.load(Ordering::Relaxed),
            CROSSOVER_LP_HZ.load(Ordering::Relaxed),
            SUBSONIC_HZ.load(Ordering::Relaxed),
            DEFAULT_SAMPLE_RATE,
        ),
        geq: crossover::GraphicEq::new(DEFAULT_SAMPLE_RATE),
        buf: crossover::Buffers::new(),
        limit_main: crossover::Limiter::new(DEFAULT_SAMPLE_RATE, crossover::CEILING),
        limit_woofer: crossover::Limiter::new(DEFAULT_SAMPLE_RATE, crossover::CEILING),
        out: Vec::new(),
        state: RenderState::new(),
    };
    let mut rate = DEFAULT_SAMPLE_RATE as usize;
    let mut pending: std::collections::VecDeque<Vec<u8>> = std::collections::VecDeque::new();
    let mut pending_bytes = 0;
    let mut fill_start = Instant::now();
    let mut prefilling = true;
    loop {
        let timeout = if prefilling { Duration::from_millis(20) } else { GAP };
        match rx.recv_timeout(timeout) {
            Ok(Msg::Pcm(data)) if prefilling => {
                if pending.is_empty() {
                    fill_start = Instant::now();
                }
                pending_bytes += data.len();
                pending.push_back(data);
            }
            Ok(Msg::Pcm(data)) => w.play(data),
            Ok(Msg::Rate(r)) => {
                rate = r as usize;
                w.set_rate(r);
            }
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => {
                if !prefilling {
                    prefilling = true;
                    PREFILLING.store(true, Ordering::Relaxed);
                    // Underruns so far happened while playing; the ones from
                    // now on are the buffer filling.
                    PLAY_UNDERRUNS.fetch_add(unsafe { bt_shim_i2s_underruns() }, Ordering::Relaxed);
                    if PLAYING.load(Ordering::Relaxed) {
                        REBUFFERS.fetch_add(1, Ordering::Relaxed);
                    }
                }
            }
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => return,
        }
        if prefilling
            && !pending.is_empty()
            && (pending_bytes >= rate * 4 * PREFILL_MS / 1000 || fill_start.elapsed() >= PREFILL_MAX)
        {
            prefilling = false;
            unsafe { bt_shim_i2s_underruns() };
            PREFILLING.store(false, Ordering::Relaxed);
            pending_bytes = 0;
            while let Some(data) = pending.pop_front() {
                w.play(data);
            }
        }
    }
}

/// The I2S writer's processing chain.
struct Writer {
    woofer: bool,
    xover: crossover::Crossover,
    geq: Box<crossover::GraphicEq>,
    buf: Box<crossover::Buffers>,
    limit_main: crossover::Limiter,
    limit_woofer: crossover::Limiter,
    out: Vec<u8>,
    state: RenderState,
}

impl Writer {
    /// Renders one packet and writes it to the DMA (blocks while it is full).
    fn play(&mut self, data: Vec<u8>) {
        QUEUED_BYTES.fetch_sub(data.len(), Ordering::Relaxed);
        self.xover.set_freq(CROSSOVER_HZ.load(Ordering::Relaxed), CROSSOVER_LP_HZ.load(Ordering::Relaxed));
        self.xover.set_subsonic(SUBSONIC_HZ.load(Ordering::Relaxed));
        self.xover.set_eq(BASS_EQ_HZ.load(Ordering::Relaxed), BASS_EQ_DB.load(Ordering::Relaxed));
        self.geq.set_gains(&GEQ_HALF_DB.each_ref().map(|g| g.load(Ordering::Relaxed) as f32 * 0.5));
        self.out.clear();
        if self.out.try_reserve(data.len() * 2).is_err() {
            drop_packet(DROP_HEAP);
            return;
        }
        let t0 = unsafe { esp_timer_get_time() };
        render(
            &data,
            &mut self.out,
            self.woofer.then_some(&mut self.xover),
            Some(&mut self.geq),
            &mut self.buf,
            &mut self.state,
            &mut self.limit_main,
            &mut self.limit_woofer,
        );
        let us = (unsafe { esp_timer_get_time() } - t0) as u32;
        let frames = (data.len() / 4) as u32;
        RENDER_US.fetch_add(us, Ordering::Relaxed);
        RENDER_FRAMES.fetch_add(frames, Ordering::Relaxed);
        if us > RENDER_MAX.load(Ordering::Relaxed) {
            RENDER_MAX.store(us, Ordering::Relaxed);
            RENDER_MAX_FRAMES.store(frames, Ordering::Relaxed);
        }
        LIMITED[0].fetch_add(std::mem::take(&mut self.limit_main.engaged), Ordering::Relaxed);
        LIMITED[1].fetch_add(std::mem::take(&mut self.limit_woofer.engaged), Ordering::Relaxed);
        drop(data);
        let mut off = 0;
        while off < self.out.len() {
            let n = unsafe { bt_shim_i2s_write(self.out[off..].as_ptr(), self.out.len() - off) };
            if n == 0 {
                break;
            }
            off += n;
        }
    }

    fn set_rate(&mut self, rate: u32) {
        if let Err(e) = esp!(unsafe { bt_shim_i2s_set_rate(rate) }) {
            warn!("i2s set rate {rate} failed: {e}");
        }
        self.xover.set_rate(rate);
        self.geq.set_rate(rate);
        self.limit_main.set_rate(rate);
        self.limit_woofer.set_rate(rate);
    }
}

/// State the audio path keeps from one packet to the next.
struct RenderState {
    // Gains reached at the end of the previous packet: input gain, main volume,
    // woofer volume.
    gains: [f32; 3],
    // Dither noise generator (xorshift32).
    rng: u32,
    // Mixes reached at the end of the previous packet: main L/R (0 = 2.1
    // processing, 1 = direct) and woofer (0 = silent, 1 = playing).
    direct: f32,
    woofer: f32,
}

impl RenderState {
    fn new() -> Self {
        Self {
            gains: [GAIN_Q8.load(Ordering::Relaxed) as f32 / 256.0, 0.0, 0.0],
            rng: 0x1234_5678,
            direct: if main_direct() { 1.0 } else { 0.0 },
            woofer: if woofer_on() { 1.0 } else { 0.0 },
        }
    }

    /// TPDF dither, -1..+1 LSB.
    #[inline]
    fn dither(&mut self) -> f32 {
        let mut next = || {
            self.rng ^= self.rng << 13;
            self.rng ^= self.rng >> 17;
            self.rng ^= self.rng << 5;
            (self.rng >> 8) as f32 * (1.0 / 16_777_216.0)
        };
        next() - next()
    }
}

/// Converts interleaved little-endian 16-bit stereo PCM into I2S slots:
/// graphic EQ, crossover, input gain, digital volume (main / woofer),
/// limiters, then dithered rounding to 16 bits. With SPLIT_WOOFER each 32-bit
/// slot carries the main sample in the upper and the woofer sample in the
/// lower half; otherwise plain 16-bit stereo.
///
/// The filters run per block of up to crossover::BLOCK frames (esp-dsp, see
/// crossover.rs); gains, volumes and the mode crossfade ramp per sample over
/// the whole packet.
#[allow(clippy::too_many_arguments)]
fn render(
    pcm: &[u8],
    out: &mut Vec<u8>,
    mut xover: Option<&mut crossover::Crossover>,
    mut geq: Option<&mut crossover::GraphicEq>,
    buf: &mut crossover::Buffers,
    st: &mut RenderState,
    limit_main: &mut crossover::Limiter,
    limit_woofer: &mut crossover::Limiter,
) {
    // Gain and volume changes ramp linearly across the packet instead of
    // stepping at its start, which would put a step into the waveform.
    let target = [
        GAIN_Q8.load(Ordering::Relaxed) as f32 / 256.0,
        f32::from_bits(MAIN_VOL_GAIN.load(Ordering::Relaxed)),
        f32::from_bits(WOOFER_VOL_GAIN.load(Ordering::Relaxed)),
    ];
    let start = std::mem::replace(&mut st.gains, target);
    let frames = (pcm.len() / 4).max(1) as f32;
    let step = [0, 1, 2].map(|k| (target[k] - start[k]) / frames);
    // Mode switch: crossfade the main L/R between the 2.1 processing and the
    // plain L/R, and fade the woofer in or out, over the packet.
    let d_target = if main_direct() { 1.0 } else { 0.0 };
    let d_start = std::mem::replace(&mut st.direct, d_target);
    let d_step = (d_target - d_start) / frames;
    let w_target = if woofer_on() { 1.0 } else { 0.0 };
    let w_start = std::mem::replace(&mut st.woofer, w_target);
    let w_step = (w_target - w_start) / frames;
    // The 2.1 main path is used somewhere in this packet (graphic EQ and
    // high-pass), and the crossover is needed (main or woofer); plain direct
    // runs no filter at all.
    let main_21 = d_start < 1.0 || d_target < 1.0;
    let filters = main_21 || w_start > 0.0 || w_target > 0.0;
    // Direct at full volume: the main samples pass unchanged (no dither).
    let bit_perfect = d_start == 1.0 && d_target == 1.0 && start[1] == 1.0 && target[1] == 1.0;
    // Round to the nearest 16-bit value (floor of x + 0.5, kept positive).
    let q = |v: f32| ((v.clamp(-32768.0, 32767.0) + 32768.5) as i32 - 32768).min(32767);
    let word = |v: i32| v as i16 as u16 as u32;
    let sample = |f: &[u8], c: usize| i16::from_le_bytes([f[2 * c], f[2 * c + 1]]) as i32;

    for (block, chunk) in pcm.chunks(4 * crossover::BLOCK).enumerate() {
        let n = chunk.len() / 4;
        let first = block * crossover::BLOCK;
        if filters {
            for (i, f) in chunk.chunks_exact(4).enumerate() {
                (buf.l[i], buf.r[i]) = (sample(f, 0) as f32, sample(f, 1) as f32);
            }
            // The graphic EQ belongs to the 2.1 path; with direct + woofer the
            // woofer takes the unequalised signal.
            if main_21 {
                if let Some(eq) = geq.as_deref_mut() {
                    eq.run(&mut buf.l[..n], &mut buf.r[..n]);
                }
            }
            match xover.as_deref_mut() {
                Some(x) => x.run(buf, n),
                None => {
                    buf.hl[..n].copy_from_slice(&buf.l[..n]);
                    buf.hr[..n].copy_from_slice(&buf.r[..n]);
                    buf.w[..n].fill(0.0);
                }
            }
        }
        for (i, f) in chunk.chunks_exact(4).enumerate() {
            let k = (first + i + 1) as f32;
            let [gain, vol_main, vol_woofer] = [0, 1, 2].map(|c| start[c] + step[c] * k);
            let (li, ri) = (sample(f, 0), sample(f, 1));
            let d = d_start + d_step * k;
            let wm = w_start + w_step * k;
            let (mli, mri) = if bit_perfect {
                (li, ri)
            } else {
                // 2.1 main processing, skipped once fully direct.
                let (nl, nr) = if d < 1.0 {
                    let (ml, mr) = (buf.hl[i] * gain * vol_main, buf.hr[i] * gain * vol_main);
                    let gm = limit_main.gain(ml.abs().max(mr.abs()));
                    (ml * gm, mr * gm)
                } else {
                    (0.0, 0.0)
                };
                let (dl, dr) = (li as f32 * vol_main, ri as f32 * vol_main);
                let ml = nl + (dl - nl) * d;
                let mr = nr + (dr - nr) * d;
                (q(ml + st.dither()), q(mr + st.dither()))
            };
            let wi = if wm > 0.0 {
                // Software gain in 2.1, none in direct with woofer.
                let w = buf.w[i] * (gain + (1.0 - gain) * d) * vol_woofer;
                let gw = limit_woofer.gain(w.abs());
                q(w * gw * wm + st.dither())
            } else {
                0
            };
            if SPLIT_WOOFER {
                out.extend_from_slice(&((word(mli) << 16) | word(wi)).to_le_bytes());
                out.extend_from_slice(&((word(mri) << 16) | word(wi)).to_le_bytes());
            } else {
                out.extend_from_slice(&(mli as i16).to_le_bytes());
                out.extend_from_slice(&(mri as i16).to_le_bytes());
            }
        }
    }
}

unsafe extern "C" fn gap_cb(event: esp_bt_gap_cb_event_t, param: *mut esp_bt_gap_cb_param_t) {
    let param = &mut *param;
    match event {
        esp_bt_gap_cb_event_t_ESP_BT_GAP_AUTH_CMPL_EVT => {
            let auth = &param.auth_cmpl;
            if auth.stat == esp_bt_status_t_ESP_BT_STATUS_SUCCESS {
                let name = std::ffi::CStr::from_ptr(auth.device_name.as_ptr() as *const _);
                bt::on_authenticated(auth.bda, &name.to_string_lossy());
            } else {
                warn!("authentication failed, status {}", auth.stat);
            }
        }
        esp_bt_gap_cb_event_t_ESP_BT_GAP_READ_REMOTE_NAME_EVT => {
            let r = &param.read_rmt_name;
            if r.stat == esp_bt_status_t_ESP_BT_STATUS_SUCCESS {
                let name = std::ffi::CStr::from_ptr(r.rmt_name.as_ptr() as *const _);
                bt::on_remote_name(r.bda, &name.to_string_lossy());
            }
        }
        // Numeric comparison (SSP): accept automatically since we have no UI.
        esp_bt_gap_cb_event_t_ESP_BT_GAP_CFM_REQ_EVT => {
            info!("pairing request, passkey {}", param.cfm_req.num_val);
            esp_bt_gap_ssp_confirm_reply(param.cfm_req.bda.as_mut_ptr(), true);
        }
        // Legacy pairing fallback.
        esp_bt_gap_cb_event_t_ESP_BT_GAP_PIN_REQ_EVT => {
            let mut pin: esp_bt_pin_code_t = [b'1', b'2', b'3', b'4', 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
            esp_bt_gap_set_pin(esp_bt_pin_type_t_ESP_BT_PIN_TYPE_FIXED, 4, pin.as_mut_ptr());
            esp_bt_gap_pin_reply(param.pin_req.bda.as_mut_ptr(), true, 4, pin.as_mut_ptr());
        }
        _ => {}
    }
}

unsafe extern "C" fn a2d_cb(event: esp_a2d_cb_event_t, param: *mut esp_a2d_cb_param_t) {
    let param = &*param;
    match event {
        esp_a2d_cb_event_t_ESP_A2D_PROF_STATE_EVT => {
            if param.a2d_prof_stat.init_state == esp_a2d_init_state_t_ESP_A2D_INIT_SUCCESS {
                bt::on_ready();
            }
        }
        esp_a2d_cb_event_t_ESP_A2D_CONNECTION_STATE_EVT => {
            let state = param.conn_stat.state;
            let bda = param.conn_stat.remote_bda;
            if state == esp_a2d_connection_state_t_ESP_A2D_CONNECTION_STATE_CONNECTED {
                BT_CONNECTED.store(true, Ordering::Relaxed);
                bt::on_connected(bda);
            } else if state == esp_a2d_connection_state_t_ESP_A2D_CONNECTION_STATE_DISCONNECTED {
                BT_CONNECTED.store(false, Ordering::Relaxed);
                PLAYING.store(false, Ordering::Relaxed);
                let _ = set_amp_mute(true);
                bt::on_disconnected(bda);
            }
        }
        esp_a2d_cb_event_t_ESP_A2D_AUDIO_STATE_EVT => {
            let started = param.audio_stat.state == esp_a2d_audio_state_t_ESP_A2D_AUDIO_STATE_STARTED;
            info!("audio state {}", param.audio_stat.state);
            PLAYING.store(started, Ordering::Relaxed);
            if let Err(e) = set_amp_mute(!started) {
                warn!("amp mute failed: {e}");
            }
        }
        esp_a2d_cb_event_t_ESP_A2D_AUDIO_CFG_EVT => {
            let mcc = &param.audio_cfg.mcc;
            if mcc.type_ == ESP_A2D_MCT_SBC as _ {
                // First SBC codec-info octet: bits 4-7 are the sampling frequency.
                let oct0 = mcc.cie.sbc[0];
                let rate = if oct0 & (1 << 6) != 0 {
                    32_000
                } else if oct0 & (1 << 5) != 0 {
                    44_100
                } else if oct0 & (1 << 4) != 0 {
                    48_000
                } else {
                    16_000
                };
                info!("SBC sample rate {rate} Hz");
                SAMPLE_RATE.store(rate, Ordering::Relaxed);
                if let Some(tx) = AUDIO_TX.get() {
                    let _ = tx.send(Msg::Rate(rate));
                }
            }
        }
        _ => {}
    }
}

/// Called with decoded 16-bit stereo PCM, runs on the Bluetooth task.
unsafe extern "C" fn a2d_data_cb(buf: *const u8, len: u32) {
    let Some(tx) = AUDIO_TX.get() else { return };
    // Drop the packet rather than block the BT stack when the writer can't keep
    // up, and rather than abort when the heap is short.
    let data = slice::from_raw_parts(buf, len as usize);
    let queued = QUEUED_BYTES.load(Ordering::Relaxed);
    if queued + data.len() > QUEUE_MAX_BYTES {
        drop_packet(DROP_FULL);
        return;
    }
    if (esp_get_free_heap_size() as usize) < HEAP_FLOOR + data.len() {
        drop_packet(DROP_HEAP);
        return;
    }
    let mut pcm = Vec::new();
    if pcm.try_reserve_exact(data.len()).is_err() {
        drop_packet(DROP_HEAP);
        return;
    }
    pcm.extend_from_slice(data);
    let level = QUEUED_BYTES.fetch_add(data.len(), Ordering::Relaxed) + data.len();
    QUEUE_PEAK.fetch_max(level, Ordering::Relaxed);
    if tx.try_send(Msg::Pcm(pcm)).is_err() {
        QUEUED_BYTES.fetch_sub(data.len(), Ordering::Relaxed);
        drop_packet(DROP_FULL);
    }
}
