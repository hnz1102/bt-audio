//! Crash report: why the last reset happened, logged at boot and again once
//! syslog forwarding starts (the boot messages never reach the server).
//!
//! - The reset reason (panic, watchdog, brownout, ...) from esp_reset_reason.
//! - A Rust panic's message and location, kept in RTC memory that survives
//!   the software reset (`.rtc_noinit` is not cleared at boot).
//! - For any panic, CPU exception or interrupt watchdog: the summary of the
//!   core dump ESP-IDF writes to the coredump partition (task, PC, backtrace,
//!   panic reason). The image is erased once reported. The backtrace PCs can
//!   be decoded with
//!   `xtensa-esp32-elf-addr2line -pfiaC -e target/xtensa-esp32-espidf/release/bt-audio 0x...`.

use std::fmt::Write as _;
use std::mem::MaybeUninit;
use std::sync::Mutex;

use esp_idf_svc::sys::*;
use log::{info, warn};

const PANIC_MAGIC: u32 = 0x5041_4E43; // "PANC"
const PANIC_MAX: usize = 400;

#[repr(C)]
struct PanicRecord {
    magic: u32,
    len: u32,
    text: [u8; PANIC_MAX],
}

#[link_section = ".rtc_noinit"]
static mut PANIC: MaybeUninit<PanicRecord> = MaybeUninit::uninit();

/// Report lines of the last reset (and other boot results), collected at boot.
static REPORT: Mutex<Vec<(bool, String)>> = Mutex::new(Vec::new());

/// Installs the panic hook that keeps the message for the next boot.
pub fn install() {
    let default = std::panic::take_hook();
    std::panic::set_hook(Box::new(move |info| {
        let mut text = String::new();
        let thread = std::thread::current();
        let _ = write!(text, "thread '{}' {info}", thread.name().unwrap_or("?"));
        let bytes = text.as_bytes();
        let len = bytes.len().min(PANIC_MAX);
        unsafe {
            let rec = &mut *std::ptr::addr_of_mut!(PANIC).cast::<PanicRecord>();
            rec.text[..len].copy_from_slice(&bytes[..len]);
            rec.len = len as u32;
            rec.magic = PANIC_MAGIC;
        }
        default(info);
    }));
}

fn reason_name(r: esp_reset_reason_t) -> (&'static str, bool) {
    #[allow(non_upper_case_globals)]
    match r {
        esp_reset_reason_t_ESP_RST_POWERON => ("power-on", false),
        esp_reset_reason_t_ESP_RST_EXT => ("external pin", false),
        esp_reset_reason_t_ESP_RST_SW => ("software restart", false),
        esp_reset_reason_t_ESP_RST_PANIC => ("panic / exception", true),
        esp_reset_reason_t_ESP_RST_INT_WDT => ("interrupt watchdog", true),
        esp_reset_reason_t_ESP_RST_TASK_WDT => ("task watchdog", true),
        esp_reset_reason_t_ESP_RST_WDT => ("other watchdog", true),
        esp_reset_reason_t_ESP_RST_DEEPSLEEP => ("deep sleep wake", false),
        esp_reset_reason_t_ESP_RST_BROWNOUT => ("brownout (supply dropped)", true),
        esp_reset_reason_t_ESP_RST_SDIO => ("SDIO", true),
        _ => ("unknown", true),
    }
}

/// Collects the report of the last reset and logs it. Call once at boot.
pub fn collect() {
    let mut lines = Vec::new();
    let (reason, abnormal) = reason_name(unsafe { esp_reset_reason() });
    lines.push((abnormal, format!("reset reason: {reason}")));

    unsafe {
        let rec = &mut *std::ptr::addr_of_mut!(PANIC).cast::<PanicRecord>();
        // After a power-on the RTC memory holds garbage; only a software
        // reset keeps a record.
        if rec.magic == PANIC_MAGIC && abnormal {
            let len = (rec.len as usize).min(PANIC_MAX);
            lines.push((true, format!("crash: Rust panic: {}", String::from_utf8_lossy(&rec.text[..len]))));
        }
        rec.magic = 0;
    }

    if unsafe { esp_core_dump_image_check() } == ESP_OK {
        let mut reason = [0u8; 200];
        if unsafe { esp_core_dump_get_panic_reason(reason.as_mut_ptr() as *mut _, reason.len()) } == ESP_OK {
            let end = reason.iter().position(|&b| b == 0).unwrap_or(reason.len());
            lines.push((true, format!("crash: {}", String::from_utf8_lossy(&reason[..end]).trim())));
        }
        let mut s = MaybeUninit::<esp_core_dump_summary_t>::zeroed();
        if unsafe { esp_core_dump_get_summary(s.as_mut_ptr()) } == ESP_OK {
            let s = unsafe { s.assume_init() };
            let end = s.exc_task.iter().position(|&c| c == 0).unwrap_or(s.exc_task.len());
            let task: String = s.exc_task[..end].iter().map(|&c| c as u8 as char).collect();
            lines.push((
                true,
                format!(
                    "crash: task '{task}' PC {:#010x}, EXCCAUSE {}, EXCVADDR {:#010x}",
                    s.exc_pc, s.ex_info.exc_cause, s.ex_info.exc_vaddr
                ),
            ));
            let bt = &s.exc_bt_info;
            let depth = (bt.depth as usize).min(bt.bt.len());
            let pcs: Vec<String> = bt.bt[..depth].iter().map(|pc| format!("{pc:#010x}")).collect();
            lines.push((
                true,
                format!("crash: backtrace {}{}", pcs.join(" "), if bt.corrupted { " (corrupted)" } else { "" }),
            ));
        }
        unsafe { esp_core_dump_image_erase() };
    }

    for (bad, line) in &lines {
        if *bad {
            warn!("{line}");
        } else {
            info!("{line}");
        }
    }
    *REPORT.lock().unwrap() = lines;
}

/// Logs a line now and again with the report (for other boot results, such
/// as the audio benchmark).
pub fn remember(line: &str) {
    info!("{line}");
    REPORT.lock().unwrap().push((false, line.to_string()));
}

/// Logs the report again (for syslog, once forwarding starts).
pub fn log_report() {
    for (bad, line) in REPORT.lock().unwrap().iter() {
        if *bad {
            warn!("{line}");
        } else {
            info!("{line}");
        }
    }
}
