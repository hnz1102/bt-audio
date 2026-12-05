// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Hiroshi Nakajima

//! Settings kept in NVS and edited through the web UI. A missing or empty key
//! falls back to its default, which comes from `cfg.toml` (section `[bt-audio]`)
//! at build time or, for a key not listed there, from the value below.

use std::ffi::CString;

use esp_idf_svc::sys::*;
use log::warn;

const NVS_NS: &str = "btaudio_cfg";

// Declares the settings once: the build-time defaults, the struct and the NVS
// key list. Every key is the field name, cut to the 15 characters NVS allows
// (see nvs_key).
macro_rules! settings {
    ($($name:ident = $default:literal),* $(,)?) => {
        // `toml_config` replaces each default with the value in cfg.toml.
        #[toml_cfg::toml_config]
        pub struct Defaults {
            $(#[default($default)] $name: &'static str,)*
        }

        #[derive(Clone, Debug)]
        pub struct Config {
            $(pub $name: String,)*
        }

        impl Config {
            pub fn defaults() -> Self {
                Self { $($name: DEFAULTS.$name.to_string(),)* }
            }

            /// Reads every setting from NVS, using the default where unset.
            pub fn load() -> Self {
                let d = Self::defaults();
                Self {
                    $($name: match nvs_get(stringify!($name)) {
                        Some(v) if !v.is_empty() => v,
                        _ => d.$name,
                    },)*
                }
            }

            fn pairs(&self) -> Vec<(&'static str, &str)> {
                vec![$((stringify!($name), self.$name.as_str()),)*]
            }

            fn field(&self, name: &str) -> Option<&str> {
                match name {
                    $(stringify!($name) => Some(&self.$name),)*
                    _ => None,
                }
            }

            fn field_mut(&mut self, name: &str) -> Option<&mut String> {
                match name {
                    $(stringify!($name) => Some(&mut self.$name),)*
                    _ => None,
                }
            }
        }
    };
}

settings! {
    wifi_ssid = "",
    wifi_psk = "",
    wps_enable = "true",
    syslog_host_name = "bt-audio",
    syslog_app_name = "bt-audio",
    ip_mode = "dhcp",
    ip_address = "",
    subnet_mask = "255.255.255.0",
    gateway = "",
    dns = "",
    ntp_server1 = "time.aws.com",
    ntp_server2 = "time.google.com",
    ntp_server3 = "time.cloudflare.com",
    ntp_server4 = "ntp.nict.jp",
    timezone = "JST-9",
    syslog_enable = "false",
    syslog_server = "",
    web_user = "admin",
    web_password = "btpass",
    bt_name = "ESP32-Speaker",
    gain_q8 = "256",
    vol_range_db = "60",
    pd_max_mv = "24000",
    subsonic_hz = "30",
    crossover_hz = "150",
    crossover_lp_hz = "150",
    crossover_link = "true",
    bass_eq_hz = "60",
    bass_eq_db = "6",
    direct_mode = "false",
    geq = "",
    profile = "0",
}

impl Config {
    /// Software gain in Q8 fixed point (256 = 1.0x).
    pub fn gain_q8(&self) -> i32 {
        self.gain_q8.trim().parse().unwrap_or(256).clamp(0, 1024)
    }

    /// Span of the volume knob below 0 dB.
    pub fn vol_range_db(&self) -> i32 {
        self.vol_range_db.trim().parse().unwrap_or(60).clamp(6, 100)
    }

    /// Crossover frequency between the main amplifier and the woofer, Hz:
    /// the main (L/R) high-pass, and the woofer low-pass while linked.
    pub fn crossover_hz(&self) -> u32 {
        self.crossover_hz.trim().parse().unwrap_or(150u32).clamp(50, 300)
    }

    /// Woofer low-pass frequency, Hz: crossover_hz while linked.
    pub fn crossover_lp_hz(&self) -> u32 {
        if self.crossover_link == "false" {
            self.crossover_lp_hz.trim().parse().unwrap_or(150u32).clamp(50, 300)
        } else {
            self.crossover_hz()
        }
    }

    /// Woofer bass EQ centre frequency, Hz.
    pub fn bass_eq_hz(&self) -> u32 {
        self.bass_eq_hz.trim().parse().unwrap_or(60u32).clamp(30, 150)
    }

    /// Woofer bass EQ boost, dB (0 = off).
    pub fn bass_eq_db(&self) -> u32 {
        self.bass_eq_db.trim().parse().unwrap_or(6u32).min(12)
    }

    /// Woofer subsonic high-pass frequency in Hz, 0 = off.
    pub fn subsonic_hz(&self) -> u32 {
        let hz = self.subsonic_hz.trim().parse().unwrap_or(30u32).min(100);
        if hz < 10 { 0 } else { hz }
    }

    /// Highest USB PD voltage to request; the TAS5754M allows up to 26.4 V.
    pub fn pd_max_mv(&self) -> u16 {
        self.pd_max_mv.trim().parse().unwrap_or(24_000).clamp(5_000, 24_000)
    }

    /// Graphic EQ band gains in dB (see `parse_geq`).
    pub fn geq(&self) -> [f32; 30] {
        parse_geq(&self.geq)
    }

    /// Processing mode: "false" 2.1, "true" direct (L/R only, volume only),
    /// "woofer" direct L/R plus the woofer low-pass.
    pub fn mode(&self) -> u8 {
        match self.direct_mode.as_str() {
            "true" => crate::MODE_DIRECT,
            "woofer" => crate::MODE_DIRECT_WOOFER,
            _ => crate::MODE_21,
        }
    }

    /// The audio profile in use (index 0..PROFILES).
    pub fn profile(&self) -> usize {
        self.profile.trim().parse().unwrap_or(0).min(PROFILES - 1)
    }

    /// The audio settings as a profile body, one `key=value` per line.
    fn audio_body(&self) -> String {
        AUDIO_KEYS.iter().map(|k| format!("{k}={}", self.field(k).unwrap_or(""))).collect::<Vec<_>>().join("\n")
    }

    /// Takes the audio settings of a profile; a key it lacks keeps its value.
    pub fn set_audio(&mut self, p: &Profile) {
        for (k, v) in p.body.lines().filter_map(|l| l.split_once('=')) {
            if AUDIO_KEYS.contains(&k) {
                if let Some(f) = self.field_mut(k) {
                    *f = v.to_string();
                }
            }
        }
    }

    pub fn static_ip(&self) -> bool {
        self.ip_mode == "static"
    }

    /// Writes every setting to NVS.
    pub fn save(&self) -> bool {
        nvs_set(&self.pairs())
    }

    /// Writes only the WiFi credentials, e.g. after a WPS handshake.
    pub fn save_wifi(&self) -> bool {
        nvs_set(&[("wifi_ssid", &self.wifi_ssid), ("wifi_psk", &self.wifi_psk)])
    }
}

/// Number of audio profiles.
pub const PROFILES: usize = 5;

/// The settings an audio profile holds (the web UI's Audio tab).
const AUDIO_KEYS: [&str; 10] = [
    "direct_mode", "gain_q8", "vol_range_db", "subsonic_hz", "crossover_hz",
    "crossover_lp_hz", "crossover_link", "bass_eq_hz", "bass_eq_db", "geq",
];

/// A stored audio profile: NVS key `prof<N>`, the name on the first line and
/// the audio settings below it. The active profile's settings are also the
/// main settings, so the boot path does not depend on the profiles.
pub struct Profile {
    pub name: String,
    body: String,
}

fn profile_key(i: usize) -> String {
    format!("prof{i}")
}

/// A profile name: one line of at most 24 characters, "Profile N" if empty.
pub fn profile_name(name: &str, i: usize) -> String {
    let n: String = name.chars().filter(|c| !c.is_control()).take(24).collect();
    let n = n.trim();
    if n.is_empty() { format!("Profile {}", i + 1) } else { n.to_string() }
}

pub fn profile_load(i: usize) -> Option<Profile> {
    let text = nvs_get(&profile_key(i)).filter(|t| !t.is_empty())?;
    let (name, body) = text.split_once('\n').unwrap_or((&text, ""));
    Some(Profile { name: name.to_string(), body: body.to_string() })
}

/// Stores the audio settings of `cfg` as profile `i`.
pub fn profile_store(i: usize, name: &str, cfg: &Config) -> bool {
    nvs_set(&[(&profile_key(i), &format!("{}\n{}", profile_name(name, i), cfg.audio_body()))])
}

pub fn profile_rename(i: usize, name: &str) -> bool {
    match profile_load(i) {
        Some(p) => nvs_set(&[(&profile_key(i), &format!("{}\n{}", profile_name(name, i), p.body))]),
        None => false,
    }
}

pub fn profile_delete(i: usize) -> bool {
    nvs_set(&[(&profile_key(i), "")])
}

/// The names of the profiles, None for an empty slot.
pub fn profile_names() -> [Option<String>; PROFILES] {
    std::array::from_fn(|i| profile_load(i).map(|p| p.name))
}

/// Makes sure the active profile is stored: on the first boot with profiles
/// (or after a factory reset) the current settings become "Default".
pub fn init_profiles(cfg: &Config) {
    let i = cfg.profile();
    if profile_load(i).is_none() {
        let name = if profile_names().iter().all(Option::is_none) { "Default" } else { "" };
        profile_store(i, name, cfg);
    }
}

/// Reads a value kept outside the settings (e.g. a learned knob floor).
pub fn load_value(key: &str) -> Option<String> {
    nvs_get(key)
}

/// Stores a value kept outside the settings; erased by a factory reset.
pub fn save_value(key: &str, value: &str) -> bool {
    nvs_set(&[(key, value)])
}

/// Erases every stored setting; the defaults apply from the next boot.
pub fn erase() -> bool {
    let Ok(ns) = CString::new(NVS_NS) else { return false };
    unsafe {
        let mut handle: nvs_handle_t = 0;
        if nvs_open(ns.as_ptr(), nvs_open_mode_t_NVS_READWRITE, &mut handle) != ESP_OK {
            return false;
        }
        let ok = nvs_erase_all(handle) == ESP_OK;
        nvs_commit(handle);
        nvs_close(handle);
        ok
    }
}

fn nvs_get(key: &str) -> Option<String> {
    let ns = CString::new(NVS_NS).ok()?;
    let k = CString::new(nvs_key(key)).ok()?;
    unsafe {
        let mut handle: nvs_handle_t = 0;
        if nvs_open(ns.as_ptr(), nvs_open_mode_t_NVS_READONLY, &mut handle) != ESP_OK {
            return None;
        }
        // The first call returns the length including the terminating NUL.
        let mut len: usize = 0;
        if nvs_get_str(handle, k.as_ptr(), core::ptr::null_mut(), &mut len) != ESP_OK || len == 0 {
            nvs_close(handle);
            return None;
        }
        let mut buf = vec![0u8; len];
        let ret = nvs_get_str(handle, k.as_ptr(), buf.as_mut_ptr() as *mut _, &mut len);
        nvs_close(handle);
        if ret != ESP_OK {
            return None;
        }
        while buf.last() == Some(&0) {
            buf.pop();
        }
        String::from_utf8(buf).ok()
    }
}

/// NVS key for a setting: NVS keys are limited to 15 characters, so a longer
/// field name (`syslog_host_name`) is cut. The cut names are still unique.
fn nvs_key(name: &str) -> &str {
    &name[..name.len().min(15)]
}

fn nvs_set(pairs: &[(&str, &str)]) -> bool {
    let Ok(ns) = CString::new(NVS_NS) else { return false };
    unsafe {
        let mut handle: nvs_handle_t = 0;
        if nvs_open(ns.as_ptr(), nvs_open_mode_t_NVS_READWRITE, &mut handle) != ESP_OK {
            return false;
        }
        let mut ok = true;
        for (key, val) in pairs {
            match (CString::new(nvs_key(key)), CString::new(*val)) {
                (Ok(k), Ok(v)) => {
                    if nvs_set_str(handle, k.as_ptr(), v.as_ptr()) != ESP_OK {
                        warn!("NVS: failed to write '{key}'");
                        ok = false;
                    }
                }
                _ => {
                    warn!("NVS: invalid value for '{key}'");
                    ok = false;
                }
            }
        }
        ok &= nvs_commit(handle) == ESP_OK;
        nvs_close(handle);
        ok
    }
}

/// Graphic EQ gains from the setting: up to 30 comma-separated values in dB
/// (25 Hz band first), clamped to +/-12 dB in 0.5 dB steps; missing or
/// invalid values are 0 (flat).
pub fn parse_geq(text: &str) -> [f32; 30] {
    let mut gains = [0.0; 30];
    for (g, v) in gains.iter_mut().zip(text.split(',')) {
        let db: f32 = v.trim().parse().unwrap_or(0.0);
        *g = if db.is_finite() { (db.clamp(-12.0, 12.0) * 2.0).round() / 2.0 } else { 0.0 };
    }
    gains
}

/// The setting text for `gains`; empty when flat.
pub fn format_geq(gains: &[f32; 30]) -> String {
    if gains.iter().all(|&g| g == 0.0) {
        return String::new();
    }
    gains.iter().map(|g| g.to_string()).collect::<Vec<_>>().join(",")
}
