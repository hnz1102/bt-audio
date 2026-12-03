//! 2.1ch crossover done on the ESP32: 4th-order Linkwitz-Riley (two cascaded
//! 2nd-order Butterworth sections), high-pass on L/R for the main amplifier
//! and low-pass on the mono sum (L+R)/2 for the woofer amplifier. The two LR4
//! outputs sum flat in magnitude and phase at the crossover frequency.
//! The woofer path also gets a subsonic high-pass (4th order, 24 dB/oct) that
//! removes content below what the woofer can reproduce, which otherwise only
//! drives the cone into excessive excursion (buzzing).
//! A peaking EQ (bass boost) on the woofer path makes up for the small
//! woofer's low-frequency roll-off.
//! A 30-band graphic EQ (ISO 1/3-octave centres) runs on L/R before the
//! crossover.
//!
//! The filters process whole blocks with the esp-dsp assembly biquad
//! (direct form II), about twice as fast as a per-sample loop. A section
//! keeps its state when its coefficients change, so moving a setting does not
//! restart it from silence. A 0 dB peaking section passes its input exactly
//! whatever its state (b = a), so flat bands stay in the chain: skipping them
//! would leave their state stale for when they are turned up.
// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Hiroshi Nakajima

use std::f32::consts::{FRAC_1_SQRT_2, PI};

/// Biquad coefficients, normalised (a0 = 1), RBJ cookbook forms.
#[derive(Clone, Copy)]
struct Coef {
    b0: f32,
    b1: f32,
    b2: f32,
    a1: f32,
    a2: f32,
}

impl Coef {
    /// Passes the input unchanged.
    const IDENTITY: Self = Self { b0: 1.0, b1: 0.0, b2: 0.0, a1: 0.0, a2: 0.0 };

    /// Butterworth (Q = 1/sqrt(2)) low- or high-pass.
    fn butterworth(high_pass: bool, freq: f32, rate: f32) -> Self {
        let w0 = 2.0 * PI * freq / rate;
        let (sin, cos) = w0.sin_cos();
        let alpha = sin / (2.0 * FRAC_1_SQRT_2);
        let a0 = 1.0 + alpha;
        let (b0, b1) = if high_pass { ((1.0 + cos) / 2.0, -(1.0 + cos)) } else { ((1.0 - cos) / 2.0, 1.0 - cos) };
        Self { b0: b0 / a0, b1: b1 / a0, b2: b0 / a0, a1: -2.0 * cos / a0, a2: (1.0 - alpha) / a0 }
    }

    /// Peaking EQ: `gain_db` at `freq`, bandwidth set by `q`. Identity at
    /// 0 dB and for a centre too close to the Nyquist frequency.
    fn peaking(freq: f32, gain_db: f32, q: f32, rate: f32) -> Self {
        if gain_db == 0.0 || freq >= 0.46 * rate {
            return Self::IDENTITY;
        }
        let a = 10f32.powf(gain_db / 40.0);
        let w0 = 2.0 * PI * freq / rate;
        let (sin, cos) = w0.sin_cos();
        let alpha = sin / (2.0 * q);
        let a0 = 1.0 + alpha / a;
        Self {
            b0: (1.0 + alpha * a) / a0,
            b1: -2.0 * cos / a0,
            b2: (1.0 - alpha * a) / a0,
            a1: -2.0 * cos / a0,
            a2: (1.0 - alpha / a) / a0,
        }
    }
}

/// One biquad section run by esp-dsp: coefficients in its order
/// (b0 b1 b2 a1 a2) and the direct form II state.
#[derive(Clone, Copy)]
struct Section {
    coef: [f32; 5],
    w: [f32; 2],
}

impl Default for Section {
    fn default() -> Self {
        Self::new(Coef::IDENTITY)
    }
}

impl Section {
    fn new(c: Coef) -> Self {
        Self { coef: [c.b0, c.b1, c.b2, c.a1, c.a2], w: [0.0; 2] }
    }

    /// New coefficients, state kept.
    fn retune(&mut self, c: Coef) {
        self.coef = Self::new(c).coef;
    }

    /// Filters `input` into `output` (same length; may be the same buffer).
    fn run(&mut self, input: *const f32, output: *mut f32, len: usize) {
        unsafe {
            esp_idf_svc::sys::bt_shim::bt_shim_biquad(input, output, len as i32, self.coef.as_mut_ptr(), self.w.as_mut_ptr());
        }
    }

    fn run_in_place(&mut self, buf: &mut [f32]) {
        self.run(buf.as_ptr(), buf.as_mut_ptr(), buf.len());
    }
}

/// Two cascaded Butterworth sections = one LR4 filter.
#[derive(Clone, Copy, Default)]
struct Lr4([Section; 2]);

impl Lr4 {
    fn new(high_pass: bool, freq: f32, rate: f32) -> Self {
        let q = Section::new(Coef::butterworth(high_pass, freq, rate));
        Self([q, q])
    }

    fn retune(&mut self, high_pass: bool, freq: f32, rate: f32) {
        let c = Coef::butterworth(high_pass, freq, rate);
        self.0[0].retune(c);
        self.0[1].retune(c);
    }

    /// `input` filtered into `output` (same length).
    fn run(&mut self, input: &[f32], output: &mut [f32]) {
        debug_assert_eq!(input.len(), output.len());
        self.0[0].run(input.as_ptr(), output.as_mut_ptr(), output.len());
        self.0[1].run_in_place(output);
    }
}

/// Frames per processing block; packets are processed in blocks of up to
/// this size.
pub const BLOCK: usize = 128;

/// Work buffers for one block.
pub struct Buffers {
    /// Input L/R (graphic EQ applied in place).
    pub l: [f32; BLOCK],
    pub r: [f32; BLOCK],
    /// Crossover outputs: main L/R high-passed, woofer.
    pub hl: [f32; BLOCK],
    pub hr: [f32; BLOCK],
    pub w: [f32; BLOCK],
    tmp: [f32; BLOCK],
}

impl Buffers {
    pub fn new() -> Box<Self> {
        Box::new(Self {
            l: [0.0; BLOCK],
            r: [0.0; BLOCK],
            hl: [0.0; BLOCK],
            hr: [0.0; BLOCK],
            w: [0.0; BLOCK],
            tmp: [0.0; BLOCK],
        })
    }
}

/// Graphic EQ centre frequencies (ISO 266 1/3-octave series), Hz.
pub const GEQ_BANDS: [f32; 30] = [
    25.0, 31.5, 40.0, 50.0, 63.0, 80.0, 100.0, 125.0, 160.0, 200.0, 250.0, 315.0, 400.0, 500.0, 630.0, 800.0, 1000.0,
    1250.0, 1600.0, 2000.0, 2500.0, 3150.0, 4000.0, 5000.0, 6300.0, 8000.0, 10000.0, 12500.0, 16000.0, 20000.0,
];
/// Q of a 1/3-octave band.
const GEQ_Q: f32 = 4.32;

/// 30-band graphic EQ on L/R.
pub struct GraphicEq {
    rate: f32,
    gains_db: [f32; 30],
    l: [Section; 30],
    r: [Section; 30],
}

impl GraphicEq {
    pub fn new(rate: u32) -> Box<Self> {
        let mut eq = Box::new(Self { rate: 0.0, gains_db: [0.0; 30], l: [Section::default(); 30], r: [Section::default(); 30] });
        eq.set_rate(rate);
        eq
    }

    /// Recomputes the coefficients and clears the state for a new rate.
    pub fn set_rate(&mut self, rate: u32) {
        self.rate = rate as f32;
        for k in 0..30 {
            let s = Section::new(Coef::peaking(GEQ_BANDS[k], self.gains_db[k], GEQ_Q, self.rate));
            (self.l[k], self.r[k]) = (s, s);
        }
    }

    /// Sets the band gains in dB; bands that changed are retuned.
    pub fn set_gains(&mut self, gains_db: &[f32; 30]) {
        for k in 0..30 {
            if gains_db[k] != self.gains_db[k] {
                self.gains_db[k] = gains_db[k];
                let c = Coef::peaking(GEQ_BANDS[k], gains_db[k], GEQ_Q, self.rate);
                self.l[k].retune(c);
                self.r[k].retune(c);
            }
        }
    }

    /// Filters L/R in place.
    pub fn run(&mut self, l: &mut [f32], r: &mut [f32]) {
        for (ql, qr) in self.l.iter_mut().zip(self.r.iter_mut()) {
            ql.run_in_place(l);
            qr.run_in_place(r);
        }
    }
}

pub struct Crossover {
    // Main high-pass and woofer low-pass frequencies; equal for a flat sum.
    hp_freq: f32,
    lp_freq: f32,
    rate: f32,
    // 0 = off.
    subsonic_hz: u32,
    hp_l: Lr4,
    hp_r: Lr4,
    lp: Lr4,
    subsonic: Lr4,
    // Bass EQ: (Hz, dB); 0 dB = off.
    eq_hz: u32,
    eq_db: u32,
    eq: Section,
}

// Bandwidth of the bass EQ: about 1.5 octaves.
const EQ_Q: f32 = 0.9;

impl Crossover {
    pub fn new(hp_hz: u32, lp_hz: u32, subsonic_hz: u32, rate: u32) -> Self {
        let mut x = Self {
            hp_freq: hp_hz as f32,
            lp_freq: lp_hz as f32,
            rate: 0.0,
            subsonic_hz,
            hp_l: Lr4::default(),
            hp_r: Lr4::default(),
            lp: Lr4::default(),
            subsonic: Lr4::default(),
            eq_hz: 60,
            eq_db: 0,
            eq: Section::default(),
        };
        x.set_rate(rate);
        x
    }

    /// Recomputes the coefficients (and clears the filter state) for a new
    /// sample rate.
    pub fn set_rate(&mut self, rate: u32) {
        let rate = rate as f32;
        self.rate = rate;
        self.hp_l = Lr4::new(true, self.hp_freq, rate);
        self.hp_r = self.hp_l;
        self.lp = Lr4::new(false, self.lp_freq, rate);
        self.subsonic = Lr4::new(true, self.subsonic_hz.max(1) as f32, rate);
        self.eq = Section::new(Coef::peaking(self.eq_hz as f32, self.eq_db as f32, EQ_Q, rate));
    }

    /// Changes the woofer bass EQ (centre Hz, boost dB; 0 dB = off); no-op if
    /// unchanged.
    pub fn set_eq(&mut self, hz: u32, db: u32) {
        if (hz, db) != (self.eq_hz, self.eq_db) {
            (self.eq_hz, self.eq_db) = (hz, db);
            self.eq.retune(Coef::peaking(hz as f32, db as f32, EQ_Q, self.rate));
        }
    }

    /// Changes the main high-pass and the woofer low-pass frequencies; each
    /// is a no-op if unchanged. The outputs sum flat only when both are equal:
    /// a higher high-pass leaves a dip between them, a lower one a bump.
    pub fn set_freq(&mut self, hp_hz: u32, lp_hz: u32) {
        let (hp_freq, lp_freq) = (hp_hz as f32, lp_hz as f32);
        if hp_freq != self.hp_freq {
            self.hp_freq = hp_freq;
            self.hp_l.retune(true, hp_freq, self.rate);
            self.hp_r.retune(true, hp_freq, self.rate);
        }
        if lp_freq != self.lp_freq {
            self.lp_freq = lp_freq;
            self.lp.retune(false, lp_freq, self.rate);
        }
    }

    /// Changes the woofer subsonic high-pass (0 = off); no-op if unchanged.
    pub fn set_subsonic(&mut self, hz: u32) {
        if hz != self.subsonic_hz {
            self.subsonic_hz = hz;
            self.subsonic.retune(true, hz.max(1) as f32, self.rate);
        }
    }

    /// Filters the first `n` frames of `b.l` / `b.r` into `b.hl` / `b.hr`
    /// (main) and `b.w` (woofer). The subsonic filter and the bass EQ always
    /// run (a 0 dB peaking EQ passes the signal unchanged), so turning them on
    /// or off does not restart them from a stale state.
    pub fn run(&mut self, b: &mut Buffers, n: usize) {
        for i in 0..n {
            b.tmp[i] = 0.5 * (b.l[i] + b.r[i]);
        }
        self.lp.run(&b.tmp[..n], &mut b.w[..n]);
        self.subsonic.run(&b.w[..n], &mut b.tmp[..n]);
        if self.subsonic_hz > 0 {
            b.w[..n].copy_from_slice(&b.tmp[..n]);
        }
        self.eq.run_in_place(&mut b.w[..n]);
        self.hp_l.run(&b.l[..n], &mut b.hl[..n]);
        self.hp_r.run(&b.r[..n], &mut b.hr[..n]);
    }
}

/// Peak limiter that keeps a path below 16-bit full scale. Gain drops at once
/// when a sample would exceed the ceiling and recovers over `RELEASE_S`, so
/// loud peaks are turned down smoothly instead of hard-clipped (which crackles).
pub struct Limiter {
    ceiling: f32,
    gain: f32,
    release: f32,
    /// Samples at which the limiter reduced the gain.
    pub engaged: u32,
}

/// Default ceiling, just below 16-bit full scale.
pub const CEILING: f32 = 32_000.0;
const RELEASE_S: f32 = 0.2;

impl Limiter {
    pub fn new(rate: u32, ceiling: f32) -> Self {
        let mut l = Self { ceiling, gain: 1.0, release: 0.0, engaged: 0 };
        l.set_rate(rate);
        l
    }

    pub fn set_rate(&mut self, rate: u32) {
        self.release = 1.0 - (-1.0 / (RELEASE_S * rate as f32)).exp();
    }

    /// Returns the gain to apply to a sample (or linked stereo pair) whose
    /// absolute peak is `peak`.
    #[inline]
    pub fn gain(&mut self, peak: f32) -> f32 {
        self.gain += (1.0 - self.gain) * self.release;
        if peak * self.gain > self.ceiling {
            self.gain = self.ceiling / peak;
            self.engaged += 1;
        }
        self.gain
    }
}
