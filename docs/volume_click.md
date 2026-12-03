# Volume clicks: cause and fix

![Volume clicks: cause and fix](volume_click.png)

## Symptom

- Both the woofer and the main L/R speakers crackled ("pachi-pachi"), even
  when nobody touched the volume knobs. At volume 0 there was no noise.
- On a scope, the speaker waveform jumped at each click: it looked like a
  sudden phase flip, and the amplitude moved up and down between clicks.
- The power supply and the idle signal were clean.

## What it was not

These were checked and ruled out first:

| Suspect | Test | Result |
|---------|------|--------|
| Discontinuities in the I2S data (crossover, 32-bit slot packing) | Counted jumps in the woofer samples on the ESP32 | none |
| The woofer amplifier's I2S shift (P0-R41) | Reverted it | no change, and L/R crackled as well |
| MCLK quality | GPIO0's MCLK was a triangle wave (BOOT switch and RTS transistor load); raised the drive strength | clean square wave, still crackled |
| 32-bit I2S slots | Back to 16-bit I2S | no change |
| Supply noise every 250 ms | Another USB PD charger | separate issue: that charger only |

## Cause

The volume knobs were turned into volume register writes on the TAS5754M,
and the knobs never stood still as far as the firmware was concerned.

1. **The ADC reading jitters.** The wiper voltage of an idle knob still reads
   a few counts up and down on the ESP32's ADC, with occasional spikes.
2. **Each jitter became a register write.** The firmware turned the reading
   into a volume step and wrote it over I2C whenever it changed. A log
   counter showed **3228-4666 volume register writes per minute** with the
   knobs untouched.
3. **The TAS5754M applies a volume change at once.** Its digital volume moves
   in 0.5 dB steps, and a new value takes effect between two samples. A gain
   step in the middle of a waveform is a discontinuity, which the speaker
   plays as a click. Thousands of steps per minute were the constant
   crackle, and the gain going back and forth was the amplitude moving.
4. **Turning a knob did the same on purpose.** Even with a perfectly quiet
   ADC, every 0.5 dB step while turning is a step in the waveform.

## Fix

### Step by step: fewer register writes

The writes were cut down first, measured with the same counter (knobs
untouched):

| Change | Writes per minute |
|--------|-------------------|
| Knob position hysteresis only (start) | 3228-4666 |
| + IIR smoothing of the reading (`KNOB_SMOOTHING` 0.15), register rewritten only when the target moves a full step (`VOL_HYSTERESIS`) and then one step per poll | 324 |
| + hysteresis on the ADC reading itself (`KNOB_RAW_HYSTERESIS`, 16 counts) | 4-16 |
| + a move must last 2 polls in a row (`KNOB_SETTLE`) | 7 |

This made the idle knob almost quiet, but turning a knob still clicked,
because each write is still a step.

### Final: digital volume on the ESP32

The volume moved from the amplifier registers into the ESP32's audio path
([src/main.rs](../src/main.rs)):

- **Knob reading** (`Knob::update`): the ADC is read 16 times and averaged
  without the lowest and highest sample (spikes); the result is smoothed
  (IIR, 0.15 per 20 ms poll) and held until it moves 16 counts for 2 polls
  in a row. A move across the mute or unmute point always counts.
- **Target gain** (`volume_targets`): the knob positions give the volume in
  0.5 dB steps as before, but it is stored as a linear gain
  (`MAIN_VOL_GAIN`, `WOOFER_VOL_GAIN`) instead of being written to the
  amplifiers.
- **Per-sample ramp** (`render`): each A2DP packet ramps the gain linearly
  from the previous packet's value to the new target, so a change is spread
  over about 23 ms instead of happening between two samples. No step ever
  reaches the waveform.
- **Dither** (`RenderState::dither`): the result is rounded to 16 bits with
  TPDF dither (±1 LSB), so very low volumes do not turn into quantisation
  distortion.
- **Amplifier registers**: the TAS5754M volume registers are set once to the
  ceiling allowed by the measured PVDD and are only written again to mute
  (knob fully counter-clockwise).

### Result

- No clicks with the knobs untouched and none while turning them.
- Volume register writes per minute with the knobs untouched: **0**.

## Related

- The pots have 1 kΩ between their low end and GND, so the fully
  counter-clockwise stop reads about 0.3 V, above the ADC's dead zone. The
  firmware learns that reading and mutes just above it (see the
  [README](../README.md#wiring)).
- In the diagram the waveforms use a 1 kHz tone and an exaggerated 3 dB
  change so the step is visible; a real knob step is 0.5 dB.
