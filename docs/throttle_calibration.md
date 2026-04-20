# TSDZ8 Throttle Calibration & Tuning

## Default ADC Range
- `ADC_THROTTLE_MIN_VALUE = 47` (~0.92V) — `main.h:305`
- `ADC_THROTTLE_MAX_VALUE = 176` (~3.44V) — `main.h:306`
- ADC conversion: `voltage = adc_8bit × 5V / 256`

## Real-World Measurements (default TSDZ8 throttle)
- Throttle lever total travel: 22mm
  - First 7mm: dead zone (below min threshold)
  - Middle 8.2mm: active range (only 1/3 of lever travel)
  - Last 6.8mm: dead zone (above max threshold)
- Voltage measurements (5.23V supply):
  - Throttle off: 0.82V
  - Motor starts: 1.8V
  - Motor max: 3.6V
  - Full lever: 4.48V
- Result: throttle feels like an on/off switch with very little fine control

## Recommended Calibration
- **Throttle min = 50, Throttle max = 215** — tested on real TSDZ8, significantly better fine control than defaults (47/176)
- Widens the active ADC window from ~1.8V–3.44V to ~0.98V–4.20V, using more of the physical lever travel
- Values set via display configuration (`rx_buffer[12]` and `rx_buffer[13]`)
- **Warning**: these bytes are shared with `motor_temperature_min/max_value_to_limit` — only meaningful when `optional_ADC_function = 2` (throttle), not `1` (temperature)

## Firmware Behavior (`ebike_app.c:1289-1361`)
- Raw ADC mapped from `[throttle_min, throttle_max]` to `[0, 255]`
- Values below min → 0%, above max → 100% (clamped by `map_ui8`)
- Throttle 0-255 maps linearly to `[0, battery_current_max]`
- Throttle only overrides pedal assist if its current target is higher
- Speed-dependent ramp: slower acceleration at low speed, faster at high speed

## Display Settings Affecting Throttle
| Setting | Source | Effect |
|---------|--------|--------|
| Throttle Enabled | `rx_buffer[5]` bit 5 | Master on/off for all throttle logic |
| Throttle Legal | `rx_buffer[5]` bit 6 | If set, throttle only works while pedaling (cadence > 0) |
| Optional ADC Function | `rx_buffer[10]` | 0=not in use, 1=temperature, 2=throttle |
| Virtual Throttle | `rx_buffer[11]` | Display-sent throttle value (0-255), overrides hardware ADC |
| Throttle Min | `rx_buffer[12]` | ADC floor for mapping (shared with temp min) |
| Throttle Max | `rx_buffer[13]` | ADC ceiling for mapping (shared with temp max) |

## Startup Safety (E05 Error)
- For first 2 seconds after power-on, if throttle ADC > `ADC_THROTTLE_MIN_VALUE + 5`, firmware sets ERROR_THROTTLE (E05)
- Prevents riding with a stuck/jammed throttle
- Stock controller throws EO-4 if throttle voltage exceeds ~1.05V during boot — **rcflyers**

## Endless Sphere Thread Findings
Source: https://endless-sphere.com/sphere/threads/tsdz8-throttle-scaling.128104/ (Jul 2025 – Mar 2026, 16 posts)

### Hardware Workaround Attempts
- **rcflyers** tried two potentiometers on a breadboard between throttle and controller to shift the voltage range
  - Pot 1 (series): 46 ohms, Pot 2: 44 ohms / 8.7k ohms
  - Initially successful but caused EO-4 error on next power cycle — the adjusted rest voltage exceeded the 1.05V boot threshold
  - Fundamental conflict: controller needs <1.05V at boot, but useful throttle starts at ~1.5V
- **rcflyers** proposed wiring a normally-closed momentary push-button in series with throttle 5V line — hold during boot to disconnect throttle, release after boot completes
- **TommyCat** recommended 25-turn trimpots for finer adjustment, targeting ~1.6V rest / ~3.7V wide-open
- **amberwolf** suggested op-amp rescaling, Arduino MCU remapping, or replacing Hall throttle with potentiometer type
- **TommyCat** also recommended half-twist throttle over thumb throttle for better modulation on rough terrain

### Bogging Issue at High Throttle
- **n00b** reported motor reaches peak RPM at ~5/8 throttle travel, then bogs and lopes (stuttering) beyond that point — suggests non-linear or poorly-calibrated upper throttle mapping

### Key Takeaways
- Stock throttle outputs 0.82V–4.48V but controller only uses 1.8V–3.6V
- Motor power saturates around 3.4V — additional voltage produces no extra power
- OSF firmware fix (adjusting `throttle_min`/`throttle_max` via display config) is cleaner than hardware pot modifications since it avoids the boot voltage conflict entirely

## Potential Firmware Improvements

### 1. Add expo curve to throttle-to-current mapping (high priority)
- Currently throttle maps linearly to battery current (`ebike_app.c:1321-1325`)
- Small thumb movements at low end cause large current jumps — biggest contributor to on/off feel
- Torque sensor already has an expo curve (katana's work) — throttle has nothing similar
- Adding a configurable exponential curve would give finer control at low throttle positions

### 2. Scale duty cycle target with throttle position (medium priority)
- Currently any throttle input sets `ui8_duty_cycle_target = ui8_pwm_duty_cycle_max` (`ebike_app.c:1356`)
- Motor tries to spin as fast as possible within the current limit, even at minimal throttle
- Scaling duty cycle proportionally to throttle position would give smoother speed-based control instead of pure current limiting

### 3. Update default ADC min/max (low priority, easy)
- Defaults 47/176 (`main.h:305-306`) are too narrow for typical TSDZ8 throttles
- Tested values: 50/215 works significantly better
- Mostly matters when display config isn't being used

### 4. Investigate bogging at high throttle
- **n00b** reported stuttering at ~5/8 throttle travel
- Possible cause: `ui8_adc_battery_current_target_throttle` oscillating around `ui8_adc_battery_current_max` (`ebike_app.c:1348`), causing the ramp direction to keep switching between up and down
- May need hysteresis or deadband near the current max threshold
