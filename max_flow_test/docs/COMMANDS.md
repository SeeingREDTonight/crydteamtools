# Command reference

Three commands are exposed by the plugin.

## `TMC_FLOW_FIND_MAX`

Run the StallGuard-based flow test (Auto-SGT → Coarse → Bisection → Verification).

| Parameter | Default | Description |
|---|---|---|
| `START` | 10 | Starting flow (mm³/s) |
| `MAX` | 80 | Upper search bound |
| `COARSE_STEP` | 10 | Coarse sweep step size (use 5 for low-flow setups) |
| `REF_FLOW` | 15 (config `reference_flow`) | Fixed low reference flow. When `START` is well above it, two slip-free reference steps (`REF_FLOW` and `REF_FLOW`+5) run before the sweep and anchor the trigger baselines and Auto-SGT — so a high `START` can't blind the detection. `0` disables |
| `MIN_STEP` | 1 | Bisection precision |
| `DURATION` | 5 | Seconds per measurement |
| `REPEAT` | 5 | Repetitions per measurement |
| `VERIFY_REPEATS` | 5 | Repetitions in the verify phase |
| `COOLDOWN` | 15 | Pause between phases (seconds) |
| `PURGE` | 0 | Purge length (mm) before test |
| `MAX_BISECT_STEPS` | 6 | Max bisection iterations |
| `AUTO_SGT` | 1 | `1` = run Auto-SGT calibration before test (SG2 drivers only). `0` = skip |
| `SAVE_SGT` | 0 | `1` = keep the auto-tuned SGT after the test AND stage it as `driver_SGT` for `SAVE_CONFIG` (persisted in printer.cfg). Overrides `KEEP_SGT` |
| `KEEP_SGT` | 0 | `1` = leave the tuned SGT active until next FIRMWARE_RESTART. `0` = restore original after test |
| `FAN_SPEED` | config `test_fan_speed` (0) | Part-cooling fan speed in % (0–100), locked for the whole test and restored afterwards — fan speed materially changes the achievable max flow |
| `COLD_EXTRUSION_HINT` | 0 | Flow (mm³/s) you observed as under-extruding; drawn as a marker line in the HTML report. Report-only, the detection ignores it |
| `MATERIAL` | (blank) | Filament type, e.g. `PLA`, `PETG`, `ABS`. Recorded in the CSV/HTML (the Compare tab checks it). On a Kalico MPC hotend it also sets MPC's filament density / heat capacity for the test — through your `_SET_MPC_MATERIAL` macro if you have one, otherwise from the table in Kalico's MPC docs — and restores the previous values afterwards. Blank = unchanged behaviour |
| `TEMP` | 0 | Hotend temperature (°C) to heat to and wait for (within 1 °C, via `SET_HEATER_TEMPERATURE` + `TEMPERATURE_WAIT`) before the test. `0` keeps the current target (you heat manually) |
| `SETTLE` | 20 (config `idle_settle`) | Seconds to hold temperature without extruding before each idle heater baseline, so the PID output is steady |
| `IDLE` | 60 (config `idle_measure`) | Seconds of idle heater-duty measurement, taken at the start (after the fan is locked) and again at the end. Feeds the `idle_pwm`, `melt_duty` and `melt_duty_per_flow` CSV columns. Data only, no trigger. `0` disables both baselines |
| `BDWIDTH` | auto (config `bdwidth`) | bdwidth sensor (name, `auto`, or `none`) whose motion counter is read before and after every step. Switched to motion-only (and `M221 S100`) for the test, restored at the end. Feeds the `bdw_cmd_mm`, `bdw_meas_mm` and `bdw_ratio` CSV columns. Triggers only through `BDW_MIN_RATIO` |
| `BDW_MIN_RATIO` | 0.6 (config `bdw_min_ratio`) | Fail a step when BDWidth saw less than this fraction of the expected filament feed (scale-corrected by the earlier steps' median). Coarse on purpose: the sensor is good for "filament stopped", not for a few percent of slip. `0` = record only |
| `ENCODER` | auto (config `encoder`) | Klipper `[filament_motion_sensor]` (e.g. BTT SFS) used for a "filament stopped" check when no bdwidth is found: name, `auto` or `none`. Its runout action is disabled during the test and restored after. Adds the `enc_gap_mm` CSV column |
| `BUFFER` | auto (config `buffer`) | Synced `[filament_buffer]` used as the feed sensor when there is no BDWidth: `auto` or `none`. The test syncs it if needed, measures the feed from its average rate, stops on a jam (slider at its full end for `buffer_jam_mm`), and restores its trim and sync state |
| `SPOOLMAN` | 1 | 0 = don't read the active spool from Spoolman (config `spoolman_url`, `spoolman_fields`) |
| `FILAMENT_NAME` etc. | from Spoolman | Replace one Spoolman field for this run: the upper-case CSV key, underscores for spaces |
| `ENCODER_GAP` | 0 = auto (config `encoder_gap`) | Fail a step when the extruder pushed this many mm past the encoder's last pulse. Auto = 2 × the sensor's `detection_length`, at least 10 mm |
| `NO_HTML` | 0 | Set 1 to skip HTML report |
| `SKIP_TMC_CHECK` | 0 | Set 1 to bypass config validation |

Defaults marked *config* can be set in `tmc_flow_test_settings.cfg`
under `[tmc_flow_test]` (the lower-case name shown); the parameter on the
command still overrides them for that run. The `CRYD_FLOW_TEST` macro
(and the presets built on it) passes `TEMP`, `MATERIAL`, `BUFFER`,
`BDWIDTH`, `MMU_ENCODER`, `ENCODER`, `BDW_MIN_RATIO`, `SETTLE`, `IDLE`
and `SPOOLMAN` on when given, so they show in the Mainsail / Fluidd
macro dialog; left blank, the config defaults apply. The GUI page does
not pass them — set the config options for it.

With a bdwidth or `[filament_motion_sensor]`, a step ends after the first
rep that shows the filament stopped, instead of running all reps. If
BDWidth reads the filament badly (median under 80 %, or erratic, over the
first four steps), its checks become report-only for that run.

Optional chamber fans are set in `tmc_flow_test_settings.cfg`
(`chamber_fans:`), not on the command line.

### Examples

```
# Default (medium-flow setup)
TMC_FLOW_FIND_MAX

# High-flow setup (Goliath, Bondtech CHT 0.8)
TMC_FLOW_FIND_MAX MAX=150 START=25 COARSE_STEP=5

# Low-flow setup (V6 stock 0.4)
TMC_FLOW_FIND_MAX MAX=30 START=5 COARSE_STEP=5

# Keep the tuned SGT after test ends
TMC_FLOW_FIND_MAX MAX=150 START=10 COARSE_STEP=5 KEEP_SGT=1

# Skip Auto-SGT and use your configured SGT directly
TMC_FLOW_FIND_MAX MAX=150 START=10 AUTO_SGT=0

# Quicker, less accurate
TMC_FLOW_FIND_MAX REPEAT=3 VERIFY_REPEATS=3 COOLDOWN=10 COARSE_STEP=10

# More accurate (longer)
TMC_FLOW_FIND_MAX REPEAT=10 DURATION=8 VERIFY_REPEATS=10 COARSE_STEP=5

# Heat to 240 °C, record the filament and set Kalico MPC for PLA
TMC_FLOW_FIND_MAX START=25 COARSE_STEP=5 MAX=100 TEMP=240 MATERIAL=PLA

# Same filament at several temperatures (load the CSVs into the
# report's Compare runs tab afterwards)
TMC_FLOW_FIND_MAX START=25 COARSE_STEP=5 MAX=100 TEMP=220 MATERIAL=PLA
TMC_FLOW_FIND_MAX START=25 COARSE_STEP=5 MAX=100 TEMP=260 MATERIAL=PLA

# Use a specific BDWidth sensor, record its feed but never stop on it
TMC_FLOW_FIND_MAX START=25 COARSE_STEP=5 TEMP=240 BDWIDTH=fila_width_0 BDW_MIN_RATIO=0

# No motion sensor at all (heater collapse alone stops the run), no idle readings
TMC_FLOW_FIND_MAX START=25 COARSE_STEP=5 TEMP=240 BDWIDTH=none ENCODER=none IDLE=0
```

---

## `TMC_FLOW_STATUS`

Diagnostic check: reads current SG value, verifies driver, chopper mode, and StallGuard threshold. **Run this before the first test.**

| Parameter | Default | Description |
|---|---|---|
| `ACTIVATE` | 1 | Briefly run motor (1 mm extrusion) so SG can be read |

```
TMC_FLOW_STATUS
```

---

## `TMC_FLOW_GUI`

Writes the beginner-friendly **control panel** (`tmc_flow_gui.html`) into the
output folder, with your live driver/config values baked in. No parameters.
See **[GUI.md](GUI.md)**.

```
TMC_FLOW_GUI
```

(UI macro: `CRYD_FLOW_GUI`)

---

## `TMC_FLOW_SGT_CALIBRATE`

Standalone SGT tuning **with persistence**: runs the same probe-based
auto-tune the main test uses (anchored at a low, slip-free flow), keeps the
tuned value active and stages it as `driver_SGT` for Klipper's
`SAVE_CONFIG`. After running it, execute `SAVE_CONFIG` — the value is
written into printer.cfg's autosave block and survives every restart.
SG2 drivers only (TMC5160/2130/2240). Hotend must be at printing
temperature (it extrudes).

| Parameter | Default | Description |
|---|---|---|
| `FLOW` | config `reference_flow` (15) | Probe flow (mm³/s) the SGT is calibrated at |
| `SAVE` | 1 | `1` = stage for `SAVE_CONFIG`; `0` = session-only (until `FIRMWARE_RESTART`) |

```
TMC_FLOW_SGT_CALIBRATE
SAVE_CONFIG
```

(UI macro: `CRYD_FLOW_SGT_CALIBRATE`)

---

## `TMC_FLOW_TEST_SG_VARIANTS` *(TMC2209 only)*

Empirical pre-flight check: probes SG_RESULT in both StealthChop and SpreadCycle to determine which mode produces a usable slip signal on YOUR hardware. **Mandatory before relying on max-flow results from a TMC2209.**

| Parameter | Default | Description |
|---|---|---|
| `LOW_FLOW` | 5 | Low-load probe flow (mm³/s) |
| `HIGH_FLOW` | 20 | High-load probe flow (mm³/s) — set this near or above your hotend's expected slip point |
| `DURATION` | 5 | Seconds per probe |
| `REPEAT` | 5 | Repetitions per probe |
| `SGTHRS` | 100 | Temporary SGTHRS used for the test (your config is restored after) |

```
TMC_FLOW_TEST_SG_VARIANTS LOW_FLOW=30 HIGH_FLOW=140 DURATION=8
```

See [ADVANCED.md → TMC2209 pre-flight check](ADVANCED.md#tmc2209-pre-flight-check) for what to do with the output.
