# Handover: joint controller review, fixes and open work

This file records everything found and changed in the joint-controller firmware since commit `b876479`
("fitting", the last commit in the upstream repository), so that the work can be continued by a person or by
Claude Code without the conversations it came from. [CLAUDE.md](../CLAUDE.md) is the short orientation;
[TUNING.md](../TUNING.md) is the procedure at the arm.

**Status, December 2026:** the firmware builds with ESP-IDF v6.1 in every mode without warnings, boots and
arms correctly in QEMU (an emulated ESP32-S3), its control code passes unit tests and a PC simulator, and **none
of the new code has run on the real arm**. All of it was
written and reviewed with Claude (an AI assistant); no human engineer has reviewed it yet.

## Contents

1. [How the work was done](#1-how-the-work-was-done)
2. [Branches and commits](#2-branches-and-commits)
3. [Findings in the original firmware](#3-findings-in-the-original-firmware)
4. [What the first round added](#4-what-the-first-round-added)
5. [Independent review of the first round](#5-independent-review-of-the-first-round)
6. [What the safety round changed](#6-what-the-safety-round-changed)
7. [How it was verified](#7-how-it-was-verified)
8. [Open issues](#8-open-issues)
9. [Next steps, in order](#9-next-steps-in-order)
10. [Things that look wrong but are deliberate](#10-things-that-look-wrong-but-are-deliberate)
11. [Corrections to earlier documents](#11-corrections-to-earlier-documents)

## 1. How the work was done

1. **Review** (Claude, cloud session): read the firmware at `b876479` and its history, the logs, the notebook
   and the README figures; simulated the controller with the real pid_ctrl 0.1.1 code. Result: the review page
   in `review/` (branch `claude/controller-review`).
2. **First round** (same session): bug fixes, an identification mode, a new closed-loop controller, safety
   trips, analysis scripts, a PC simulator and `TUNING.md` (branch `claude/controller-fixes`).
3. **Independent review** (Claude, separate reviewers with no access to the first session): a code review of
   the first round, and a review of the handover page for accuracy and readability. They ran the simulator
   and the scripts themselves.
4. **Safety round** (Claude Code, test-first): fixed the critical and most important findings, added unit
   tests, built with ESP-IDF v6.1 (branch `claude/safety-fixes`).

## 2. Branches and commits

All on the fork `github.com/jdengelbronner-source/robot_arm`. Upstream is `github.com/bcbergmanuu/robot_arm`.

| Commit | Branch | What |
|---|---|---|
| `b876479` | upstream `master` | Starting point ("fitting") |
| `5d270b5` | `claude/controller-review` | Review page and the replacement controller |
| `7ba72aa` | `claude/controller-fixes` | Bug fixes; IDENTIFY and CONTROL modes; trips |
| `53e2111` | `claude/controller-fixes` | `fit_plant.py`, `plot_moves.py`, `tools/host_sim` |
| `193c52a` | `claude/controller-fixes` | `TUNING.md`; README modes section |
| `c5076ef` | `claude/safety-fixes` | Arming, IDLE default, saturation trip, anti-windup, measured dt, configurable thresholds, unit tests |
| `c768734` | `claude/safety-fixes` | `CLAUDE.md`, `docs/HANDOVER.md` |
| (next) | `claude/safety-fixes` | Arm button must be seen released first; `tools/qemu_run.py`; QEMU and PCNT results in this file |

The fork's `master` has the review and first-round branches merged (pull requests #1 and #2). **Use
`claude/safety-fixes`**: the first-round code moves the motor on every reset without arming.

## 3. Findings in the original firmware

Line numbers refer to `b876479` unless another commit is named. Verified by two independent passes; the
pid_ctrl behaviour was checked against the 0.1.1 source.

**Important context:** at `b876479` every `pid_compute()` call is commented out (`main/motor_pid.c:364, 375,
380`). That commit runs an open-loop pulse test. Findings 1 to 4 describe the cascade *as written* (and as last
enabled in `cd94b04`, "added torque to pid"), not what `b876479` executes.

1. **The March MATLAB gains never ran in closed loop.** In the version the README describes (`be013e3`),
   `MEASURE_STATE` is defined (`main/motor_pid.c:34`): the control callback logs and returns before the PID
   code (`:117-119`), and the timer that drives it only starts inside that `#ifdef` (`:302-306`). Earlier
   versions did run closed loop (`5c513d4`, Oct 2025; `98969cf` "working ble pid", Nov 2025), with other gains.
2. **Effectively no integral action.** pid_ctrl 0.1.1 adds the error to its sum, then clamps the sum to
   `[min_integral, max_integral]`, then multiplies by ki. The velocity loop sets no limits (`:86-92`), so its sum
   stays 0. The position loop has ±1000 (`:97-98`) but its ki (0.00615 × 0.005) makes the integral contribute at
   most about 0.03 counts/s. The torque loop has ±1000 (`:80-81`) and ki 0. In practice all three are P controllers.
3. **The position loop runs on every velocity tick.** `#define innerouter_ratio ((int) (ts_outer)/(ts_inner))`
   (`:28`) casts 0.005 to int first, giving 0, so `outer_loop_cnt++ >= innerouter_ratio` (`:378`) is always true.
4. **Units and rates changed under fixed gains.** Speed became counts/µs (`:371`, commit `8edb74d`); the PWM
   went from 25 kHz/400 ticks to 16 kHz/625 ticks (`f8545d8`); the velocity loop runs every 6th ADC sample
   (`:366`, 1.82 ms at 3300 samples/s, not 1 ms); its output is a ±3000 torque request (`:90-91`) to a loop whose
   sensor reads at most 2047.
5. **The current loop can't work with this sensor.** It closes on the ADS1015 reading of the TB9051FTG's
   current output, which reads roughly duty × current (locked rotor: about 2.24 V × duty²), has no sign, and
   clips at about 34 to 41% duty at the ±256 mV range. Reversing raises the reading, so the loop pushes harder the
   wrong way. kp = 100 (`:136`) is far above the roughly 0.07 a P loop tolerates with this sensor's lag (that
   figure is from the review's model, not measured).
6. **Smaller faults:** `read_adc()` turned small negative readings into about 4095 (`main/ads1015.c:61`, uint16
   shift); the encoder was read then cleared (`:368-369`), losing pulses in between; the PCNT glitch filter was
   off; the motor direction came from a variable nothing writes (`:385-387`), so the motor always turns in
   reverse; `set_controls()` dropped the velocity limit; `executePid()` blocked the ADC task forever after
   printing (the PWM was already 0 by then; an earlier claim that it stayed on was wrong).
7. **The logs can't validate a tuning.** `current5.csv` is a stalled rotor (position stops at 56 to 59
   counts). `output.txt` (deleted in `51c9fd7`, in history from `b7c24a4`) is the only free-running step; its
   time column is synthetic (200 µs × row) and its PWM is on the old 400-tick scale. The motor model fitted to it
   (K 20.7 counts/s per tick at 625 ticks, τ 10.3 ms) is the placeholder still in `joint_config.h`.

## 4. What the first round added

Branch `claude/controller-fixes`.

- **Bug fixes for every mode:** integral limits, outer-loop ratio, counts/s, running encoder count (never
  cleared) with a 1 µs glitch filter, speed limits from the motion code applied atomically,
  `update_pid_params()` returns its result, ADS1015 init steps each checked and 12-bit values sign-extended and
  clamped at 0, errors logged at most once a second, `executePid()` no longer blocks, NVS keys and the
  task-creation check fixed.
- **IDENTIFY mode:** six PWM pulses (±20, ±40, ±60%, 150 ms on, 150 ms off, after 300 ms at 0), logged at
  1 kHz, 2101 samples.
- **CONTROL mode:** `joint_ctrl.c`. One 1 kHz loop: trapezoidal trajectory → position P
  (`v_cmd = v_ref + kp_pos·(p_ref − p)`) → velocity PI with feed-forward (`v_ref/K + a_ref·τ/K +
  u_fric·sign(v_ref)`). Gains from the model: `kp = wc·τ/K`, `ki = wc/K` (PI zero on the plant pole),
  `kp_pos ≤ wc/4`. Speed from count differences with a 2 ms low-pass. Phase margin estimate
  `90° − 57.3·wc·(dead time + vel_tf + 1 ms)`, printed at start and by `fit_plant.py`. Three out-and-back moves
  with a log and a `#MOVE_SUMMARY` line per move.
- **Trips:** travel, following, overcurrent, adc_stale, reversed, stalled. They latch until reset.
- **Tools:** `fit_plant.py` (FOPDT fit per pulse, friction, constant load, encoder-sign check, gain table),
  `plot_moves.py` (table and five-panel plot, overlays), `tools/host_sim` (compiles the real sequence code
  against a simulated motor; options for model mismatch and faults).
- **The current loop was taken out of the new path:** the ADS1015 reading is used only for the trips.

## 5. Independent review of the first round

Severity as the reviewer graded it; status after the safety round. "Fixed" items have a unit test or a build
check (section 7).

| # | Finding | Status |
|---|---|---|
| C1 | The motor starts after every reset (flash, monitor connect, brownout, panic reboot), and limits count from wherever the joint was then; repeated resets can walk a joint into its end stop | **Fixed**: arming required in every moving mode; reset reason printed, brownout/panic/watchdog flagged |
| C2 | No trip for sustained oscillation or long saturation: an unstable loop reported `status=ok` and held at full PWM indefinitely | **Fixed**: `saturated` trip |
| I1 | Anti-windup only bounded the integral to ±full scale, and ignored the feed-forward | **Fixed**: conditional integration, PI written inline |
| I2 | LEGACY (open loop, reverse, no trips) was the default | **Fixed**: `JOINT_MODE_IDLE` is the default; LEGACY waits for arming |
| I3 | Placeholder plant values accepted silently | **Fixed**: CONTROL needs `JOINT_PLANT_MEASURED 1` to build |
| I4 | On a panic the MCPWM keeps its last duty until the chip resets (about 1 s while the backtrace prints) | **Open** (section 8) |
| I5 | Speed assumed exactly 1 ms per tick; a skipped tick doubled it | **Fixed**: measured dt, clamped to 0.25–5 ms |
| I6 | Possible PCNT accumulation race: a read in the window between the counter wrap and the overflow ISR is off by 10000 counts | **Closed for ESP-IDF 6.1**: the driver compensates a pending overflow (section 7) |
| I7 | The over-current trip was described as a current trip; it only fires at high PWM | **Documented**; protection itself still weak (section 8) |
| I8 | Stall and reversed thresholds hard-coded; a joint needing ≥50% PWM to hold would false-trip | **Fixed**: settings in `joint_config.h` |
| I9 | The ADC task may use a whole core: two I2C transactions per sample at 3300 samples/s, priority 9 | **Open** (section 8) |
| I10 | `TUNING.md` lacked an untested-on-hardware warning and first-run precautions | **Fixed** (Windows serial-port details still thin) |
| M1 | LEGACY log units changed (speed counts/s instead of counts/µs; negative ADC reads 0) | **Documented** in README |
| M2 | `host_sim` didn't build with MinGW headers (MIN/MAX from pid_ctrl) | **Fixed**: no longer needs pid_ctrl |
| M3 | The simulator's motor has exactly the controller's model structure, so simulation results are self-consistency checks, not validation; it doesn't exercise `joint_modes.c`, `motor_pid.c` or `ads1015.c` | **Limitation** |
| M4 | `fit_plant.py` hard-codes `VEL_TF` 0.002 and `TS` in its phase-margin and PWM-step table; `--run` out of range raises IndexError | **Open** |
| M5 | `rest_u` is described as gravity load; in simulation it is mostly integrator residue from friction (±14, alternating sign) | **Open** (wording in TUNING.md) |
| M6 | `plot_moves.py` said "during move N" for a trip while holding after it | **Fixed**: `#FAULT` has `during=move|hold` |
| M7 | No check that the move distance fits the travel limit | **Fixed**: build-time `#error` |
| M8 | `setMotorVelocity()` pushes a 0 limit on the first LEGACY call (zero-initialised `motion_paramters`) | **Open**; harmless while the cascade is commented out |
| M9 | NVS key remap: values stored under the old keys would load into a different controller | **Open**; moot while reads are commented out |
| M10 | Dead code: `printer`, `loop_frequency`, an `adc_continuous.h` include, `motion_control.c` (never started) | **Open** |
| M11 | A floating ALERT/RDY pin (ADS1015 absent, no pull-up) may cause an interrupt storm after the init failure | **Open**, unverified |
| M12 | Per-joint values live in one tracked header: easy to flash the hip's numbers into the elbow | **Open**; suggestion in section 9 |

The reviewer also confirmed as sound: the controller maths and trajectory planner (including zero, negative
and too-short moves), the timer/printing-task hand-off, trips latching and cutting PWM in the same tick, and
`fit_plant.py` on messy logs (CRLF, ANSI colours, interleaved IDF and watchdog lines, split lines).

## 6. What the safety round changed

Commit `c5076ef` on `claude/safety-fixes`.

| Change | Where | Test |
|---|---|---|
| **Arming.** After any reset, IDENTIFY, CONTROL and LEGACY wait until `g` arrives on the console or the button on `JOINT_ARM_GPIO` (default 0, BOOT) is held for 1 s; then the 5 s countdown. The last reset reason is logged; brownout, panic and watchdog resets in red. Travel limits count from the position when armed | `joint_seq.c` `joint_arm_update()`; `joint_modes.c` `wait_for_arm()` | `test_arming` |
| **IDLE mode, the default.** Motor off; prints the encoder count when it changes | `joint_modes.c` `joint_idle_task()`; `task_handles.c` | build |
| **`saturated` trip.** Leaky count: +4 per tick at the PWM limit, −1 per tick below; trips at 4 × `JOINT_SAT_TRIP_MS` (200 ms). So it trips after 200 ms in a row, or later when the PWM is at the limit more than 20% of the time | `joint_seq.c` `saturated()` | `test_unstable_loop_trips`, `test_good_tune_does_not_trip` |
| **Anti-windup.** The velocity PI is written out in `joint_ctrl.c` (no longer pid_ctrl). The integral holds while the total output, feed-forward included, is at the limit and the error pushes further; it is also bounded to ±full scale | `joint_ctrl.c` | `test_no_windup_while_saturated` (old code: 624 left with no error; new: ~425) |
| **Measured dt.** `joint_ctrl_tick()` and `joint_run_tick()` take the time since the previous tick; the timer callback measures it | `joint_ctrl.c`, `joint_seq.c`, `joint_modes.c` | `test_speed_uses_measured_dt` |
| **Configurable stall/reversed thresholds:** `JOINT_STALL_PWM_PCT`, `JOINT_STALL_MS`, `JOINT_REVERSED_PWM_PCT`, `JOINT_REVERSED_MS` | `joint_config.h`, `joint_seq.c` | `test_stall_threshold_configurable`, `test_reversed_encoder_trips` |
| **One safety initializer** `JOINT_SAFETY_CONFIG` shared by firmware and simulator | `joint_config.h` | build |
| **Build-time checks:** CONTROL needs `JOINT_PLANT_MEASURED 1` (printed by `fit_plant.py`); `JOINT_MOVE_DIST` must be smaller than `JOINT_TRAVEL_LIMIT` | `joint_config.h` | ESP-IDF build (section 7) |
| **`#FAULT` reports `during=move` or `during=hold`**; `plot_moves.py` words it accordingly | `joint_seq.c`, `plot_moves.py` | tests in `test_unstable_loop_trips`, `test_reversed_encoder_trips` |
| **Docs:** untested-hardware warning, arming, IDLE, new trips, the over-current trip's limits, bench supply advice | `TUNING.md`, `README.md` | — |
| **`make test`** target; `host_sim` builds with any C11 compiler | `tools/host_sim/Makefile`, `test_joint.c` | — |
| **The arm button counts only after it was seen released.** QEMU reads GPIO 0 low, and the first version armed itself 1 s after boot with no input; a stuck, shorted or floating pin on the arm would do the same | `joint_seq.c` `joint_arm_update()` | `test_arming` (fails on the earlier version) |
| **`tools/qemu_run.py`**: runs the built firmware in QEMU and types into its console at set times | `tools/` | — |

## 7. How it was verified

On a Windows PC, December 2026:

- **Unit tests:** `tools/host_sim/test_joint.c`, 25 checks, all passing. Each fix had a test that failed before
  the fix. The anti-windup test was also run against the old `joint_ctrl.c`, where it fails (PWM 624 left).
- **Simulator scenarios** (`host_sim control`): nominal → all 6 moves ok; `--sign-flip` → `reversed` during
  move 1; `--stall-ms=1200` and `--encoder-dead-ms=1200` → `stalled`; `--adc-stale-ms=1200` → `adc_stale`;
  `--theta=0.008 --wc=160 --kp-pos=40 --fric=15` (the reviewer's oscillating case) → `saturated` (before: every
  move `status=ok` with 526–577 ms at the PWM limit); `--fric=9 --noise=2 --wc=120 --kp-pos=30` → all ok.
- **Pipeline:** `host_sim ident` → `fit_plant.py` recovers the model and prints `JOINT_PLANT_MEASURED 1`;
  `plot_moves.py` reports the new trip.
- **ESP-IDF v6.1 build** of a clean export of the branch: IDLE, IDENTIFY, LEGACY and CONTROL with
  `JOINT_PLANT_MEASURED 1` all build with **0 warnings**; CONTROL with the placeholders stops with the intended
  `#error`. Firmware about 229 KB, 78% of the app partition free.

- **QEMU** (ESP-IDF's `qemu-xtensa` 9.2.2, emulated ESP32-S3, driven by `tools/qemu_run.py`):
  - IDLE: boots, prints the settings and `encoder count 0`, reports the missing ADS1015, never arms.
  - IDENTIFY: waits, repeating the arming prompt every 5 s; `x` + Enter does nothing; `g` arms within 10 ms;
    countdown; with the ADS1015 missing it trips `adc_stale` at the first sample, before any PWM. With the
    current checks off it logs all 2101 samples, `status=ok`, no watchdog warning.
  - CONTROL (`JOINT_PLANT_MEASURED 1`, current checks off): arms, holds, starts move 1; QEMU's encoder never
    counts, so `stalled` trips 114 ms into the move and `#FAULT ... during=move` is printed.
  - The first version of the arming code armed itself at 1.0 s with no input, because QEMU reads GPIO 0 low.
    Fixed (section 6) and re-run: it then waits for `g`.
  - QEMU's timing is not real time (ticks 0.02 to 3.4 ms apart, median 0.98 ms): it says nothing about timing
    on the chip.
- **PCNT (I6):** in ESP-IDF 6.1, `pcnt_unit_get_count()` (`components/esp_driver_pcnt/src/pulse_cnt.c`) reads
  the hardware count inside the same spinlock the overflow ISR takes, and adds a pending (not yet handled)
  overflow when the count is past half the limit. The driver's own caveat is a second overflow between two
  register reads, which at ±10000 limits would need over 10000 counts in about a microsecond. No race on 6.1;
  re-check if moving to an older ESP-IDF.

**Not verified:** anything on the board or the arm. In particular: the BOOT button on this PCB (GPIO 0 as an
input after boot), that the friend's monitor is on the UART console port (typed input reaches the firmware only
there: `CONFIG_ESP_CONSOLE_UART_DEFAULT`; USB-Serial-JTAG is the secondary console, output only), the TB9051FTG's behaviour at boot and in
a panic, real encoder noise, gearbox backlash and compliance, gravity, supply sag, I2C timing.

## 8. Open issues

Roughly in order of risk.

1. **Hardware run.** Everything above is simulation. Follow `TUNING.md`, hip first, with a current-limited
   bench supply and a hand on the motor supply switch.
2. **Low-PWM stalls aren't caught by current (I7).** The ADS1015 reads roughly duty × current and clips above
   about a third of full PWM, so `overcurrent` only fires at high PWM. In CONTROL, `stalled` covers stalls once
   the PWM passes `JOINT_STALL_PWM_PCT`; in IDENTIFY only the 150 ms pulse length limits it. A real fix needs
   signed current sampled in step with the PWM (hardware change), or at least a lower ADS1015 gain setting so it
   doesn't clip.
3. **PWM during a panic (I4).** Options: `CONFIG_ESP_SYSTEM_PANIC_PRINT_HALT` is worse (PWM stays on);
   `PANIC_SILENT_REBOOT` shortens the window but loses the backtrace; best is a driver enable pin wired to a GPIO
   that the panic path (or a reset) pulls low. Check the PCB: does the TB9051FTG's EN/ENB come from a GPIO?
4. **ADC task CPU load (I9).** Measure on the board (task watchdog warnings, `vTaskGetRunTimeStats`). If it's
   a problem: read the conversion register without rewriting the pointer each time, or drop to 1600 samples/s.
5. **Arming over the console.** Verified in QEMU on the UART console. If typing `g` does nothing on the
   friend's board, the monitor is probably on the USB-Serial-JTAG port, which is output only; use the BOOT
   button (press it after the prompt appears; a button held since boot is ignored).
6. **CONTROL is a test harness, not the arm's controller.** It runs fixed out-and-back moves. Driving
   `joint_ctrl` from `motion_control.c` (targets from BLE, timing across joints, planning a move only after the
   last one ends, trips kept on) is design work nobody has started.
7. **Smaller items:** M4, M5, M8, M10, M11, M12 in section 5.

## 9. Next steps, in order

1. Build (`idf.py build`), flash IDLE, turn the hip by hand: the count should change smoothly and return when
   turned back. Note which direction counts up.
2. `TUNING.md` steps 1 to 5 on the hip: limits, IDENTIFY, `fit_plant.py`, first CONTROL run at `JOINT_WC` 40.
   Send back the identification log, the `_fit.png`, the pasted lines and the `#MOVE_SUMMARY`/`#FAULT` lines.
3. Steps 6 to 10 on the hip, then the other joints. Shoulder and elbow: check `rest_u` in the worst pose and
   raise `JOINT_STALL_PWM_PCT` if holding needs more than half PWM. Elbow: 1480 counts per degree, so scale
   `JOINT_TRAVEL_LIMIT` and `JOINT_MOVE_DIST` down (the defaults are about 4° and 1.4°). Wrist bend's encoder and
   gear aren't in the README table yet.
4. Per-joint configuration: a `configs/<joint>.h` per joint and a `JOINT_ID` that includes the right one,
   instead of editing one file before every flash.
5. Gravity feed-forward on shoulder and elbow if horizontal runs saturate or lag: holding PWM × cos(joint angle).
6. Connect `joint_ctrl` to the motion code (open issue 7); then retire the old cascade and LEGACY.
7. Replace the README figures with measured ones: identification with the PWM shown, validation on a second
   run, a closed-loop move with following error and PWM against its limits.

## 10. Things that look wrong but are deliberate

- **LEGACY always turns in reverse** (`motor_pid.c`, comment "Left as it was"): it keeps the original
  experiment comparable with earlier logs. LEGACY has no trips.
- **The old cascade in `motor_pid.c` stays commented out**, with its fixes applied, for comparison. CONTROL
  doesn't use it.
- **The joint holds position indefinitely after the CONTROL sequence**, so a gravity-loaded joint doesn't drop.
  The saturation trip covers an unstable hold.
- **`stalled` and `reversed` are on by default and should stay on**; they catch what the current sensor can't
  (supply off, motor or encoder unplugged, wrong encoder sign).
- **`JOINT_PLANT_K` 20.7 / `TAU` 0.0103 are kept** as placeholders so IDENTIFY and the simulator have
  something to start from; CONTROL refuses them.

## 11. Corrections to earlier documents

The first handover page (December 2026) said several things the independent review found wrong or overstated.
The current page ("Robot arm tuning handover") and this file are corrected; the review page in `review/` and
its README may still carry the earlier wording.

- "The firmware never set the integral limits, so they are 0" was true only for the velocity loop (section 3,
  item 2). The conclusion (effectively no integral action) holds.
- It described the commented-out cascade as "what the firmware runs" at `b876479`.
- "The arm never ran the controller that was tuned" is true only for the March MATLAB gains; earlier
  closed-loop versions ran.
- "Nothing changes for the arm until a mode is chosen" was wrong: LEGACY, then the default, moved the motor.
- The headline simulation numbers ("3.8 s → 1.35 s", "69 → 0.2 counts") compared against the P-only behaviour,
  at a cruise speed above the plan's own limits, and are not a fair measure of the new controller.
- The robustness chart's caption said all cases settled within 10 counts while three overshot it by 13 to 15.
- The motor-gain comparison "68 vs 20.7 counts/s per tick" mixed the 400- and 625-tick PWM scales; like for like
  it is 68 vs 32.4 at 400 ticks, and the README model may be from another joint or encoder.
