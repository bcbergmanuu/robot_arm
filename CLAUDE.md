# CLAUDE.md

Guidance for Claude Code (and people) working in this repository. The full history of the review, what was
fixed, how it was verified and what is still open is in [docs/HANDOVER.md](docs/HANDOVER.md): read it before
changing the control or safety code.

## What this is

Firmware for one joint of a refurbished 6-axis robot arm (Katana). Each joint has its own ESP32-S3 driving a
Faulhaber DC motor through a TB9051FTG driver on a custom PCB, with a quadrature encoder on the motor shaft and
an ADS1015 reading the driver's current output. ESP-IDF v6.1, C. The same firmware runs on every joint; the
per-joint values live in `main/joint_config.h`.

**Nothing in the closed-loop modes has run on the real arm yet.** It is tested with unit tests and a PC
simulator only. Treat every change to the motor, trip or arming code as safety-critical.

## Commands

```sh
# Firmware (ESP-IDF v6.1 environment: export.ps1 / export.sh first)
idf.py build
idf.py -p <port> flash monitor        # nothing moves until armed: type g, or hold BOOT 1 s

# Unit tests and simulator for the portable control code (any C11 compiler; on Windows: CC="python -m ziglang cc")
cd tools/host_sim
make test                             # unit tests: test_joint.c against main/joint_seq.c + main/joint_ctrl.c
make && ./host_sim ident > id.txt     # simulated identification run
./host_sim control --wc=120 > c.txt   # simulated closed-loop run; options listed at the top of host_sim.c

# Emulator (ESP-IDF env + `python $IDF_PATH/tools/idf_tools.py install qemu-xtensa`): no motor, encoder or ADS1015
python tools/qemu_run.py build 20 "2:g"   # boot in QEMU, type g at 2 s, print 20 s of output

# Analysis (Python 3 with numpy, scipy, matplotlib)
python tools/fit_plant.py id.txt      # fits K, tau, dead time, friction; prints the lines for joint_config.h
python tools/plot_moves.py c.txt      # table of moves + plot; several files overlay
```

Before committing a change to `main/joint_seq.c` or `main/joint_ctrl.c`: `make test` must pass, and
`idf.py build` must pass with no warnings in all four modes (CONTROL needs `JOINT_PLANT_MEASURED 1` to build).

## Layout

| Path | What it is |
|---|---|
| `main/joint_config.h` | **Every per-joint setting**: mode, arming, plant model, gains, test moves, trips. Ends with build-time checks |
| `main/joint_ctrl.c/.h` | The controller: trapezoidal trajectory, position P, velocity PI with feed-forward and anti-windup. Plain C |
| `main/joint_seq.c/.h` | The IDENTIFY and CONTROL sequences, all safety trips, arming logic, log printing. Plain C (no ESP-IDF calls) |
| `main/joint_modes.c/.h` | ESP-IDF glue: 1 kHz esp_timer, arming wait, countdown, printing task, IDLE and LEGACY tasks |
| `main/motor_pid.c/.h` | MCPWM motor + PCNT encoder setup, `motor_apply()`/`motor_trip()`, and the original cascade (LEGACY) |
| `main/ads1015.c/.h` | ADS1015 over I2C at 3300 samples/s, driven by its ALERT/RDY pin; latest reading + timestamp |
| `main/task_handles.c` | Creates the ADC task and the task for the selected mode |
| `main/motion_control.c`, `main/storage.c` | Original motion loop (not started) and NVS storage (reads commented out) |
| `tools/host_sim/` | PC simulator (`host_sim.c`) and unit tests (`test_joint.c`); compiles the real `joint_seq.c`/`joint_ctrl.c` |
| `tools/fit_plant.py`, `tools/plot_moves.py` | Log analysis for IDENTIFY and CONTROL runs |
| `TUNING.md` | Step-by-step tuning procedure for one joint (the reference for anyone at the arm) |
| `review/` | The original controller review page (browser) and its figures |
| `docs/HANDOVER.md` | Findings, fixes, verification, open issues, next steps |

## Architecture in one paragraph

`JOINT_MODE` selects what runs after reset. IDLE (default) never drives the motor. IDENTIFY and CONTROL wait for
arming, count down 5 s, then start a 1 kHz `esp_timer` (dispatched in the esp_timer task) whose callback reads
the encoder count and the latest current reading, calls `joint_ident_tick()` or `joint_run_tick()` (plain C in
`joint_seq.c`), and applies the returned PWM with `motor_apply()`, or `motor_trip()` on a fault. The callback
never logs: it raises event bits, and the mode task prints the log while the joint holds position. The log
buffer is handed over with an atomic flag (`log_busy`). LEGACY runs the original open-loop experiment from the
ADC task once armed.

## Rules that keep it safe

- **Never make a mode drive the motor without arming.** Every reset (flash, monitor connect, brownout, panic)
  must leave the motor off until `joint_arm_update()` returns true.
- **The default `JOINT_MODE` stays `JOINT_MODE_IDLE`.**
- **Trips latch**: once `motor_trip()` is called, `motor_apply()` does nothing until reset. Don't add a path
  that clears it.
- **Nothing in the timer callback may block or log.** Printing happens in the mode task.
- **Keep `joint_seq.c` and `joint_ctrl.c` free of ESP-IDF calls**, so `tools/host_sim` and the unit tests run
  the exact code that ships. New behaviour there gets a test in `tools/host_sim/test_joint.c` first.
- **Units**: positions in encoder counts (4x quadrature, motor shaft), speeds in counts/s, PWM in ticks
  (full scale `JOINT_DUTY_MAX` = 624), times in seconds unless the name ends in `_MS`/`_US`.
- **New settings go in `joint_config.h`**, and into `JOINT_SAFETY_CONFIG` if they are trips, so the firmware
  and the simulator can't diverge.
- **Don't trust the placeholder plant values** (`JOINT_PLANT_K` 20.7, `JOINT_PLANT_TAU` 0.0103). They come
  from a log with a synthetic time column. Real values come from IDENTIFY + `fit_plant.py`.

## Pins

PWM A/B: GPIO 7/8 (MCPWM, 16 kHz, 625 ticks). Encoder A/B: GPIO 1/9 (PCNT, 4x, accumulating, 1 µs glitch
filter). ADS1015: SDA GPIO 5, SCL GPIO 6, ALERT/RDY GPIO 3. Arm button: GPIO 0 (BOOT), active low.
