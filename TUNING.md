# Tuning a joint, step by step

This plan tunes one joint at a time. First the firmware measures the motor (identification), then a
script fits a model to that measurement and computes the controller gains from it. Last, you raise the
gains in small steps on the real arm, checking a printed summary after every run.

Every setting is in [main/joint_config.h](main/joint_config.h). Each joint has its own ESP32, so each
joint gets its own copy of these values.

> **This firmware has not run on a real arm yet.** It was written and reviewed with an AI assistant and
> tested only in a PC simulator. For the first runs: use a bench supply with its current limit set low
> (just enough to move the joint), keep a hand on the motor supply switch, and start with the hip.

## Before you start

### What you need

- ESP-IDF v6.1, as before: `idf.py build`, `idf.py -p <port> flash monitor`.
- Python 3 with numpy, scipy and matplotlib for the two scripts in `tools/`:
  `pip install numpy scipy matplotlib`. Use your normal Python for these, not the ESP-IDF environment.
- Optional: `make` and a C compiler, for the PC simulator and the unit tests in `tools/host_sim` (step 4).
  On Windows, `zig cc` works as the compiler (`pip install ziglang`, then `CC="python -m ziglang cc"`).

### Saving the output of a run

The scripts read the serial output saved to a file. The ESP-IDF monitor can save it:

1. `idf.py -p <port> flash monitor`. The board resets and waits: **nothing moves until you arm it**.
2. Press **Ctrl+T, then Ctrl+L**. The monitor prints `Logging is enabled into file log.robot-arm-esp61.<date>.txt`.
3. Type **g** in the monitor (or hold the board's BOOT button for 1 second) to arm. The countdown starts.
4. When the run has finished printing, press **Ctrl+T, Ctrl+L** again to close the file, and **Ctrl+]** to quit.
5. Rename the file so you can find it again, for example `hip_ident1.txt` or `hip_wc80.txt`.

To run again, reset the board (Ctrl+T, then Ctrl+R) and arm it again.

Boot messages and other log lines in the file don't matter: the scripts only read the marked blocks.

### Safety, on every run

- **The default mode, `JOINT_MODE_IDLE`, never moves the motor.** It prints the encoder count whenever
  it changes: turn the joint by hand to check that the encoder works.
- **The other modes wait to be armed after every reset** (flashing, the monitor connecting, a brownout, a
  crash): type **g** in the monitor or hold the BOOT button for 1 second (`JOINT_ARM_GPIO`). Press the
  button after the prompt appears: a button that reads pressed since reset is ignored. Then they
  count down for 5 seconds (`JOINT_START_DELAY_S`). If the last reset was a brownout, a crash or a
  watchdog, the log says so in red: find the cause before arming again.
- **To stop the motor at any time, switch the motor supply off.** The ESP32 can stay powered.
- Arm with the joint in the middle of its free range, and nothing in its way. The travel limit counts
  from where the joint is when you arm it.
- `JOINT_MODE_LEGACY` (the original experiment) has **no** safety trips and always turns in reverse.
- Any trip switches the PWM off and keeps it off until the next reset. The log says which check tripped
  (see *Troubleshooting*). These checks run in both new modes:

  | Trip | Fires when | Setting |
  |---|---|---|
  | travel | the joint is more than this far from where it was armed | `JOINT_TRAVEL_LIMIT` |
  | following | reference and position are more than this far apart (closed loop only) | `JOINT_FOLLOW_MAX` |
  | overcurrent | the current reading stays at or above the trip level for a while | `JOINT_ADC_TRIP`, `JOINT_ADC_TRIP_MS` |
  | adc_stale | the current reading stops updating | `JOINT_ADC_STALE_MS` |
  | saturated | the PWM sits at its limit for 200 ms, or more than 20% of the time for longer (closed loop only) | `JOINT_SAT_TRIP_MS` |
  | reversed | half PWM or more makes the joint run fast the other way (closed loop only) | `JOINT_REVERSED_PWM_PCT`, `JOINT_REVERSED_MS` |
  | stalled | half PWM or more for 50 ms and the joint hardly moves (closed loop only) | `JOINT_STALL_PWM_PCT`, `JOINT_STALL_MS` |

  The current sensor reads roughly *duty × current* and clips above about a third of full PWM, so
  `overcurrent` only catches a stall at high PWM. Below that, nothing but the supply's current limit
  protects a blocked joint during the identification pulses.

### Units: encoder counts

The firmware works in encoder counts on the motor shaft: 4 counts per encoder line. Through the gears
that is a different angle on every joint:

| Joint | Encoder lines | Gear ratio | Counts per motor turn | Counts per degree at the joint | 6000 counts is |
|---|---|---|---|---|---|
| Hip | 128 | 100 | 512 | 142 | 42° |
| Shoulder | 64 | 3.7 × 100 | 256 | 263 | 23° |
| Elbow | 360 | 3.7 × 100 | 1440 | 1480 | 4° |
| Wrist rotate, fingers | 128 | 100 | 512 | 142 | 42° |

Counts per degree = 4 × lines × gear ratio / 360. The wrist bend isn't in the README table yet: work it
out the same way. The defaults in `joint_config.h` (travel limit 6000, move distance 2000) suit the hip
and the wrist.

## Step 1: Set the limits for this joint

In `main/joint_config.h`:

1. Look at how far the joint can move from its start position, in both directions. Set
   `JOINT_TRAVEL_LIMIT` to less than that, in counts. Example: the hip can move 30° each way, so
   20° × 142 = 2840 counts.
2. Leave `JOINT_FOLLOW_MAX` at 1000 for now. Step 9 tightens it.
3. If the ADS1015 current sensor isn't fitted, set `JOINT_ADC_STALE_MS` and `JOINT_ADC_TRIP` to 0.
   Without it, nothing catches a stall in the identification run, so stay at the supply switch.

## Step 2: Measure the motor (identification)

1. Set `#define JOINT_MODE           JOINT_MODE_IDENTIFY`.
2. Build, flash, arm and save the output (see above).

What happens: after arming and the countdown the motor stays off for 0.3 s. Then come six PWM pulses of 150 ms
each: 20%, 40% and 60% of full PWM, each first forward and then backward, with 150 ms off between
pulses. That takes about 2 seconds. Then the motor switches off and the log prints for about 5 seconds,
ending with `#IDENT_END,samples=2101,status=ok`.

How far does the joint move? About *pulse size × top speed × 0.15 s* per pulse. The pulses alternate,
so the joint goes out and back. If you don't know the top speed, make the first run a short one with
only the smallest pulses:

```c
#define JOINT_IDENT_STEPS_PCT { 20, -20 }
```

`fit_plant.py` reports how far the joint moved (`the joint moved up to ... counts`). The full run
(up to 60%) moves about 3 times as far. If that doesn't fit inside the travel limit, shorten
`JOINT_IDENT_ON_MS` (but keep it above 5 time constants; the script tells you), or leave out the 60%
pulses. Then put the full list back and run again.

If the run stops with `status=travel`, the pulses moved the joint too far: shorten them as above.

On the shoulder and elbow, start in a pose where gravity hardly loads the joint (see step 10).

## Step 3: Fit the model

```
python tools/fit_plant.py hip_ident1.txt
```

It prints a table with one row per pulse, notes, and the lines to paste. It also writes
`hip_ident1_fit.png`. Check:

- **The plot**: in every panel the blue model line should lie on the grey measured points (top row:
  position, bottom row: speed). The last panel shows steady speed against PWM: the points should lie
  close to the line.
- **`K_step` in the table**: about the same for every pulse (the script notes it if they differ by
  more than 15%). If they differ a lot, the motor isn't linear over that range. Tune with the pulse
  sizes you will use in practice.
- **`fit rms`**: a few counts at most.
- **`ENCODER SIGN`**: if the script reports it, the encoder counts down when the motor runs forward.
  The closed loop must not run like that. Paste the `JOINT_ENCODER_SIGN` line it prints, and repeat
  step 2 to confirm the message is gone.
- **Pulses that stood still** are left out of the fit (`the joint moved only ... counts`). That is normal
  for the 20% pulses on a joint with a lot of friction. If no pulse moved, the script stops and lists
  what to check.

Paste the printed lines into `main/joint_config.h`, replacing the ones there:

```c
#define JOINT_PLANT_MEASURED 1
#define JOINT_PLANT_K        ...
#define JOINT_PLANT_TAU      ...
#define JOINT_PLANT_DEADTIME ...
#define JOINT_U_FRICTION     ...
```

Note the **top speed** it prints (counts/s at full PWM) and the gain table: steps 5 to 8 use them.
Write the values down for this joint. `JOINT_MODE_CONTROL` refuses to build until `JOINT_PLANT_MEASURED`
is 1, so the placeholder model can't be used by mistake.

## Step 4 (optional): Try the settings on the PC

`tools/host_sim` runs the firmware's own sequence code on a PC against a simulated motor, and prints
what the ESP32 would print. `make test` runs the unit tests of the same code.

```
cd tools/host_sim
make
make test
./host_sim control --fric=<your JOINT_U_FRICTION> --noise=2 > sim.txt
python ../plot_moves.py sim.txt
```

The simulated motor starts from the model in `joint_config.h`. Options change the motor or the controller
separately, for example `--wc=120` to preview a higher bandwidth, or `--K=` and `--tau=` to see what a
wrong model does. The top of `host_sim.c` lists all options.

## Step 5: First closed-loop run

1. In `main/joint_config.h`:
   - `#define JOINT_MODE           JOINT_MODE_CONTROL`
   - `JOINT_WC` 40 and `JOINT_KP_POS` 10 (the defaults).
   - `JOINT_MOVE_VMAX` at most a quarter of the top speed from step 3. The default 3000 counts/s is fine
     unless the top speed is below 12000.
   - `JOINT_MOVE_DIST` comfortably inside `JOINT_TRAVEL_LIMIT` (the build stops if it isn't inside).
2. Build, flash, arm and save the output.

Read the lines printed before arming: the gains, the estimated phase margin, the speed as a
percentage of the top speed, and any warnings.

What happens: after arming and the countdown, the joint holds its position for 0.5 s. Then it moves out by
`JOINT_MOVE_DIST` and back, three times. After each move it prints the log of that move and a
summary line, and holds position meanwhile. At the end it prints `all 6 moves done; holding position`
and keeps holding until reset.

The summary line after each move, here from the PC simulator:

```
#MOVE_SUMMARY,n=1,max_follow=5,overshoot=0,settle_ms=0,settled=1,final_err=0,max_u=200,sat_ms=0,rest_u=12,max_adc=259,status=ok
```

| Field | Meaning |
|---|---|
| `max_follow` | largest distance between reference and position during the move [counts] |
| `overshoot` | how far the joint went past the target after the move [counts] |
| `settle_ms` | how long after the move until it stayed within `JOINT_SETTLE_BAND` of the target |
| `settled`, `final_err` | 1 if it ends within the band; position minus target at the end of the log [counts] |
| `max_u` | largest PWM [ticks, full scale 624] |
| `sat_ms` | time at full PWM. Should be 0: at full PWM the controller has nothing left to correct with |
| `rest_u` | PWM needed to hold the target (a load, such as gravity, shows up here) |
| `max_adc` | highest current reading |
| `status` | `ok`, or the trip |

Plot it:

```
python tools/plot_moves.py hip_wc40.txt
```

This prints a table of all moves and plots one move to `hip_wc40_move1.png` (`--move 3` for another).
The plot shows position, following error, speed, PWM and current against time.

**This run passes when** all 6 moves show `status=ok`, `sat_ms=0`, `settled=1` and an overshoot within
`JOINT_SETTLE_BAND`. If not, see *Troubleshooting* before going on.

## Step 6: Raise the velocity bandwidth (`JOINT_WC`)

Run the same moves with `JOINT_WC` at 80, then 120, then 160, saving each run (`hip_wc80.txt`, ...).
`fit_plant.py` printed the phase margin of each value: stay above 50°. Compare the runs in one plot:

```
python tools/plot_moves.py hip_wc40.txt hip_wc80.txt hip_wc120.txt
```

Keep a higher `JOINT_WC` only when all of these hold:

- every move `status=ok` and `sat_ms=0`;
- `max_follow` the same or smaller than before;
- `overshoot` no larger than before;
- the PWM trace in the plot no noisier, and no new buzz or whine, moving or at rest.

At the first value that fails one of them, go back to the previous value. A noisy PWM trace at a high
`JOINT_WC` comes from the encoder's whole counts. The last column of the `fit_plant.py` table shows how big
those PWM jumps are.

## Step 7: Raise the position gain (`JOINT_KP_POS`)

With the `JOINT_WC` from step 6, raise `JOINT_KP_POS` in two or three runs, up to `JOINT_WC / 4`. For
`JOINT_WC` 120, try 15, 22 and 30. A higher position gain pulls the joint onto the target faster: smaller
`max_follow`, `final_err` and `settle_ms`. Too high, and it overshoots. Keep the highest value without
overshoot. The firmware warns above `JOINT_WC / 4`.

## Step 8: Faster moves

Now raise `JOINT_MOVE_VMAX` towards 60% of the top speed, and `JOINT_MOVE_AMAX` (for example ×2 per
run). Above 60%, the PWM left over for correcting errors gets small. Per run, check:

- `sat_ms` stays 0. If it doesn't, lower `JOINT_MOVE_AMAX` first.
- `max_u` stays below about 500 of 624 ticks.
- `max_follow` and `max_adc` stay reasonable.

Before the countdown the firmware warns when the feed-forward alone needs more than 80% of full PWM.

## Step 9: Tighten the trips

With the final settings:

- `JOINT_FOLLOW_MAX`: 5 to 10 times the largest `max_follow` you have seen, and at least 50 counts.
  A trip then comes much sooner when something goes wrong.
- `JOINT_TRAVEL_LIMIT`: the real free range of the joint from its start position.

Run once more and check that nothing trips.

## Step 10: Write it down, next joint

Write down for this joint: K, tau, dead time, friction, encoder sign, `JOINT_WC`, `JOINT_KP_POS`, vmax,
amax and the trip settings. Then start again at step 1 for the next joint.

For the shoulder and elbow, gravity adds a load that depends on the pose. The identification measures it
as `Constant load`, and the integrator in the velocity loop holds it during moves. Identify and tune in
a pose where the load is small, then do one run in the worst pose (the arm horizontal) and check
`rest_u`, `max_follow` and `sat_ms` there. If holding there needs half PWM or more (`rest_u` 312 or
above), the `stalled` trip fires while the joint holds still: raise `JOINT_STALL_PWM_PCT` above
`rest_u` / 624 × 100.

## Troubleshooting

### Trips

| Reason | Meaning | What to do |
|---|---|---|
| `adc_stale` | the current reading stopped updating, or never started | Check the ADS1015 wiring (SDA GPIO 5, SCL GPIO 6, ALERT/RDY GPIO 3). The boot log shows an ADS1015 error if it isn't found. Without the sensor, set `JOINT_ADC_STALE_MS` 0 |
| `travel` | the joint went past `JOINT_TRAVEL_LIMIT` from where the run started | Identification: shorten the pulses (step 2). Closed loop: `JOINT_MOVE_DIST` too large, or the joint ran away |
| `following` | reference and position drifted more than `JOINT_FOLLOW_MAX` apart | The move is faster than the motor can follow (lower vmax or amax), the model is off (identify again), or the joint is blocked |
| `overcurrent` | the current reading stayed at or above `JOINT_ADC_TRIP` for `JOINT_ADC_TRIP_MS` | The joint is blocked or at an end stop, or the acceleration is too high. (It only fires at high PWM; see *Safety*) |
| `saturated` | the PWM sat at its limit too long | Usually an unstable loop (oscillation, buzzing): go back to the last `JOINT_WC` and `JOINT_KP_POS` that passed. Otherwise the move asks too much: lower `JOINT_MOVE_AMAX` or `JOINT_MOVE_VMAX` |
| `reversed` | half PWM or more, and the joint ran fast the other way | `JOINT_ENCODER_SIGN` is wrong, or the motor wires were swapped after the identification. Run step 2 again |
| `stalled` | half PWM or more for 50 ms, and the joint hardly moved | The motor supply is off, the motor or encoder is unplugged, the joint is blocked, or it needs that much PWM just to hold against gravity (step 10). The `adc=` value in the `#FAULT` line helps: near 0 means no motor current (supply or motor), high means blocked, in between means the motor turns but the encoder doesn't count |

The `#FAULT` line gives the time, position, reference and current reading at the trip. `plot_moves.py`
plots the move that tripped.

### Other symptoms

- **Buzzes at rest, position toggling between two neighbouring counts**: every count change makes the PWM
  jump (the last column of the `fit_plant.py` table). Lower `JOINT_WC`, or raise `JOINT_VEL_TF` a little.
- **Hunts at rest, the position wandering a few counts away and back**: friction makes the joint stick
  until the integrator has built up enough PWM, and then it jumps past the target. Lower `JOINT_KP_POS`,
  then `JOINT_WC`.
- **Noisy PWM while moving**: lower `JOINT_WC`, or raise `JOINT_VEL_TF` a little (0.003). That smooths the
  speed but costs phase margin.
- **Lags or leads all along the move**: the model's K is off, so the feed-forward pushes too little or too
  much. Identify again.
- **Large error right at the start of each move**: friction. Raise `JOINT_U_FRICTION` a little
  (it only acts while the reference moves).
- **Overshoot at the end of a move**: lower `JOINT_KP_POS`. Also check that `JOINT_U_FRICTION` isn't
  larger than the fitted value.
- **`truncated=1`** after a move: the log ran out of space. Set `JOINT_LOG_EVERY` to 2, or shorten the move.
- **`fit_plant.py` notes that a pulse did not start from rest**: the joint was still coasting (raise
  `JOINT_IDENT_OFF_MS`), or a load moved it while the PWM was off (identify in a balanced pose).
