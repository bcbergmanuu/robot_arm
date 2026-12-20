# Controller review

`index.html` is a review of the position/velocity controller and the README figures
(open it in a browser; it needs the `fig/` folder next to it). In short:

- No loop has a working integral: pid_ctrl 0.1.1 clamps the integral to `[min_integral, max_integral]`,
  and the velocity loop leaves both at 0, so the PI acts as a P controller.
- `innerouter_ratio` evaluates to 0, so the position loop runs on every velocity tick.
- Units, loop timing, PWM scale (400 -> 625 ticks) and the motor gain changed after the gains were computed.
- The current loop can't be stable with the TB9051FTG/ADS1015 reading (no sign, reads about duty x current,
  clips near 35-40 % duty, kp 100 is ~1,500x too high). Use the reading as an over-current trip instead.
- No log in the repo identifies the free-running motor; measure each axis again before tuning.

The replacement position -> velocity -> PWM controller from the review is now part of the firmware:

- `main/joint_ctrl.h`, `main/joint_ctrl.c`: the controller. Compiled on a PC against pid_ctrl 0.1.1 and run in
  closed loop against a simulated motor, it matches the simulation to within 0.7 counts.
- `main/joint_modes.c`: runs it from a 1 kHz esp_timer (`JOINT_MODE_CONTROL` in `main/joint_config.h`).
  It replaces the earlier `wiring_example.c`.

The gains are computed from the plant model in `main/joint_config.h`. The model there is a placeholder fitted to
`output.txt`, whose time column is synthetic: measure each axis with `JOINT_MODE_IDENTIFY` and
`tools/fit_plant.py` first. [TUNING.md](../TUNING.md) has the step-by-step plan.
