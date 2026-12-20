# Controller review

`index.html` is the original review of the position/velocity controller and the README figures (open it in a
browser; it needs the `fig/` folder next to it). It was written with Claude and later checked by an independent
review: the corrected findings, what was fixed since and what is still open are in
[docs/HANDOVER.md](../docs/HANDOVER.md). In short:

- At `b876479` the `pid_compute()` calls are commented out; the findings describe the cascade as written.
- Effectively no integral action: pid_ctrl 0.1.1 clamps the error sum to `[min_integral, max_integral]`. The
  velocity loop sets no limits, so its sum stays 0; the position loop's limits are ±1000 but its ki is too small
  to matter; the torque loop has ki 0.
- `innerouter_ratio` evaluates to 0, so the position loop runs on every velocity tick.
- Units, loop timing and PWM scale (400 -> 625 ticks) changed after the gains were computed.
- The current loop can't be stable with the TB9051FTG/ADS1015 reading (no sign, reads about duty x current,
  clips near 35-40 % duty). The reading is now used only as an over-current trip.
- No log in the repo identifies the free-running motor; measure each joint again before tuning.

The replacement controller from the review is now `main/joint_ctrl.c` (it no longer uses pid_ctrl: the PI is
written out so its anti-windup can see the feed-forward), run by `main/joint_modes.c` at 1 kHz in
`JOINT_MODE_CONTROL`. Its gains come from the plant model in `main/joint_config.h`, which must be measured per
joint first (`JOINT_MODE_IDENTIFY` and `tools/fit_plant.py`). [TUNING.md](../TUNING.md) has the procedure.
