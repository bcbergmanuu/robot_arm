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

`controller/` holds a replacement position -> velocity -> PWM controller:

- `joint_ctrl.h`, `joint_ctrl.c`: compiled on a PC against pid_ctrl 0.1.1 and run in closed loop against
  a simulated motor; matches the simulation to within 0.7 counts.
- `wiring_example.c`: how to call it from a 1 kHz esp_timer. Only syntax-checked, not built with ESP-IDF.

The starting gains (velocity kp 0.040, ki 3.86/s; position kp 20/s; feed-forward) come from a model fitted
to `output.txt`, which has a synthetic time column. Treat them as a starting point and recompute them from
your own K and tau. Nothing outside `review/` was changed, and the firmware build is unaffected.
