# Robot katana refurbish project

## Global specs

- 6 axis with 6 pid controlled dc motors
- quadrature encoder on each motor (64, 128 or 360 lines per revolution, see the table)
- esp32s3 for each axis
- custom motor [controller](https://github.com/bcbergmanuu/dc-motor-driver) PCB

## The robot

[<img src="assets/robot.jpg" alt="drawing" width="500"/>](assets/robot.jpg)

## Axis specifications:

|Axis   |Motor |  | Gear |  | Encoder
|---|---|---|---|---|---|
|Hip | [<img src="assets/motor-hip.jpg" width="50" />](assets/motor-hip.jpg) | [faulhaber 2657cr 24v](https://www.faulhaber.com/en/products/series/2657cr/) | | strainwave 100x | IE2-128CPR |
|Shoulder | [<img src="assets/shoulder-motor.jpg" width="50" />](assets/shoulder-motor.jpg) | [faulhaber 2657cr 12v](https://www.faulhaber.com/en/products/series/2657cr/) |[<img src="assets/shoulder-gear.jpg" width="50" />](assets/shoulder-gear.jpg) | [3.7x](https://www.faulhaber.com/en/products/series/261r/#1566) * strainwave 100x; | IE2-64CPR |
|Elbow  |[<img src="assets/motor-ellbow.jpg" width="50" />](assets/motor-ellbow.jpg) | [faulhaber 2642cr 12v](https://www.faulhaber.com/en/products/series/2642cr/) | [<img src="assets/gear-ellbow2.jpg" width="50" />](assets/gear-ellbow2.jpg) | [3.7x](https://www.faulhaber.com/en/products/series/261r/#1566) * strainwave 100x;  | [360CPR](https://docs.broadcom.com/docs/AS22-Kit-Encoder-DS102) |
|Wrist bend |   |   |   |   |
|Wrist rotate |   |[faulhaber 2224sr 12v](https://www.faulhaber.com/en/products/series/2224sr/#37029) |   | strainwave 100x | 128CPR |
|Fingers   | [<img src="assets/wrist-rotate.jpg" width="50" />](assets/wrist-rotate.jpg) | [faulhaber 2224sr 12v](https://www.faulhaber.com/en/products/series/2224sr/#37029) |   |strainwave 100x  | IE2-128cpr |


## Interesting parts
![strain wave flange 202 teeth](assets/strainwave-100.jpg)

## Firmware modes and tuning

`JOINT_MODE` in [main/joint_config.h](main/joint_config.h) selects what the firmware does after reset.
All tuning settings are in that file.

Every mode that moves the motor waits after each reset until you arm it: type `g` in the serial monitor
or hold the BOOT button for 1 second.

|Mode |What it does |
|---|---|
|`JOINT_MODE_IDLE` (default) |Motor off. Prints the encoder count, to check the encoder by turning the joint by hand |
|`JOINT_MODE_LEGACY` |The original experiment: open-loop 35% PWM pulses, log printed after 700 samples. No safety trips. The velocity column is now in counts/s (it was counts/µs) |
|`JOINT_MODE_IDENTIFY` |Open-loop PWM steps at 1 kHz. [tools/fit_plant.py](tools/fit_plant.py) fits the motor model to the log and prints the settings to paste |
|`JOINT_MODE_CONTROL` |Closed loop: trapezoidal move, position P, velocity PI with feed-forward, safety trips. [tools/plot_moves.py](tools/plot_moves.py) plots each move |

[TUNING.md](TUNING.md) is the step-by-step tuning plan. [tools/host_sim](tools/host_sim) runs the same
sequence code on a PC against a simulated motor, to try settings before flashing; `make test` there runs
the unit tests.

[docs/HANDOVER.md](docs/HANDOVER.md) records the controller review, what was fixed and how it was verified, and
what is still open. [CLAUDE.md](CLAUDE.md) is the orientation for working on the code with Claude Code.

## PID calculations

The MATLAB script below, `tfest_fit.py` and `PythonTfest.ipynb` were used for the original cascade.
For the new modes, use `tools/fit_plant.py` (see TUNING.md).

script:
```
load("motor_data_c.mat")

data_obj = iddata(motor_c(:,2), motor_c(:,1), 0.001);

h = tfest(data_obj, 2, 1);

compare(h, data_obj)

%j = h * 1000;

s = tf('s');

hd = c2d(h, 0.001);
```

![transfer function estimation](assets/simulation_motor_response_2.png "tf estimation")
![schematic](assets/simulink_schematic.png "simulink")
![simulation](assets/PID_simulation.png "simulation")