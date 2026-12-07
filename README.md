# line-follower-pid-simulator

A Python simulation of a 2-wheel line-following robot with a 5-sensor IR bar.
It follows a track with an S-curve and a 90° turn, and compares P-only
control against tuned PID control.

## How to run
pip3 install numpy matplotlib scipy
python3 line_follower_sim.py

The script prints a summary and saves the plot as plot_pid_comparison.png.

## Robot settings
- Line width: 19 mm
- Sensor spacing: 12 mm (5 sensors)
- Wheelbase: 110 mm
- Sensor bar: 50 mm ahead of the wheel axle
- Base speed: 0.5 m/s

## Result
Both runs use Kp = 0.25. P-only (Kd = 0) wobbles and swings wide at the
90° turn. Adding D (Kd = 3) keeps the path smooth and reduces the peak
distance from the line at the turn from about 18 mm to about 8 mm.

## Firmware (Arduino Nano)

The `firmware` folder has two Arduino sketches, each in its own folder as the Arduino IDE requires:

- `firmware/line_follower/line_follower.ino`: the line-following firmware for the Nano. It has a 4 s calibration, a fixed 5 ms loop using `micros()`, PID with anti-windup and a filtered D term, adaptive speed, and a line-lost safety stop.
- `firmware/sensor_check/sensor_check.ino`: prints the five raw sensor readings to the Serial Monitor (115200 baud). Run it before the main firmware to check that black reads higher than white.

The simulator here uses the Round 1 values (12 mm sensor spacing, Kp 0.25, Kd 3). The real sensor array has 8 mm pitch, so the firmware uses gains re-tuned at 8 mm (Kp 0.30, Kd 2.0).

All gains, speeds and the line-lost timeout are starting values and must be retuned on the real robot.
