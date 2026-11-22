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
