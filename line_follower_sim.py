"""
Line follower PID simulator
---------------------------
A 2-wheel robot with a 5-sensor IR bar follows a track that has an S-curve
and a 90-degree turn. We run it twice:
    1) P-only control
    2) Tuned PID control
and plot both so the difference is easy to see.

All distances are in metres, time in seconds.
"""

import numpy as np
import matplotlib.pyplot as plt
from scipy.spatial import cKDTree

# ---------------- Robot settings ----------------
LINE_WIDTH = 0.019        # 19 mm tape
SENSOR_SPACING = 0.012    # 12 mm between neighbouring sensors
WHEELBASE = 0.110         # 110 mm between the two wheels
SENSOR_AHEAD = 0.050      # sensor bar sits 50 mm ahead of the wheel axle
SENSOR_SPOT = 0.008       # each IR sensor 'sees' a spot about 8 mm wide
BASE_SPEED = 0.50         # m/s, both wheels at this speed when going straight
MAX_SPEED = 1.02          # m/s, no-load speed of a 300 RPM motor with 65 mm wheels
MOTOR_LAG = 0.05          # s, motors do not change speed instantly
DT = 0.005                # s, the control loop runs at 200 Hz

# Position number of each sensor (S1..S5). Negative = left, positive = right.
SENSOR_INDEX = np.array([-2, -1, 0, 1, 2])


# ---------------- Track ----------------
def build_track():
    """Return the track centre line as an array of (x, y) points, 1 mm apart."""
    radius = 0.04  # corner radius of the 90 degree turn

    # 1) straight, 0.40 m
    x1 = np.arange(0.0, 0.40, 0.001)
    y1 = np.zeros_like(x1)

    # 2) S-curve, 0.80 m long (goes up, then down, and ends heading straight)
    u = np.arange(0.0, 1.0, 0.00125)
    x2 = 0.40 + 0.80 * u
    y2 = 0.12 * np.sin(2 * np.pi * u) * np.sin(np.pi * u)

    # 3) straight, 0.30 m
    x3 = np.arange(1.20, 1.50, 0.001)
    y3 = np.zeros_like(x3)

    # 4) 90 degree left turn
    theta = np.linspace(-np.pi / 2, 0.0, 60)
    x4 = 1.50 + radius * np.cos(theta)
    y4 = radius + radius * np.sin(theta)

    # 5) straight up, 0.50 m
    y5 = np.arange(radius, radius + 0.50, 0.001)
    x5 = np.full_like(y5, 1.50 + radius)

    x = np.concatenate([x1, x2, x3, x4, x5])
    y = np.concatenate([y1, y2, y3, y4, y5])
    return np.column_stack([x, y])


TRACK = build_track()
TREE = cKDTree(TRACK)  # lets us quickly ask "how far is this point from the line?"


# ---------------- Sensors ----------------
def read_sensors(x, y, heading):
    """Return 5 readings between 0 and 1.

    1.0 = sensor fully over the black line, 0.0 = fully over white floor,
    in-between = sensor partly over the edge of the line.
    """
    # centre of the sensor bar, in front of the wheels
    cx = x + SENSOR_AHEAD * np.cos(heading)
    cy = y + SENSOR_AHEAD * np.sin(heading)
    # unit vector pointing to the robot's RIGHT
    rx, ry = np.sin(heading), -np.cos(heading)
    sx = cx + SENSOR_INDEX * SENSOR_SPACING * rx
    sy = cy + SENSOR_INDEX * SENSOR_SPACING * ry
    dist, _ = TREE.query(np.column_stack([sx, sy]))
    # how much of the sensor's spot overlaps the line (0 to 1)
    overlap = (LINE_WIDTH / 2 + SENSOR_SPOT / 2 - dist) / SENSOR_SPOT
    return np.clip(overlap, 0.0, 1.0)


def weighted_position(readings, last_error):
    """Weighted average of sensor positions. Falls back to the last error if lost."""
    total = readings.sum()
    if total < 0.05:
        # line lost: keep turning the way the line was last seen
        return np.sign(last_error) * 2.5 if last_error != 0 else 0.0
    return float((SENSOR_INDEX * readings).sum() / total)


# ---------------- One full run ----------------
def run(kp, ki=0.0, kd=0.0, max_time=20.0):
    """Simulate the robot with the given PID gains. Returns a dict of results."""
    x, y, heading = 0.0, 0.010, 0.0   # start 10 mm off the line, pointing along it
    v_left = v_right = BASE_SPEED

    error = prev_error = last_seen = 0.0
    integral = 0.0

    xs, ys, errors, times, cross_track = [], [], [], [], []
    lost_time = 0.0
    finished = False

    steps = int(max_time / DT)
    for step in range(steps):
        t = step * DT

        # 1) sense
        readings = read_sensors(x, y, heading)
        error = weighted_position(readings, last_seen)
        if readings.sum() >= 0.05:
            last_seen = error
            lost_time = 0.0
        else:
            lost_time += DT

        # 2) PID: positive error = line is on the right, so steer right
        integral += error * DT
        derivative = error - prev_error          # "error now - error before"
        correction = kp * error + ki * integral + kd * derivative
        prev_error = error

        # 3) wheel commands (left faster than right = turn right)
        left_cmd = np.clip(BASE_SPEED + correction, 0.0, MAX_SPEED)
        right_cmd = np.clip(BASE_SPEED - correction, 0.0, MAX_SPEED)

        # 4) motors respond with a delay
        v_left += (left_cmd - v_left) * DT / MOTOR_LAG
        v_right += (right_cmd - v_right) * DT / MOTOR_LAG

        # 5) move the robot (differential drive maths)
        v = (v_left + v_right) / 2
        omega = (v_right - v_left) / WHEELBASE   # positive = turning left
        x += v * np.cos(heading) * DT
        y += v * np.sin(heading) * DT
        heading += omega * DT

        # how far the robot's centre is from the line centre, in mm
        dist_axle, nearest = TREE.query([x, y])

        xs.append(x)
        ys.append(y)
        errors.append(error)
        cross_track.append(dist_axle * 1000)
        times.append(t)

        # stop if finished (reached the end of the track) or lost for too long
        if nearest > len(TRACK) - 30:
            finished = True
            break
        if lost_time > 0.5:
            break

    return {
        "x": np.array(xs), "y": np.array(ys),
        "error": np.array(errors), "t": np.array(times),
        "cross_track": np.array(cross_track),
        "finished": finished,
        "time": times[-1],
    }


# ---------------- Plots ----------------
def make_plots(p_only, pid, p_label, pid_label):
    """One figure with 3 panels: robot path, sensor error, cross-track error."""
    red, blue = "tab:red", "tab:blue"
    fig = plt.figure(figsize=(12, 8))
    grid = fig.add_gridspec(2, 2, height_ratios=[1.2, 1])

    # Panel 1: where the robot actually drove
    ax = fig.add_subplot(grid[0, :])
    ax.plot(TRACK[:, 0], TRACK[:, 1], color="black", lw=9, alpha=0.3,
            solid_capstyle="round", label=f"{LINE_WIDTH * 1000:.0f} mm black track")
    ax.plot(p_only["x"], p_only["y"], color=red, lw=1.6, ls="--", label=p_label)
    ax.plot(pid["x"], pid["y"], color=blue, lw=1.6, label=pid_label)
    ax.annotate("S-curve", xy=(0.64, 0.09), xytext=(0.45, 0.30),
                arrowprops=dict(arrowstyle="-", color="black"),
                fontsize=9, fontweight="bold")
    ax.annotate("Sharp 90\u00b0 turn", xy=(1.54, 0.04), xytext=(1.22, 0.30),
                arrowprops=dict(arrowstyle="-", color="black"),
                fontsize=9, fontweight="bold")
    ax.set_aspect("equal")
    ax.set_xlabel("X position (m)")
    ax.set_ylabel("Y position (m)")
    ax.set_title("2-wheel robot path tracking: P-only vs tuned PID", fontweight="bold")
    ax.legend(loc="upper left", fontsize=8)
    ax.grid(alpha=0.3)

    # Panel 2: what the sensors see (the wobble shows up here)
    ax2 = fig.add_subplot(grid[1, 0])
    ax2.plot(p_only["t"], p_only["error"], color=red, label="P-only")
    ax2.plot(pid["t"], pid["error"], color=blue, label="Tuned PID")
    ax2.axhline(0, color="black", lw=0.8)
    ax2.set_title("Weighted 5-IR sensor error vs time", fontweight="bold", fontsize=10)
    ax2.set_xlabel("Time (s)")
    ax2.set_ylabel("Sensor error (-2 to +2)")
    ax2.legend(fontsize=8)
    ax2.grid(alpha=0.3)

    # Panel 3: how far the robot really is from the line, in mm
    ax3 = fig.add_subplot(grid[1, 1])
    ax3.plot(p_only["t"], p_only["cross_track"], color=red, label="P-only")
    ax3.plot(pid["t"], pid["cross_track"], color=blue, label="Tuned PID")
    ax3.set_title("Cross-track error vs time", fontweight="bold", fontsize=10)
    ax3.set_xlabel("Time (s)")
    ax3.set_ylabel("Distance from line centre (mm)")
    ax3.legend(fontsize=8)
    ax3.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig("plot_pid_comparison.png", dpi=200)


def main():
    p_gains = dict(kp=0.25, kd=0.0)
    pid_gains = dict(kp=0.25, kd=3.0)

    p_only = run(**p_gains)
    pid = run(**pid_gains)

    for name, r in (("P-only", p_only), ("PID", pid)):
        print(f"{name:7s} finished={r['finished']}  time={r['time']:.2f}s  "
              f"mean |error|={np.abs(r['error']).mean():.2f}  "
              f"max |error|={np.abs(r['error']).max():.2f}  "
              f"max cross-track={r['cross_track'].max():.1f} mm")

    make_plots(p_only, pid,
               f"P-only (Kp={p_gains['kp']}, Kd=0)",
               f"Tuned PID (Kp={pid_gains['kp']}, Kd={pid_gains['kd']})")
    plt.show()


if __name__ == "__main__":
    main()
