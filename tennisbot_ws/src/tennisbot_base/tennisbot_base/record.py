"""Record gyro and wheel speeds during a run, then say what is oscillating. Listens only.

    ros2 run tennisbot_base record            # records 8 s; start a move right after
    ros2 run tennisbot_base record --seconds 12

Saves a CSV in ~/tennisbot_logs/ and prints a summary of the steady part of the run.
"""
import argparse
import csv
from datetime import datetime
import math
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

RAD_S_TO_RPM = 60 / (2 * math.pi)


class Recorder(Node):
    def __init__(self):
        super().__init__('record')
        self.rate = None
        self.rows = []      # time, gyro rad/s, left rpm, right rpm, left V, right V
        self.start = time.monotonic()
        self.create_subscription(Imu, '/imu/data', self.on_imu, 50)
        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)

    def on_imu(self, msg):
        self.rate = msg.angular_velocity.z

    def on_joints(self, msg):
        if self.rate is None or len(msg.velocity) < 2:
            return
        left, right = (v * RAD_S_TO_RPM for v in msg.velocity[:2])
        volts = list(msg.effort[:2]) if len(msg.effort) >= 2 else [math.nan, math.nan]
        self.rows.append((time.monotonic() - self.start, self.rate, left, right, *volts))


def dominant(signal, dt):
    """Return (frequency Hz, rms) of the strongest oscillation in a signal."""
    signal = np.asarray(signal) - np.mean(signal)
    if len(signal) < 16:
        return 0.0, 0.0
    spectrum = np.abs(np.fft.rfft(signal * np.hanning(len(signal))))
    freqs = np.fft.rfftfreq(len(signal), dt)
    spectrum[freqs < 0.3] = 0       # ignore slow drift
    return float(freqs[np.argmax(spectrum)]), float(np.sqrt(np.mean(signal ** 2)))


def summarize(rows):
    data = np.array([row[:4] for row in rows])
    t, gyro, left, right = data.T
    # Steady part of the run, for straight moves and turns alike; skips start and stop.
    activity = np.maximum(np.abs(left + right), np.abs(right - left)) / 2
    cruise = activity > 0.6 * np.max(activity)
    if cruise.sum() < 16:
        print('Not enough steady driving recorded. Start the move sooner or record longer.')
        return
    t, gyro, left, right = t[cruise], gyro[cruise], left[cruise], right[cruise]
    dt = float(np.median(np.diff(t)))
    print(f'Steady part: {t[-1] - t[0]:.1f} s, wheels at about {np.mean(left):.0f} / '
          f'{np.mean(right):.0f} RPM, turning {np.degrees(np.mean(gyro)):+.0f} deg/s '
          f'({1 / dt:.0f} samples/s)\n')

    lines = [
        ('Gyro turn rate', np.degrees(gyro), 'deg/s'),
        ('Wheels together (surge)', (left + right) / 2, 'RPM'),
        ('Wheels against each other (steer)', (right - left) / 2, 'RPM'),
        ('Left wheel alone', left, 'RPM'),
        ('Right wheel alone', right, 'RPM'),
    ]
    results = {}
    for name, signal, unit in lines:
        freq, rms = dominant(signal, dt)
        results[name] = (freq, rms)
        print(f'  {name:36s} {rms:6.2f} {unit} rms, strongest at {freq:4.1f} Hz')

    volts = np.array([row[4:6] for row in rows if len(row) >= 6], dtype=float)
    if volts.size and np.isfinite(volts).all():
        peak = np.max(np.abs(volts), axis=0)
        print(f'  {"Peak motor voltage, left / right":36s} {peak[0]:.2f} / {peak[1]:.2f} V '
              '(cap 3.0 V: at the cap means torque-limited)')

    surge = results['Wheels together (surge)'][1]
    steer_freq, steer = results['Wheels against each other (steer)']
    gyro_freq = results['Gyro turn rate'][0]
    print()
    if steer > 2 * surge and abs(steer_freq - gyro_freq) < 0.5:
        print('Looks like the HEADING loop: the wheels trade speed in step with the gyro.')
    elif surge > 2 * steer:
        print('Looks like the MOTOR SPEED loop: both wheels surge together.')
    else:
        print('Mixed: the wheels hunt individually. Likely the MOTOR SPEED loop '
              '(firmware PI or ramp).')


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--seconds', type=float, default=8.0)
    args = parser.parse_args()
    rclpy.init()
    node = Recorder()
    print(f'Recording for {args.seconds:.0f} s. Start the move now.')
    try:
        while time.monotonic() - node.start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    rows = node.rows
    node.destroy_node()
    rclpy.shutdown()
    if not rows:
        print('Nothing recorded. Is base_node running with the IMU enabled?')
        return

    folder = Path.home() / 'tennisbot_logs'
    folder.mkdir(exist_ok=True)
    path = folder / f'run_{datetime.now():%Y%m%d_%H%M%S}.csv'
    with path.open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['time_s', 'gyro_rad_s', 'left_rpm', 'right_rpm', 'left_v', 'right_v'])
        writer.writerows(rows)
    print(f'Saved {len(rows)} samples to {path}\n')
    summarize(rows)
