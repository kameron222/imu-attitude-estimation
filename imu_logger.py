"""
IMU Data Logger + Plotter
Pairs with mpu6050_madgwick_logging.ino

Logs raw accel-derived angles vs Madgwick-filtered angles to CSV,
then generates a comparison plot showing why the filter matters.

Usage:
  python imu_logger.py              # Log for 30 seconds (default)
  python imu_logger.py --duration 60  # Log for 60 seconds
  python imu_logger.py --plot only    # Skip logging, just plot existing CSV
"""

import serial
import sys
import time
import argparse
import csv
import os

SERIAL_PORT = '/dev/cu.usbmodem101'  # Change to match your port
BAUD_RATE = 115200
OUTPUT_CSV = 'imu_log.csv'


def log_data(duration_sec):
    """Record serial data to CSV for the specified duration."""
    try:
        ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=0.05)
        ser.flushInput()
    except serial.SerialException as e:
        print(f"Could not open {SERIAL_PORT}: {e}")
        sys.exit(1)

    print(f"Logging to {OUTPUT_CSV} for {duration_sec} seconds...")
    print("Move the sensor around to capture interesting data.\n")

    # Wait for Arduino to finish calibration
    print("Waiting for Arduino calibration...")
    while True:
        line = ser.readline().decode('utf-8', errors='ignore').strip()
        if 'ready' in line.lower():
            print(f"  {line}")
            break
        elif line:
            print(f"  {line}")

    print("\nRecording started — move the sensor!\n")

    rows = []
    start = time.time()
    sample_count = 0

    while (time.time() - start) < duration_sec:
        try:
            line = ser.readline().decode('utf-8', errors='ignore').strip()
            if not line:
                continue

            parts = line.replace('\t', ' ').split()
            data = {}
            for part in parts:
                if ':' in part:
                    key, val = part.split(':', 1)
                    try:
                        data[key] = float(val)
                    except ValueError:
                        pass

            # Expect both raw and filtered values from logging firmware
            required = ['Roll', 'Pitch', 'Yaw', 'RawRoll', 'RawPitch']
            if all(k in data for k in required):
                elapsed = time.time() - start
                rows.append({
                    'time': round(elapsed, 3),
                    'raw_roll': data['RawRoll'],
                    'raw_pitch': data['RawPitch'],
                    'filt_roll': data['Roll'],
                    'filt_pitch': data['Pitch'],
                    'filt_yaw': data['Yaw'],
                })
                sample_count += 1

                # Progress indicator
                if sample_count % 50 == 0:
                    remaining = duration_sec - (time.time() - start)
                    print(f"  {sample_count} samples | {remaining:.0f}s remaining | "
                          f"Roll: {data['Roll']:+.1f}  Pitch: {data['Pitch']:+.1f}")

        except Exception:
            pass

    ser.close()

    # Write CSV
    with open(OUTPUT_CSV, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=[
            'time', 'raw_roll', 'raw_pitch', 'filt_roll', 'filt_pitch', 'filt_yaw'
        ])
        writer.writeheader()
        writer.writerows(rows)

    print(f"\nDone! {sample_count} samples saved to {OUTPUT_CSV}")
    return OUTPUT_CSV


def plot_data(csv_path):
    """Generate comparison plot from logged CSV data."""
    try:
        import matplotlib
        matplotlib.use('Agg')  # Non-interactive backend
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError:
        print("matplotlib and numpy required for plotting.")
        print("Install with: pip install matplotlib numpy")
        sys.exit(1)

    # Read CSV
    times, raw_roll, raw_pitch = [], [], []
    filt_roll, filt_pitch, filt_yaw = [], [], []

    with open(csv_path, 'r') as f:
        reader = csv.DictReader(f)
        for row in reader:
            times.append(float(row['time']))
            raw_roll.append(float(row['raw_roll']))
            raw_pitch.append(float(row['raw_pitch']))
            filt_roll.append(float(row['filt_roll']))
            filt_pitch.append(float(row['filt_pitch']))
            filt_yaw.append(float(row['filt_yaw']))

    if not times:
        print("No data in CSV!")
        return

    times = np.array(times)
    raw_roll = np.array(raw_roll)
    raw_pitch = np.array(raw_pitch)
    filt_roll = np.array(filt_roll)
    filt_pitch = np.array(filt_pitch)
    filt_yaw = np.array(filt_yaw)

    # ── Create figure ──────────────────────────────────
    fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True)
    fig.suptitle('MPU-6050 Attitude Estimation — Raw Accelerometer vs Madgwick Filter',
                 fontsize=14, fontweight='bold')

    # Roll comparison
    ax = axes[0]
    ax.plot(times, raw_roll, color='#ff6b6b', alpha=0.5, linewidth=0.8, label='Raw Accel')
    ax.plot(times, filt_roll, color='#339af0', linewidth=1.5, label='Madgwick Filter')
    ax.set_ylabel('Roll (deg)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    ax.set_title('Roll — Accel-only vs Madgwick', fontsize=11)

    # Pitch comparison
    ax = axes[1]
    ax.plot(times, raw_pitch, color='#ff6b6b', alpha=0.5, linewidth=0.8, label='Raw Accel')
    ax.plot(times, filt_pitch, color='#339af0', linewidth=1.5, label='Madgwick Filter')
    ax.set_ylabel('Pitch (deg)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    ax.set_title('Pitch — Accel-only vs Madgwick', fontsize=11)

    # Yaw (filter only — no accel reference for yaw)
    ax = axes[2]
    ax.plot(times, filt_yaw, color='#51cf66', linewidth=1.5, label='Madgwick Filter (gyro-only, drifts)')
    ax.set_ylabel('Yaw (deg)')
    ax.set_xlabel('Time (s)')
    ax.legend(loc='upper right')
    ax.grid(True, alpha=0.3)
    ax.set_title('Yaw — No magnetometer reference (drift expected)', fontsize=11)

    plt.tight_layout()

    # Compute and annotate noise stats
    roll_raw_std = np.std(np.diff(raw_roll))
    roll_filt_std = np.std(np.diff(filt_roll))
    pitch_raw_std = np.std(np.diff(raw_pitch))
    pitch_filt_std = np.std(np.diff(filt_pitch))

    stats_text = (
        f"Noise (std of Δ):  "
        f"Roll — Raw: {roll_raw_std:.2f}° / Filtered: {roll_filt_std:.2f}° "
        f"({roll_raw_std/roll_filt_std:.1f}x reduction)  |  "
        f"Pitch — Raw: {pitch_raw_std:.2f}° / Filtered: {pitch_filt_std:.2f}° "
        f"({pitch_raw_std/pitch_filt_std:.1f}x reduction)"
    )
    fig.text(0.5, 0.01, stats_text, ha='center', fontsize=9, color='#666')
    plt.subplots_adjust(bottom=0.08)

    output_png = csv_path.replace('.csv', '_plot.png')
    plt.savefig(output_png, dpi=150, bbox_inches='tight')
    print(f"Plot saved to {output_png}")
    return output_png


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='IMU Data Logger + Plotter')
    parser.add_argument('--duration', type=int, default=30,
                        help='Recording duration in seconds (default: 30)')
    parser.add_argument('--plot', type=str, default=None,
                        help='Set to "only" to skip logging and plot existing CSV')
    parser.add_argument('--csv', type=str, default=OUTPUT_CSV,
                        help=f'CSV file path (default: {OUTPUT_CSV})')
    args = parser.parse_args()

    if args.plot == 'only':
        if not os.path.exists(args.csv):
            print(f"No CSV found at {args.csv}. Run without --plot first.")
            sys.exit(1)
        plot_data(args.csv)
    else:
        csv_path = log_data(args.duration)
        plot_data(csv_path)
