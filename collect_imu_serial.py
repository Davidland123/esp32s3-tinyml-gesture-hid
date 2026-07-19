import argparse
import csv
import datetime as dt
import os
import sys
import time

try:
    import serial
except ImportError:
    print("Missing dependency: pyserial. Install it with: pip install pyserial", file=sys.stderr)
    raise


CSV_HEADER = [
    "label",
    "subject",
    "trial",
    "seq",
    "timestamp_us",
    "accel_x_raw",
    "accel_y_raw",
    "accel_z_raw",
    "gyro_x_raw",
    "gyro_y_raw",
    "gyro_z_raw",
    "accel_x_g",
    "accel_y_g",
    "accel_z_g",
    "gyro_x_dps",
    "gyro_y_dps",
    "gyro_z_dps",
    "temp_c",
    "dmp_valid",
    "qw",
    "qx",
    "qy",
    "qz",
    "roll_deg",
    "pitch_deg",
    "yaw_deg",
]


def parse_imu_line(line):
    line = line.strip()
    imu_pos = line.find("imu,")
    if imu_pos >= 0:
        line = line[imu_pos:]
    parts = line.split(",")
    if len(parts) != 24 or parts[0] != "imu":
        return None
    return parts[1:]


def safe_name(text):
    keep = []
    for ch in text.strip():
        keep.append(ch if ch.isalnum() or ch in ("-", "_") else "_")
    return "".join(keep).strip("_")


def open_serial_port(port, baud):
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 1
    ser.rtscts = False
    ser.dsrdtr = False
    ser.dtr = False
    ser.rts = False
    ser.open()
    ser.setDTR(False)
    ser.setRTS(False)
    ser.reset_input_buffer()
    return ser


def main():
    parser = argparse.ArgumentParser(description="Collect ESP32-S3 IMU CSV data from serial.")
    parser.add_argument("--port", default="COM8", help="Serial port, default: COM8")
    parser.add_argument("--baud", type=int, default=921600, help="Serial baud rate, default: 921600")
    parser.add_argument("--label", required=True, help="Gesture label, for example: up")
    parser.add_argument("--subject", default="subject01", help="Subject id, default: subject01")
    parser.add_argument("--trial", type=int, required=True, help="Trial number, for example: 1")
    parser.add_argument("--seconds", type=float, default=3.0, help="Collection duration, default: 3 seconds")
    parser.add_argument("--startup-wait", type=float, default=10.0, help="Seconds to wait for first imu line, default: 10")
    parser.add_argument(
        "--out-dir",
        default=r"C:\Users\Administrator\Desktop\TinyML\imu",
        help=r"Output directory, default: C:\Users\Administrator\Desktop\TinyML\imu",
    )
    parser.add_argument("--show-lines", type=int, default=0, help="Print this many non-empty serial lines while waiting")
    args = parser.parse_args()

    label = safe_name(args.label)
    subject = safe_name(args.subject)
    os.makedirs(args.out_dir, exist_ok=True)

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    output_path = os.path.join(args.out_dir, f"{label}_{subject}_trial{args.trial:03d}_{stamp}.csv")

    print(f"Opening {args.port} at {args.baud} baud")
    print(f"Collecting label={label}, subject={subject}, trial={args.trial}, seconds={args.seconds}")
    print(f"Waiting up to {args.startup_wait}s for the first imu line before timing starts.")
    print("Tip: keep still 1s, perform gesture 1s, keep still 1s.")

    sample_count = 0
    first_imu = None
    with open_serial_port(args.port, args.baud) as ser, open(output_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_HEADER)

        wait_start = time.monotonic()
        shown_lines = 0
        while time.monotonic() - wait_start < args.startup_wait:
            raw = ser.readline()
            if not raw:
                continue
            line = raw.decode("utf-8", errors="ignore").strip()
            if args.show_lines > 0 and shown_lines < args.show_lines:
                print(f"serial: {line}")
                shown_lines += 1
            first_imu = parse_imu_line(line)
            if first_imu is not None:
                print("First imu line received. Collection starts now.")
                break

        if first_imu is None:
            print("No imu line received. Check that firmware is running and no serial monitor is holding COM8.")
            print(f"Saved 0 samples to {output_path}")
            return

        start = time.monotonic()
        writer.writerow([label, subject, args.trial, *first_imu])
        sample_count += 1

        while time.monotonic() - start < args.seconds:
            raw = ser.readline()
            if not raw:
                continue
            try:
                line = raw.decode("utf-8", errors="ignore").strip()
            except UnicodeDecodeError:
                continue

            imu_values = parse_imu_line(line)
            if imu_values is None:
                continue

            writer.writerow([label, subject, args.trial, *imu_values])
            sample_count += 1
            if sample_count % 50 == 0:
                elapsed = time.monotonic() - start
                print(f"{sample_count} samples, {elapsed:.1f}s elapsed")

    print(f"Saved {sample_count} samples to {output_path}")


if __name__ == "__main__":
    main()
