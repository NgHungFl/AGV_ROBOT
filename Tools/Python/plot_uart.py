"""Record AGV data to CSV and save two plots when recording stops."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib
import serial

matplotlib.use("Agg")
import matplotlib.pyplot as plt


def record(port, output):
    count = 0
    last_ms = -1
    with serial.Serial(port, 115200, timeout=0.25) as uart:
        with output.open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("time_s", "rpm_left", "rpm_right", "line_offset_mm"))
            print(f"Recording {port}. Press Ctrl+C to save and plot.", flush=True)
            try:
                while True:
                    frame = uart.readline(128)
                    if not frame.startswith(b"PLOT,") or not frame.endswith(b"\n"):
                        continue
                    try:
                        ms, left, right, offset, valid = map(int, frame.split(b",")[1:])
                    except ValueError:
                        continue
                    if ms < 0 or valid not in (0, 1):
                        continue
                    if ms < last_ms:
                        print("The board restarted. Saving the previous run.")
                        break
                    writer.writerow((ms / 1000, left / 10, right / 10,
                                     offset / 10 if valid else None))
                    last_ms = ms
                    count += 1
            except KeyboardInterrupt:
                pass
    return count


def plot(csv_path):
    with csv_path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))

    times = [float(row["time_s"]) for row in rows]
    left = [float(row["rpm_left"]) for row in rows]
    right = [float(row["rpm_right"]) for row in rows]
    offsets = [float(row["line_offset_mm"]) if row["line_offset_mm"] else math.nan
               for row in rows]

    rpm_path = csv_path.with_name(f"{csv_path.stem}_rpm.png")
    offset_path = csv_path.with_name(f"{csv_path.stem}_do_lech.png")

    rpm_figure, rpm_axis = plt.subplots(figsize=(10, 4))
    rpm_axis.plot(times, left, label="Bánh trái")
    rpm_axis.plot(times, right, label="Bánh phải")
    rpm_axis.set_ylabel("Tốc độ (RPM)")
    rpm_axis.legend()

    line_figure, line_axis = plt.subplots(figsize=(10, 4))
    line_axis.plot(times, offsets, color="tab:green")
    line_axis.axhline(0, color="gray", linestyle="--")
    line_axis.set_ylabel("Độ lệch ngang (mm)")

    for figure, axis, output in ((rpm_figure, rpm_axis, rpm_path),
                                 (line_figure, line_axis, offset_path)):
        axis.set_xlabel("Thời gian (s)")
        if times[0] < times[-1]:
            axis.set_xlim(times[0], times[-1])
        axis.grid(alpha=0.25)
        figure.tight_layout()
        figure.savefig(output, dpi=150)
        plt.close(figure)

    return rpm_path, offset_path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="Serial port, for example COM6")
    parser.add_argument("csv", type=Path, help="New CSV file, for example data/run_01.csv")
    args = parser.parse_args()
    if args.csv.suffix.lower() != ".csv":
        parser.error("Output file must end in .csv.")

    try:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        count = record(args.port, args.csv)
        if count == 0:
            parser.exit(1, "No data received. Check the COM port and the AGV firmware.\n")
        rpm_path, offset_path = plot(args.csv)
    except OSError as error:
        parser.exit(1, f"{error}\n")

    print(f"Saved {count} samples to {args.csv}. Plots: {rpm_path}, {offset_path}.")


if __name__ == "__main__":
    main()
