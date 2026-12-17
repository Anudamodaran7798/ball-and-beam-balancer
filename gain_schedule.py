"""Compare gain pairs from the NYU ball-and-beam project report.

This portfolio reconstruction is an offline calculation. It does not send
PWM signals, read an IR sensor, or simulate the mechanism.
"""
import csv
from math import isfinite
from pathlib import Path


def load_gains():
    """Load the reported coefficients from the adjacent CSV."""
    with Path(__file__).with_name("gains.csv").open(encoding="utf-8") as handle:
        return {
            row["region"]: (float(row["kp"]), float(row["kd"]))
            for row in csv.DictReader(handle)
        }


def pd(error, error_rate, gains):
    """Return the proportional and derivative terms as one scalar command."""
    kp, kd = gains
    return kp * error + kd * error_rate


def schedule(error, error_rate, boundary, gains):
    """Use a caller-specified threshold for selecting the gain pair."""
    if not all(map(isfinite, (error, error_rate, boundary))) or boundary <= 0:
        raise ValueError("Use finite inputs and a positive switching boundary.")
    region = "near" if abs(error) <= boundary else "far"
    return region, pd(error, error_rate, gains[region])


if __name__ == "__main__":
    coefficients = load_gains()
    # Sample errors in m and rates in m/s. The 50 mm switch matches the Arduino.
    # This isolates P + D before the quiet zone, output deadband and saturation.
    samples = [(0.06, 0.0), (0.04, -0.01), (0.01, -0.01),
               (0.0, 0.0), (-0.01, 0.01), (-0.04, 0.0)]
    print("  error   rate   region     P + D")
    for error, rate in samples:
        region, command = schedule(error, rate, 0.05, coefficients)
        print(f"{error:7.2f} {rate:6.2f}   {region:<6} {command:8.3f}")
