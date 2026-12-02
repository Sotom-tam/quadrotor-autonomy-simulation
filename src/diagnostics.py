"""
diagnostics.py
--------------
Prints a compact angle table and checks which axis (roll, pitch, yaw)
exceeds a threshold first—useful for diagnosing control vs. mixer signs.
"""

from typing import Dict, List


def summarize_angles(logs: Dict[str, List], threshold_deg: float = 30.0, rows: int = 40) -> None:
    """Print sampled time/altitude/angle rows and first threshold-crossing time."""
    n = len(logs["t"])
    if n == 0:
        print("No log data.")
        return

    step = max(1, n // rows)
    print(f"{'t(s)':>6} | {'z(m)':>6} | {'roll(deg)':>9} | {'pitch(deg)':>10} | {'yaw(deg)':>8}")
    print("-" * 54)
    for idx in range(0, n, step):
        print(
            f"{logs['t'][idx]:6.2f} | "
            f"{logs['z'][idx]:6.2f} | "
            f"{logs['roll_deg'][idx]:9.2f} | "
            f"{logs['pitch_deg'][idx]:10.2f} | "
            f"{logs['yaw_deg'][idx]:8.2f}"
        )

    print("\nThreshold check (|angle| >", f"{threshold_deg}°):")
    for key in ("roll_deg", "pitch_deg", "yaw_deg"):
        first_t = next((t for t, val in zip(logs["t"], logs[key]) if abs(val) > threshold_deg), None)
        status = f"first exceeded at t = {first_t:.2f}s" if first_t is not None else "never exceeded"
        print(f"  - {key}: {status}")