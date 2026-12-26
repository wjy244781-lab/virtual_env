"""Check the Python publisher against the compiled simulator on private test topics."""

import csv
from pathlib import Path
import secrets
import subprocess
import sys
import tempfile

import yaml


ROOT = Path(__file__).resolve().parents[1]


def check_motion(app, folder):
    prefix = "/ve_test_" + secrets.token_hex(6)
    config = {
        "scene": str(ROOT / "scenes" / "room.yaml"),
        "ros2": {"cmd_vel_topic": prefix + "/velocity", "lidar_topic": prefix + "/cloud",
                 "imu_topic": prefix + "/imu"},
        "initial": {"xyz": [0, 0, 1]},
        "lidar": {"hz": 10, "columns": 32, "angles_deg": [0], "range_m": [0.1, 20], "workers": 1},
        "imu": {"hz": 200},
    }
    source = folder / "test.yaml"
    source.write_text(yaml.safe_dump(config), encoding="utf-8")
    output = folder / "recording"
    with subprocess.Popen([app, "--ros2", "--headless", "--config", source,
                           "--duration", "4", "--out", output]) as sim:
        try:
            subprocess.run([sys.executable, ROOT / "scripts" / "send_cmd_vel.py",
                            "--config", source, "--vx", "0.75", "--duration", "0.6",
                            "--wait", "3"], check=True, timeout=8)
            if sim.wait(timeout=7) != 0:
                raise RuntimeError("Simulator failed")
        finally:
            if sim.poll() is None:
                sim.kill()

    with (output / "ground_truth.csv").open(encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    if not any(float(row["vx"]) == 0.75 for row in rows) or float(rows[-1]["x"]) <= 0:
        raise RuntimeError("The simulator did not move on the configured velocity topic")
    if any(float(row["vx"]) != 0 for row in rows[-20:]):
        raise RuntimeError("The simulator did not receive the final stop command")


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as temp:
        check_motion(sys.argv[1], Path(temp))
