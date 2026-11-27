"""Record Gazebo model pose for the dashboard, on a separate observation path."""

import argparse
import csv
from pathlib import Path
import re
import subprocess
import time


POSE_NAME = re.compile(r'^\s*name:\s*"([^"]+)"')
COORDINATE = re.compile(r"^\s*([xyz]):\s*([-+0-9.eE]+)")


def model_positions(lines, model):
    fields = []
    selected = False
    position = {}
    for raw in lines:
        line = raw.strip()
        if line.endswith("{"):
            fields.append(line[:-1].strip())
            if fields == ["pose"]:
                selected = False
                position = {}
        elif line == "}" and fields:
            if fields == ["pose"] and selected:
                yield tuple(position.get(axis, 0.0) for axis in "xyz")
            fields.pop()
        elif fields == ["pose"]:
            match = POSE_NAME.match(line)
            if match:
                selected = match[1] == model
        elif fields == ["pose", "position"]:
            match = COORDINATE.match(line)
            if match:
                position[match[1]] = float(match[2])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--world", required=True)
    parser.add_argument("--model", default="x500_0")
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    with args.output.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("unix_ms", "east", "north", "up"))
        command = ["gz", "topic", "-e", "-t", f"/world/{args.world}/pose/info"]
        with subprocess.Popen(command, stdout=subprocess.PIPE, text=True, encoding="utf-8") as process:
            try:
                next_record = 0.0
                for position in model_positions(process.stdout, args.model):
                    now = time.monotonic()
                    if now < next_record:
                        continue
                    writer.writerow((time.time_ns() // 1_000_000, *position))
                    stream.flush()
                    next_record = now + 0.05
            finally:
                if process.poll() is None:
                    process.terminate()
        if process.returncode:
            raise SystemExit(process.returncode)


if __name__ == "__main__":
    main()
