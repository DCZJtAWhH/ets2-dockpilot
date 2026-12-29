"""Export a manual Lyon approach from dockpilot-replay calibrate JSON Lines."""

import argparse
import json
import math
from pathlib import Path
import sys


def read_approach(path, first, last):
    identity = None
    found = set()
    legs = []
    with path.open(encoding="utf-8-sig") as source:
        for line in source:
            row = json.loads(line)
            observation = row["observation_id"]
            if not first <= observation <= last:
                continue
            found.add(observation)
            if row["match"] != "matched":
                raise ValueError(f"Observation {observation} does not match the survey vehicle")
            current = row["recording_id"], row["epoch"], row["job"]
            if identity is None:
                identity = current
            if current != identity or not current[1] or not current[2]:
                raise ValueError("The selected observations must belong to one active task and recording")
            speed = row["speed_mps"]
            if not math.isfinite(speed):
                raise ValueError(f"Invalid speed at observation {observation}")
            if abs(speed) < .045:
                continue
            direction = "forward" if speed > 0 else "reverse"
            if not legs or legs[-1][0] != direction:
                legs.append((direction, []))
            truck = [row["truck_x_m"], row["truck_y_m"], row["truck_rad"]]
            trailer = [row["trailer_x_m"], row["trailer_y_m"], row["trailer_rad"]]
            if not all(math.isfinite(value) for value in (*truck, *trailer)):
                raise ValueError(f"Invalid pose at observation {observation}")
            points = legs[-1][1]
            if not points or math.dist(points[-1]["truck_rear"][:2], truck[:2]) >= .08:
                points.append({"observation": observation, "truck_rear": truck, "trailer_sdk": trailer})
    if first not in found or last not in found:
        raise ValueError("The replay must contain both requested endpoint observations")
    return identity[0], legs


def export_approach(path, first, last):
    recording, legs = read_approach(path, first, last)
    segments = []
    for direction, points in legs:
        if len(points) < 3:
            continue
        length = sum(math.dist(a["truck_rear"][:2], b["truck_rear"][:2])
                     for a, b in zip(points, points[1:]))
        if segments and segments[-1]["direction"] == direction:
            segments[-1]["reference_distance_m"] += length
            segments[-1]["waypoints"].extend(points)
        else:
            segments.append({"direction": direction, "reference_distance_m": length, "waypoints": points})
    if not segments:
        raise ValueError("No moving segment in the selected observations")
    return {"source": "manual_reference", "recording": recording, "observation_range": [first, last],
            "pose_order": ["x_m", "y_m", "heading_rad"], "segments": segments}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("replay", type=Path, help="JSON Lines from dockpilot-replay calibrate using the Lyon survey")
    parser.add_argument("--first", type=int, required=True, help="first observation ID")
    parser.add_argument("--last", type=int, required=True, help="last observation ID")
    args = parser.parse_args()
    if not 0 < args.first < args.last:
        parser.error("require 0 < first < last")
    try:
        approach = export_approach(args.replay, args.first, args.last)
    except (OSError, TypeError, ValueError, KeyError) as error:
        parser.exit(1, f"{error}\n")
    json.dump(approach, sys.stdout, allow_nan=False, separators=(",", ":"))
    print()


if __name__ == "__main__":
    main()
