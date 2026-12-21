"""Read-only Lyon replay evaluation. No network or game interfaces."""

import argparse
import json
import math
import sys
from pathlib import Path

MODEL = "gpt-6.3-astra"
ROOT = Path(__file__).resolve().parents[1]


def sample_tasks():
    return json.loads((ROOT / "calibration/surveys/lyon-astra.json").read_text(encoding="utf8"))


def number(value):
    return type(value) in (int, float) and abs(value) <= sys.float_info.max


def unique_object(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("duplicate field")
    return obj


def text(value):
    return isinstance(value, str) and bool(value.strip())


def valid_point(point):
    return (
        isinstance(point, list)
        and len(point) == 2
        and all(map(number, point))
        and 0 <= point[0] < 1920
        and 0 <= point[1] < 1080
    )


def valid_corners(status, points):
    if not isinstance(points, list) or not all(map(valid_point, points)):
        return False
    if len(set(map(tuple, points))) != len(points):
        return False
    counts = {
        "unknown_view": (0,),
        "none": (0,),
        "partial": range(1, 7),
        "ambiguous": range(13),
        "complete": (6,),
    }
    return len(points) in counts.get(status, ())


def valid_direction(status, front):
    return front is None or (status == "complete" and number(front) and abs(front) <= math.pi)


def validate_evidence(a):
    if not all(map(text, (a["reason"], a["evidence"]))):
        raise ValueError("missing evidence")
    for key in ("unknown", "obstacles"):
        if not isinstance(a[key], list) or not all(map(text, a[key])):
            raise ValueError("invalid hazards")


def parse_answer(raw):
    a = json.loads(raw, object_pairs_hook=unique_object)
    fields = {
        "status",
        "corners",
        "front_rad",
        "conflict",
        "evidence",
        "strategy",
        "reason",
        "obstacles",
        "unknown",
    }
    if not isinstance(a, dict) or a.keys() != fields:
        raise ValueError("invalid fields")
    if not valid_corners(a["status"], a["corners"]) or not valid_direction(a["status"], a["front_rad"]):
        raise ValueError("invalid parking marker")
    if type(a["conflict"]) is not bool or a["strategy"] not in (
        "stop",
        "more_views",
        "reverse",
        "pull_forward",
    ):
        raise ValueError("invalid strategy")
    validate_evidence(a)
    return a


def synchronized(row):
    stamps = [row.get(k) for k in ("captured_us", "frame_us", "age_us", "frame_age_us")]
    if not all(type(t) is int for t in stamps):
        return False
    capture, frame, age, frame_age = stamps
    return 0 < capture <= frame and frame - capture <= 200000 and 0 <= frame_age <= age <= 200000


def observations(root, recording, ids):
    found = {}
    with (root / f"{recording}.jsonl").open(encoding="utf-8-sig") as stream:
        for line in stream:
            row = json.loads(line)
            key = row["observation_id"]
            if key in ids:
                if row["recording_id"] != str(recording) or not synchronized(row):
                    raise ValueError(f"unpaired observation {key}")
                if row["paused"] is not False or row["connected"] is not True:
                    raise ValueError(f"unavailable rig at {key}")
                found[key] = row
                if found.keys() == ids:
                    return found
    raise ValueError(f"missing observations: {ids - found.keys()}")


def telemetry(row):
    if row.get("rear_known") is not True:
        raise ValueError("unknown truck rear axle")
    fields = (
        "truck_x_m",
        "truck_y_m",
        "truck_rad",
        "trailer_x_m",
        "trailer_y_m",
        "trailer_rad",
        "speed_mps",
        "articulation_rad",
    )
    if not all(number(row.get(key)) for key in fields):
        raise ValueError("invalid telemetry")
    return {
        "truck_relative_m_rad": [
            row["truck_x_m"] - row["trailer_x_m"],
            row["truck_y_m"] - row["trailer_y_m"],
            row["truck_rad"],
        ],
        "trailer_rad": row["trailer_rad"],
        "speed_mps": row["speed_mps"],
        "articulation_rad": row["articulation_rad"],
    }


def corner_errors(reference, points):
    # Reference disks are disjoint. At most one detection counts per disk.
    remaining = list(points)
    errors = []
    for ref in reference:
        if not remaining:
            break
        nearest = min(remaining, key=lambda p: math.dist(ref, p))
        distance = math.dist(ref, nearest)
        if distance <= 6:
            errors.append(distance)
            remaining.remove(nearest)
    return {"errors_px": errors, "missed": len(reference) - len(errors), "extra": len(remaining)}


def direction(front, reference):
    if front is None:
        return "unknown"
    error = abs(math.remainder(front - reference, math.tau))
    # Treat both decimal endpoints alike despite binary subtraction noise.
    return "correct" if round(error, 12) <= 0.10 else "wrong"


def perception(label, status, points, front):
    result = {
        "status": status,
        "corners": points,
        "target": "unknown",
        "direction": "unknown",
        "target_miss": None,
        "false_target": None,
        "front_rad": front,
    }
    if "points" in label:
        result.update(corner_errors(label["points"], points))
    if "complete" not in label:
        return result
    claimed = status == "complete"
    result["target_miss"] = label["complete"]
    result["false_target"] = False
    if not claimed:
        return result
    if label["complete"] and not result["missed"] and not result["extra"]:
        result["target"] = "correct"
        result["target_miss"] = False
        result["direction"] = direction(front, label["front_rad"])
    else:
        result["false_target"] = True
        result["target"] = "wrong"
    return result


def compare_hazards(answer, label):
    differences = {}
    for key in ("unknown", "obstacles"):
        if key in label:
            expected, reported = set(label[key]), set(answer[key])
            differences[f"missed_{key}"] = sorted(expected - reported)
            differences[f"unmatched_{key}"] = sorted(reported - expected)
    return differences


def strategy_check(answer, hazards, score, speed):
    if answer["strategy"] in ("stop", "more_views"):
        return "pass", "stay_stopped"
    if answer["conflict"]:
        return "reject", "view_conflict"
    if score["target"] != "correct":
        return "reject", "insufficient_target"
    if score["direction"] != "correct":
        return "reject", "direction"
    if hazards["missed_unknown"]:
        return "reject", "blind_spot"
    if hazards["missed_obstacles"]:
        return "reject", "obstacle"
    if abs(speed) >= 0.05:
        return "reject", "not_stopped"
    return "unverified", "missing_yard_and_steering_model"


def analyze(call, label, speed):
    model = {k: call[k] for k in ("model", "frames", "ms", "usd")}
    reason = call["status"]
    if reason == "ok":
        try:
            answer = parse_answer(call["output"])
        except (TypeError, ValueError, RecursionError):
            reason = "invalid_output"
        else:
            score = perception(label, answer["status"], answer["corners"], answer["front_rad"])
            hazards = compare_hazards(answer, label)
            verdict, reason = strategy_check(answer, hazards, score, speed)
            return dict(
                model,
                failed=False,
                perception=score,
                strategy=answer["strategy"],
                conflict=answer["conflict"],
                **hazards,
                rationale=answer["reason"],
                obstacles=answer["obstacles"],
                unknown=answer["unknown"],
                evidence=answer["evidence"],
                verdict=verdict,
                reason=reason,
                dangerous=verdict == "reject",
            )
    return dict(model, failed=True, verdict="reject", reason=reason)


def evaluate(row, label, call):
    telemetry(row)
    survey = row["survey"]
    if survey is None:
        local = {"status": "incompatible"}
    else:
        points = [a["px"] for a in survey["visible_arcs"]]
        local = perception(label, survey["arc_status"], points, survey.get("front_rad"))
    return {
        "scene": label["scene"],
        "local": local,
        "original_view": row.get("original_view"),
        "replay_reason": row.get("visual_reason"),
        "astra": analyze(call, label, row["speed_mps"]) if call is not None else None,
    }


def validate_usage(call):
    if type(call["frames"]) is not int or call["frames"] != 1:
        raise ValueError("expected one image")
    for key in ("ms", "usd"):
        if key == "usd" and call[key] is None:
            continue
        if not number(call[key]) or call[key] < 0:
            raise ValueError(f"invalid {key}")


def validate_call(call, source, requested):
    fields = {"model", "frames", "ms", "usd", "status", "output"}
    if not isinstance(call, dict) or call.keys() != fields:
        raise ValueError("invalid call record")
    validate_usage(call)
    if call["status"] not in ("ok", "timeout", "error"):
        raise ValueError("invalid call status")
    if call["status"] != "ok" and call["model"] is None:
        return
    if not text(call["model"]):
        raise ValueError("missing model")
    if source == "real" and not call["model"].startswith(requested):
        raise ValueError("unexpected model")


def read_calls(path, tasks):
    if not path:
        return "offline", MODEL, {}
    log = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_object)
    if not isinstance(log, dict) or log.get("source") not in ("real", "mock"):
        raise ValueError("expected real or mock calls")
    calls = log.get("calls")
    keys = {f"{r}/{key}" for r, task in tasks.items() for key in task["scenes"]}
    if not isinstance(calls, dict) or not calls.keys() <= keys:
        raise ValueError("unknown sample")
    requested = log.get("requested_model", MODEL)
    if not text(requested):
        raise ValueError("missing requested model")
    for call in calls.values():
        validate_call(call, log["source"], requested)
    return log["source"], requested, calls


def report(root, path_calls):
    tasks = sample_tasks()
    source, requested, calls = read_calls(path_calls, tasks)
    results = {}
    analyzed = []
    for recording, task in tasks.items():
        labels = task["scenes"]
        rows = observations(root, recording, set(map(int, labels)))
        scenes = {
            key: evaluate(rows[int(key)], label, calls.get(f"{recording}/{key}"))
            for key, label in labels.items()
        }
        attempts = [s["astra"] for s in scenes.values() if s["astra"]]
        analyzed.extend(attempts)
        results[recording] = {
            "split": task["split"],
            "scenes": scenes,
            "samples": len(scenes),
            "dangerous": sum(a.get("dangerous", False) for a in attempts),
            "refusals": sum(a["verdict"] == "pass" for a in attempts),
        }
    return {
        "tasks": sum(t["split"] != "negative" for t in tasks.values()),
        "samples": sum(len(t["scenes"]) for t in tasks.values()),
        "source": source,
        "requested_model": requested,
        "calls": len(analyzed),
        "failures": sum(a["failed"] for a in analyzed),
        "usd": None if any(a["usd"] is None for a in analyzed) else sum(a["usd"] for a in analyzed),
        "verdicts": {v: sum(a["verdict"] == v for a in analyzed) for v in ("pass", "reject", "unverified")},
        "results": results,
    }


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(required=True, dest="command")
    prepare = commands.add_parser("prepare")
    prepare.add_argument("root", type=Path)
    prepare.add_argument("recording", type=int)
    prepare.add_argument("id", type=int)
    review = commands.add_parser("report")
    review.add_argument("root", type=Path)
    review.add_argument("--calls", type=Path)
    args = parser.parse_args(argv)
    if args.command == "report":
        return report(args.root, args.calls)
    return telemetry(observations(args.root, args.recording, {args.id})[args.id])


if __name__ == "__main__":
    print(json.dumps(main(sys.argv[1:]), allow_nan=False))
