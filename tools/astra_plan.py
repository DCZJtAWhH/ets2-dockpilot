"""Review Astra planning replies locally. A valid plan still requires local verification."""
import argparse
import json
from pathlib import Path
import math

from tools.astra import MODEL, number, text, unique_object, valid_corners, valid_direction


HEADER = {"version": 1, "units": "m,rad", "frame": "target", "reference": "trailer_sdk"}
FIELDS = HEADER.keys() | {"view", "target_id", "kind", "reason", "evidence"}
ACTION = {"direction", "x_m", "y_m", "heading_rad", "articulation_rad"}


def valid_box(box):
    if not isinstance(box, list) or len(box) != 4 or not all(map(number, box)):
        return False
    x, y, w, h = box
    return 0 <= x < x + w <= 1920 and 0 <= y < y + h <= 1080


def evidence_error(marker, evidence, moving):
    fields = {"status", "corners", "front_rad", "conflict", "obstacles", "unknown"}
    if not isinstance(evidence, dict) or evidence.keys() != fields:
        return "ASTRA_EVIDENCE"
    status, points, front = evidence["status"], evidence["corners"], evidence["front_rad"]
    if (not text(status) or not valid_corners(status, points) or not valid_direction(status, front)
            or type(evidence["conflict"]) is not bool):
        return "ASTRA_EVIDENCE"
    for key in ("obstacles", "unknown"):
        if not isinstance(evidence[key], list) or not all(map(valid_box, evidence[key])):
            return "ASTRA_EVIDENCE"
    if moving:
        if status != "complete" or front is None or evidence["conflict"]:
            return "ASTRA_EVIDENCE"
        if abs(math.remainder(front - marker["front_rad"], math.tau)) > .10:
            return "TARGET_CHANGED"
        used = set()
        for point in points:
            matches = [i for i, ref in enumerate(marker["corners"]) if math.dist(point, ref) <= 6]
            if len(matches) != 1 or matches[0] in used:
                return "TARGET_CHANGED"
            used.add(matches[0])


def action_error(request, action):
    if not isinstance(action, dict) or action.keys() != ACTION or action["direction"] not in ("forward", "reverse"):
        return "ASTRA_ACTION"
    if not all(number(action[k]) for k in ACTION - {"direction"}):
        return "ASTRA_NUMBER"
    x, y, angle, length, width = request["yard"]
    dx, dy = action["x_m"] - x, action["y_m"] - y
    c, s = math.cos(angle), math.sin(angle)
    if (abs(c * dx + s * dy) > length or abs(c * dy - s * dx) > width
            or abs(action["heading_rad"]) > math.pi
            or abs(action["articulation_rad"]) >= request["limits"]["hard_rad"]):
        return "ASTRA_RANGE"


def review(request, raw):
    try:
        answer = json.loads(raw, object_pairs_hook=unique_object)
    except (ValueError, RecursionError):
        return "ASTRA_JSON"
    if not isinstance(answer, dict):
        return "ASTRA_JSON"
    if "strategy" in answer:
        return "ASTRA_LEGACY"
    kind = answer.get("kind")
    moving = kind in ("full", "stage")
    fields = FIELDS | ({"actions"} if moving else set())
    if not moving and "target_id" not in answer:
        fields -= {"target_id"}
    if kind == "stage":
        fields |= {"improvement", "recheck"}
    if answer.keys() != fields or kind not in ("full", "stage", "more_views", "hold"):
        return "ASTRA_FIELDS"
    for key, expected in HEADER.items():
        if answer[key] != expected or isinstance(answer[key], bool):
            return "ASTRA_" + key.upper()
    if "target_id" in answer and (not number(answer["target_id"]) or answer["target_id"] != request["target_id"]):
        return "TARGET_CHANGED"
    if not number(answer["view"]) or answer["view"] != request["view"]:
        return "VIEW_LOST"
    if not text(answer["reason"]):
        return "ASTRA_REASON"
    error = evidence_error(request["marker"], answer["evidence"], moving)
    if error or not moving:
        return error or kind
    if kind == "stage":
        checks = answer["recheck"]
        if not text(answer["improvement"]) or not isinstance(checks, list) or not checks or not all(map(text, checks)):
            return "ASTRA_STAGE"
    actions = answer["actions"]
    if not isinstance(actions, list) or not actions:
        return "ASTRA_ACTIONS"
    for action in actions:
        error = action_error(request, action)
        if error:
            return error
    last, limits = actions[-1], request["arrival"]
    if kind == "full" and (abs(last["x_m"]) > limits["longitudinal_m"]
                           or abs(last["y_m"]) > limits["lateral_m"]
                           or abs(last["heading_rad"]) > limits["heading_rad"]
                           or abs(last["articulation_rad"]) >= limits["articulation_rad"]):
        return "ASTRA_ENDPOINT"
    return kind


def review_stream(request, stream):
    stream = stream.replace("\r\n", "\n")
    if not stream.endswith("\n\n"):
        return "ASTRA_STREAM"
    response = None
    try:
        for event in stream.split("\n\n"):
            data = [line[5:] for line in event.split("\n") if line.startswith("data:")]
            if not data:
                continue
            if len(data) != 1 or response is not None:
                return "ASTRA_STREAM"
            row = json.loads(data[0], object_pairs_hook=unique_object)
            if row["type"] in ("error", "response.failed", "response.incomplete"):
                return "ASTRA_STREAM"
            if row["type"] == "response.completed":
                response = row["response"]
                if not isinstance(response, dict):
                    return "ASTRA_STREAM"
        if response["model"] != MODEL or response["status"] != "completed":
            return "ASTRA_STREAM"
        if "usage" in response:
            for key in ("input_tokens", "output_tokens"):
                value = response["usage"][key]
                if not number(value) or not 0 <= value <= 2**53 - 1 or value != int(value):
                    return "ASTRA_STREAM"
        messages = [item for item in response["output"] if item["type"] != "reasoning"]
        message, = messages
        content, = message["content"]
        if (message["type"] != "message" or message.get("status", "completed") != "completed"
                or content["type"] != "output_text" or not isinstance(content["text"], str)):
            return "ASTRA_STREAM"
    except (ValueError, TypeError, KeyError, RecursionError):
        return "ASTRA_STREAM"
    return review(request, content["text"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("samples", type=Path, help="local request and named replies")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--input", action="store_true", help="preview the local prompt and planning request")
    mode.add_argument("--stream", type=Path, help="review a saved SSE response against this request")
    args = parser.parse_args()
    samples = json.loads(args.samples.read_text(encoding="utf-8-sig"), object_pairs_hook=unique_object)
    if args.input:
        prompt = Path(__file__).with_name("astra-plan-prompt.txt").read_text(encoding="utf8")
        print(json.dumps({"prompt": prompt, "request": samples["request"]}, allow_nan=False))
    elif args.stream:
        print(review_stream(samples["request"], args.stream.read_text(encoding="utf8")))
    else:
        print(json.dumps({key: review(samples["request"], json.dumps(reply))
                          for key, reply in samples["replies"].items()}))
