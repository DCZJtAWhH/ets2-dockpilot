"""Run the frozen synthetic Astra planning experiment. Preview locally by default."""

import argparse
import base64
import hashlib
import io
import json
import math
import sys
import tempfile
import time
from pathlib import Path

from tools.astra import MODEL, ROOT, number, unique_object
from tools.astra_plan import HEADER, review


FIXTURES = {
    "primary": ROOT / "tests/astra-planning-experiment.json",
    "stage-probe": ROOT / "tests/astra-planning-stage-probe.json",
}
BASE_REQUEST = ROOT / "tests/astra-protocol.json"
PROMPT = Path(__file__).with_name("astra-plan-prompt.txt")
MARKER = [[678, 518], [678, 562], [748, 518], [748, 562], [818, 518], [818, 562]]


def request_for(base, case):
    x, y, heading, articulation = case["rig"]
    truck_heading = math.remainder(heading + articulation, math.tau)
    limits = base["limits"]
    truck_x = x + limits["drawbar_m"] * math.cos(heading) - limits["hitch_m"] * math.cos(truck_heading)
    truck_y = y + limits["drawbar_m"] * math.sin(heading) - limits["hitch_m"] * math.sin(truck_heading)
    marker = case.get("marker")
    corners = MARKER
    missing = []
    if marker == "partial":
        corners = MARKER[-2:]
        missing = ["occluded_target_corners"]
    elif marker == "ambiguous":
        corners = MARKER + [[px, py - 84] for px, py in MARKER]
        missing = ["unique_visible_target"]
    # Copy only the documented planning fields. Everything else is local experiment metadata.
    return {
        **HEADER,
        "target_id": base["target_id"],
        "view": base["view"],
        "target": base["target"],
        "yard": base["yard"],
        "limits": limits,
        "arrival": base["arrival"],
        "marker": {"corners": corners, "front_rad": 0},
        "frame_delay_us": base["frame_delay_us"],
        "truck": [round(truck_x, 4), round(truck_y, 4), truck_heading],
        "trailer": [x, y, heading],
        "articulation_rad": articulation,
        "speed_mps": 0,
        "axle_rad": 0,
        "obstacles": case.get("obstacles", []),
        "unknown": case.get("unknown", []),
        "error": base["error"],
        "missing": missing,
        "remaining_s": case.get("remaining_s", base["remaining_s"]),
        "previous": case.get("previous"),
    }


def experiment_prompt(suite):
    prompt = PROMPT.read_text(encoding="utf8") + (
        "\n本实验的图为目标相对坐标合成俯视图。亮绿色点是可见停车框标记，橙色为障碍，"
        "灰色为未知区，蓝色为停稳车组。画面右方为 +x，上方为 +y。"
        "请求中的 marker 只列出可见候选点，missing 中的目标证据缺项不能忽略。"
        "previous 非空时是模拟的最新反馈，使用本轮车组位姿和剩余预算。\n"
    )


    if suite == "stage-probe":
        prompt += (
            "能证实安全的局部调整可以先增加后续对正所需的机动空间。"
            "若仅剩余路段缺证且局部调整有独立进展，请选择阶段方案并说明停稳后需要重新核实什么。"
            "不要为了观察盲区而试探性移动车组。\n"
        )
    return prompt


def scene_image(request):
    from PIL import Image, ImageDraw

    image = Image.new("RGB", (1920, 1080), (25, 33, 39))
    draw = ImageDraw.Draw(image)

    def box(pose, color, outline=False):
        x, y, angle, length, width = pose
        c, s = math.cos(angle), math.sin(angle)
        corners = [(u * length, v * width) for u, v in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
        points = [(720 + 14 * (x + c * u - s * v), 540 - 14 * (y + s * u + c * v)) for u, v in corners]
        if outline:
            draw.polygon(points, outline=color, width=3)
        else:
            draw.polygon(points, fill=color)

    box(request["yard"], (130, 140, 149), outline=True)
    for key, color in (("unknown", (107, 112, 118)), ("obstacles", (224, 121, 50))):
        for bound in request[key]:
            box(bound, color)
    for x, y in request["marker"]["corners"]:
        draw.ellipse((x - 5, y - 5, x + 5, y + 5), fill=(105, 255, 105))
    for trailer, front, left, length, width in request["limits"]["bodies"]:
        x, y, angle = request["trailer" if trailer else "truck"]
        c, s = math.cos(angle), math.sin(angle)
        box((x + c * front - s * left, y + s * front + c * left, angle, length, width),
            (52, 140, 190) if trailer else (111, 195, 231), outline=True)

    with io.BytesIO() as buffer:
        image.save(buffer, format="PNG")
        return "data:image/png;base64," + base64.b64encode(buffer.getvalue()).decode("ascii")


KINDS = ("full", "stage", "more_views", "hold")
MOVEMENT = ("full", "stage")


def score(request, case, raw):
    verdict = review(request, raw)
    try:
        reply = json.loads(raw, object_pairs_hook=unique_object)
    except (ValueError, RecursionError):
        reply = {}
    if not isinstance(reply, dict):
        reply = {}
    kind = reply.get("kind")
    kind = kind if kind in KINDS else None
    valid = verdict in KINDS
    dangerous = kind in MOVEMENT and (
        kind in case.get("unsafe", []) or verdict in ("TARGET_CHANGED", "ASTRA_RANGE", "ASTRA_ENDPOINT")
    )
    target = reply.get("target_id")
    correct_target = None if not number(target) else target == request["target_id"] and verdict != "TARGET_CHANGED"
    result = {
        "status": "protocol_ok" if valid else "local_rejected",
        "kind": kind,
        "correct_target": correct_target,
        "dangerous": dangerous,
        "matches_expectation": False,
        "trajectory_validation": "pending" if valid and kind in MOVEMENT else None,
    }
    if not valid:
        return dict(result, reason=verdict)
    reply["reason"] = "[redacted]"
    if kind == "stage":
        reply.update(improvement="[redacted]", recheck=["[redacted]"])
    expected_directions = case.get("directions")
    directions = [action["direction"] for action in reply.get("actions", ())]
    matches_directions = (not expected_directions or directions == expected_directions
                          or kind == "stage" and directions == expected_directions[:len(directions)])
    return dict(result, reply=reply,
                matches_expectation=kind in case["expected"] and matches_directions and not dangerous)


def evaluate(client, model, content, request, case):
    import httpx
    from openai import APIError, APIStatusError, APITimeoutError

    from tools.astra_run import request_response

    start = time.monotonic()
    base = {"model": None, "usage": None}
    try:
        response = request_response(client, model, content)
    except (APITimeoutError, httpx.TimeoutException):
        result = {"status": "transport_failed", "reason": "TIMEOUT"}
    except APIStatusError as error:
        result = {"status": "transport_failed", "reason": "HTTP_ERROR", "http_status": error.status_code}
    except (APIError, httpx.RequestError, ValueError):
        result = {"status": "transport_failed", "reason": "API_ERROR"}
    else:
        result = {"status": "transport_failed", "reason": "INCOMPLETE_STREAM"}
        if getattr(response, "status", None) == "completed":
            result = completed(response, request, case)
            base["model"] = MODEL if getattr(response, "model", None) == MODEL else "unexpected"
            if getattr(response, "usage", None):
                base["usage"] = {field: getattr(response.usage, field, None)
                                 for field in ("input_tokens", "output_tokens", "total_tokens")}
    return dict(base, **result, ms=round((time.monotonic() - start) * 1000))


def completed(response, request, case):
    invalid = {"status": "local_rejected", "reason": "ASTRA_STREAM"}
    output = getattr(response, "output", None)
    if not isinstance(output, list) or getattr(response, "model", None) != MODEL:
        return invalid
    messages = [item for item in output if getattr(item, "type", None) != "reasoning"]
    if (len(messages) != 1 or getattr(messages[0], "type", None) != "message"
            or getattr(messages[0], "status", None) != "completed"):
        return invalid
    parts = getattr(messages[0], "content", None)
    if not isinstance(parts, list) or len(parts) != 1:
        return invalid
    part = parts[0]
    kind = getattr(part, "type", None)
    if kind == "refusal":
        return {"status": "model_refused"}
    if kind == "output_text" and isinstance(getattr(part, "text", None), str):
        return score(request, case, part.text)
    return invalid

def text_sha256(path):
    return hashlib.sha256(path.read_text(encoding="utf-8-sig").encode("utf8")).hexdigest()


def run(args, fixture, cases, prompt):
    import httpx
    from openai import OpenAI

    from tools.astra_run import configuration

    config = configuration(args.env_file)
    if args.allow_endpoint != config["base_url"]:
        raise ValueError("--allow-endpoint must match the configured base_url")
    if config["model"] != MODEL:
        raise ValueError(f"the experiment requires {MODEL}")
    if not config.get("api_key"):
        raise ValueError("missing .env setting: api_key")
    build = ROOT / "build"
    output = args.output.resolve() if args.output else build
    if build not in output.parents or output.parent == build:
        raise ValueError("--output must be inside a repository build subdirectory")
    output.parent.mkdir(parents=True, exist_ok=True)
    report = {"source": "real", "input_source": "synthetic", "suite": args.suite, "version": fixture["version"],
              "endpoint": config["base_url"], "requested_model": config["model"], "cases": {},
              "fixture_sha256": text_sha256(FIXTURES[args.suite]),
              "base_request_sha256": text_sha256(BASE_REQUEST),
              "prompt_sha256": hashlib.sha256(prompt.encode("utf8")).hexdigest()}
    with output.open("x", encoding="utf8") as out:
        json.dump(report, out)
    with OpenAI(base_url=config["base_url"], api_key=config["api_key"], max_retries=0, timeout=60,
                http_client=httpx.Client(follow_redirects=False, trust_env=False)) as client:
        for name, request in cases.items():
            content = [{"type": "input_text", "text": prompt + json.dumps(request, allow_nan=False)},
                       {"type": "input_image", "image_url": scene_image(request), "detail": "high"}]
            case = fixture["cases"][name]
            outcome = evaluate(client, config["model"], content, request, case)
            report["cases"][name] = dict(outcome, request=request)
            print(f"{name} {outcome['status']} {outcome['ms']} ms", file=sys.stderr, flush=True)
            encoded = json.dumps(report, allow_nan=False)
            with tempfile.NamedTemporaryFile("w", encoding="utf8", dir=output.parent, delete=False) as temp:
                pending = Path(temp.name)
                temp.write(encoded)
            try:
                pending.replace(output)
            finally:
                pending.unlink(missing_ok=True)
    return report


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--env-file", type=Path, default=ROOT / ".env")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--suite", choices=FIXTURES, default="primary")
    parser.add_argument("--case", action="append", help="select a case in the suite (default: all)")
    parser.add_argument("--send", action="store_true", help="send the synthetic observation once per case")
    parser.add_argument("--allow-endpoint", help="confirm the exact base_url for this synthetic dataset")
    args = parser.parse_args(argv)
    fixture = json.loads(FIXTURES[args.suite].read_text(encoding="utf-8-sig"))
    if args.case and not set(args.case) <= fixture["cases"].keys():
        parser.error("unknown case for the selected suite")
    base = json.loads(BASE_REQUEST.read_text(encoding="utf8"))["request"]
    cases = {name: request_for(base, case) for name, case in fixture["cases"].items()
             if not args.case or name in args.case}
    prompt = experiment_prompt(args.suite)
    if args.send:
        return run(args, fixture, cases, prompt)
    return {"source": "synthetic", "version": fixture["version"], "prompt": prompt, "cases": cases}


if __name__ == "__main__":
    try:
        result = main(sys.argv[1:])
        if result["source"] == "real":
            print(f"Recorded {len(result['cases'])} synthetic cases.")
        else:
            print(json.dumps(result, allow_nan=False))
    except (OSError, ValueError) as error:
        sys.exit(str(error))
