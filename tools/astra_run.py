"""Explicitly opt in to evaluating selected Lyon frames with the Responses API."""

import argparse
import base64
import io
import json
import sys
import time
from pathlib import Path
from urllib.parse import urlsplit

import httpx
from dotenv import dotenv_values
from openai import APIError, APITimeoutError, OpenAI
from PIL import Image

from tools.astra import ROOT, observations, sample_tasks, telemetry


def configuration(path):
    values = dotenv_values(path, encoding="utf-8-sig", interpolate=False)
    config = {key.lower(): (value or "").strip() for key, value in values.items()}
    for key in ("base_url", "model"):
        if not config.get(key):
            raise ValueError(f"missing .env setting: {key}")
    url = urlsplit(config["base_url"])
    if not url.hostname or url.username or url.password or url.query or url.fragment:
        raise ValueError("invalid base_url")
    if url.scheme != "https" and not (
        url.scheme == "http" and url.hostname in ("localhost", "127.0.0.1", "::1")
    ):
        raise ValueError("base_url requires HTTPS outside localhost")
    return config


def image_data(path):
    with Image.open(path, formats=["PNG"]) as image:
        if image.size not in ((1920, 1080), (3840, 2160)):
            raise ValueError("expected a 1080p or 4K frame")
        pixels = image.convert("RGB").resize((1920, 1080), Image.Resampling.BOX)
    pixels.info.clear()
    buffer = io.BytesIO()
    pixels.save(buffer, format="PNG")
    return "data:image/png;base64," + base64.b64encode(buffer.getvalue()).decode("ascii")


def inputs(root, selected):
    frames = {}
    for recording, task in sample_tasks().items():
        ids = {int(i) for i in task["scenes"] if not selected or f"{recording}/{i}" in selected}
        if not ids:
            continue
        for key, row in observations(root, recording, ids).items():
            image = image_data(root / "images" / f"{recording}-{key}.png")
            frames[f"{recording}/{key}"] = (telemetry(row), image)
    if selected and set(selected) != frames.keys():
        raise ValueError("unknown sample")
    return frames


def request_response(client, model, content):
    with client.responses.create(
        model=model, store=False, stream=True, input=[{"role": "user", "content": content}]
    ) as events:
        for event in events:
            if event.type == "response.completed":
                return event.response
            if event.type in ("error", "response.failed", "response.incomplete"):
                break
    return None


def analyze_frame(client, model, prompt, pose, image):
    content = [
        {"type": "input_text", "text": prompt + "\n" + json.dumps(pose, allow_nan=False)},
        {"type": "input_image", "image_url": image, "detail": "high"},
    ]
    start = time.monotonic()
    call = {"frames": 1, "model": None, "usd": None, "status": "error", "output": None}
    usage = None
    try:
        response = request_response(client, model, content)
        if response is not None:
            call["model"] = response.model
            if response.usage:
                usage = response.usage.model_dump()
            if response.status == "completed" and response.model:
                call.update(status="ok", output=response.output_text)
    except (APITimeoutError, httpx.TimeoutException):
        call["status"] = "timeout"
    except (APIError, httpx.RequestError, json.JSONDecodeError):
        pass
    call["ms"] = round((time.monotonic() - start) * 1000)
    return call, usage


def run(root, config, frames):
    if not config.get("api_key"):
        raise ValueError("missing .env setting: api_key")
    prompt = Path(__file__).with_name("astra-prompt.txt").read_text(encoding="utf8")
    log = {"source": "real", "requested_model": config["model"], "calls": {}, "usage": {}}
    path = root / "calls.json"
    with OpenAI(
        base_url=config["base_url"],
        api_key=config["api_key"],
        max_retries=0,
        timeout=120,
        http_client=httpx.Client(follow_redirects=False),
    ) as client:
        with path.open("x", encoding="utf8") as out:
            json.dump(log, out)
        for key, (pose, image) in frames.items():
            call, usage = analyze_frame(client, config["model"], prompt, pose, image)
            log["calls"][key] = call
            log["usage"][key] = usage
            temp = path.with_suffix(".json.tmp")
            temp.write_text(json.dumps(log), encoding="utf8")
            temp.replace(path)
            print(f"{key} {call['status']} {call['ms']} ms", file=sys.stderr, flush=True)
            if call["status"] == "error":
                break
    failures = sum(call["status"] != "ok" for call in log["calls"].values())
    return {"calls": len(log["calls"]), "failures": failures, "log": str(path)}


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("root", type=Path)
    parser.add_argument("--env-file", type=Path, default=ROOT / ".env")
    parser.add_argument(
        "--send", action="store_true", help="send the selected frames once and save calls.json"
    )
    parser.add_argument("--sample", action="append", help="RECORDING/OBSERVATION (default: all samples)")
    args = parser.parse_args(argv)
    config = configuration(args.env_file)
    frames = inputs(args.root, args.sample)
    if args.send:
        return run(args.root, config, frames)
    return {"model": config["model"], "frames": len(frames), "key_present": bool(config.get("api_key"))}


if __name__ == "__main__":
    try:
        result = main(sys.argv[1:])
        print(json.dumps(result))
        if result.get("failures"):
            sys.exit(1)
    except (OSError, ValueError) as error:
        sys.exit(str(error))
