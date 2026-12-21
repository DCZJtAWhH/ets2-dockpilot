"""Offline client contract tests with optional experiment dependencies."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

try:
    import httpx
    from PIL import Image

    from tools import astra_run
except ModuleNotFoundError as exc:
    if exc.name not in {"httpx", "PIL", "dotenv", "openai"}:
        raise
    raise unittest.SkipTest(str(exc)) from exc


def event_stream(*events):
    return httpx.Response(
        200,
        headers={"content-type": "text/event-stream"},
        text="".join(f"data: {json.dumps(event)}\n\n" for event in events),
    )


class RunExperiment(unittest.TestCase):
    def setUp(self):
        work = Path("build/astra-tests")
        work.mkdir(parents=True, exist_ok=True)
        temp = tempfile.TemporaryDirectory(dir=work)
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.env = self.root / ".env"
        self.env.write_text('base_url=https://example.invalid/v1\napi_key="test-secret"\nmodel=astra-preview')
        self.args = [str(self.root), "--env-file", str(self.env), "--sample", "627767341919/3714"]
        (self.root / "images").mkdir()
        Image.new("RGB", (1920, 1080)).save(self.root / "images/627767341919-3714.png")
        row = {
            "recording_id": "627767341919",
            "observation_id": 3714,
            "frame_us": 3,
            "captured_us": 2,
            "age_us": 2,
            "frame_age_us": 1,
            "rear_known": True,
            "connected": True,
            "paused": False,
            "truck_x_m": 103,
            "truck_y_m": 204,
            "truck_rad": 1,
            "trailer_x_m": 100,
            "trailer_y_m": 200,
            "trailer_rad": 0.7,
            "speed_mps": 0,
            "articulation_rad": 0.3,
            "survey": {"secret": "manual-answer"},
        }
        (self.root / "627767341919.jsonl").write_text(json.dumps(row))

    @patch("httpx.HTTPTransport.handle_request")
    def test_preview_uses_configuration_without_sending_or_disclosing_credentials(self, send):
        preview = astra_run.main(self.args)
        self.assertEqual(preview["model"], "astra-preview")
        self.assertEqual(preview["frames"], 1)
        self.assertNotIn("test-secret", json.dumps(preview))
        self.assertFalse((self.root / "calls.json").exists())
        send.assert_not_called()

    @patch("httpx.HTTPTransport.handle_request")
    def test_missing_credentials_and_plain_http_fail_before_sending(self, send):
        for url, key in [("https://example.invalid", ""), ("http://example.invalid", "test-secret")]:
            self.env.write_text(f"base_url={url}\napi_key={key}\nmodel=astra")
            with self.assertRaises(ValueError):
                astra_run.main([*self.args, "--send"])
        send.assert_not_called()

    @patch("httpx.HTTPTransport.handle_request")
    def test_timeout_is_recorded_without_retry(self, send):
        send.side_effect = httpx.ReadTimeout("timed out")
        summary = astra_run.main([*self.args, "--send"])
        self.assertEqual(summary["failures"], 1)
        call = json.loads((self.root / "calls.json").read_text())["calls"]["627767341919/3714"]
        self.assertEqual(call["status"], "timeout")
        self.assertIsNone(call["model"])
        send.assert_called_once()

    @patch("httpx.HTTPTransport.handle_request")
    def test_redirect_is_not_followed_or_logged(self, send):
        send.return_value = httpx.Response(307, headers={"location": "https://untrusted.invalid/new"})
        summary = astra_run.main([*self.args, "--send"])
        self.assertEqual(summary["failures"], 1)
        send.assert_called_once()
        log = (self.root / "calls.json").read_text()
        self.assertNotIn("untrusted.invalid", log)
        self.assertEqual(json.loads(log)["calls"]["627767341919/3714"]["status"], "error")

    @patch("httpx.HTTPTransport.handle_request")
    def test_timeout_while_reading_the_stream_is_recorded_without_retry(self, send):
        def interrupted():
            yield b'data: {"type":"response.output_text.delta","delta":"partial"}\n\n'
            raise httpx.ReadTimeout("timed out")

        send.return_value = httpx.Response(
            200, headers={"content-type": "text/event-stream"}, content=interrupted()
        )
        summary = astra_run.main([*self.args, "--send"])
        self.assertEqual(summary["failures"], 1)
        send.assert_called_once()
        log = json.loads((self.root / "calls.json").read_text())
        self.assertEqual(log["calls"]["627767341919/3714"]["status"], "timeout")

    @patch("httpx.HTTPTransport.handle_request")
    def test_truncated_stream_discards_partial_text_without_retry(self, send):
        send.return_value = event_stream(
            {"type": "response.output_text.delta", "delta": "partial", "sequence_number": 1}
        )
        summary = astra_run.main([*self.args, "--send"])
        send.assert_called_once()
        self.assertEqual(summary["failures"], 1)
        log = json.loads((self.root / "calls.json").read_text())
        call = log["calls"]["627767341919/3714"]
        self.assertEqual(call["status"], "error")
        self.assertIsNone(call["output"])

    @patch("httpx.HTTPTransport.handle_request")
    def test_explicit_send_uses_dotenv_and_keeps_labels_local(self, send):
        response = {
            "id": "resp_test",
            "object": "response",
            "status": "completed",
            "model": "astra-preview-01",
            "usage": {"input_tokens": 35, "output_tokens": 6, "total_tokens": 41},
            "output": [
                {
                    "type": "message",
                    "role": "assistant",
                    "status": "completed",
                    "content": [{"type": "output_text", "text": "{}"}],
                }
            ],
        }
        send.return_value = event_stream(
            {"type": "response.completed", "sequence_number": 1, "response": response}
        )
        astra_run.main([*self.args, "--send"])
        send.assert_called_once()
        request = send.call_args.args[0]
        self.assertEqual(str(request.url), "https://example.invalid/v1/responses")
        self.assertEqual(request.headers["Authorization"], "Bearer test-secret")
        data = json.loads(request.content)
        self.assertEqual(data["model"], "astra-preview")
        self.assertTrue(data["stream"])
        self.assertFalse(data["store"])
        content = data["input"][0]["content"]
        self.assertIn("truck_relative_m_rad", content[0]["text"])
        self.assertNotIn("manual-answer", content[0]["text"])
        self.assertNotIn("627767341919", content[0]["text"])
        self.assertTrue(content[1]["image_url"].startswith("data:image/png;base64,"))
        log = (self.root / "calls.json").read_text()
        self.assertNotIn("test-secret", log)
        call = json.loads(log)["calls"]["627767341919/3714"]
        self.assertEqual(json.loads(log)["usage"]["627767341919/3714"]["total_tokens"], 41)
        self.assertEqual((call["model"], call["status"], call["output"]), ("astra-preview-01", "ok", "{}"))
        self.assertIsNone(call["usd"])
        with self.assertRaises(FileExistsError):
            astra_run.main([*self.args, "--send"])
        send.assert_called_once()
