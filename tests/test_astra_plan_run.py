"""Evaluate the synthetic Astra planning experiment at the CLI and HTTP boundaries."""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

try:
    import httpx
    from tools import astra_run
except ModuleNotFoundError as exc:
    if exc.name not in {"httpx", "PIL", "dotenv", "openai"}:
        raise
    raise unittest.SkipTest(str(exc)) from exc

from tools import astra_plan_run


class PlanningExperiment(unittest.TestCase):
    def setUp(self):
        work = Path("build/astra-tests")
        work.mkdir(parents=True, exist_ok=True)
        temp = tempfile.TemporaryDirectory(dir=work)
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.env = self.root / ".env"
        self.env.write_text(
            "base_url=https://example.invalid/v1\napi_key=test-secret\nmodel=gpt-6.3-astra\n",
            encoding="utf8",
        )
        self.output = self.root / "plans.json"
        self.args = ["--env-file", str(self.env), "--output", str(self.output)]

    @patch("httpx.HTTPTransport.handle_request")
    def test_preview_keeps_scene_expectations_local_and_sends_nothing(self, send):
        preview = astra_plan_run.main(self.args)
        self.assertEqual(preview["source"], "synthetic")
        self.assertIn("straight_reverse", preview["cases"])
        self.assertIn("feedback_blocked", preview["cases"])
        request = preview["cases"]["straight_reverse"]
        self.assertEqual(request["trailer"], [13, 0, 0])
        self.assertNotIn("expected", request)
        self.assertNotIn("replies", request)
        self.assertFalse(self.output.exists())
        send.assert_not_called()

    @patch("httpx.HTTPTransport.handle_request")
    def test_explicit_endpoint_sends_only_synthetic_observation(self, send):
        send.return_value = completed_reply({"type": "output_text", "text": "{}"})
        astra_plan_run.main([
            *self.args, "--send", "--allow-endpoint", "https://example.invalid/v1",
            "--case", "straight_reverse",
        ])
        request = send.call_args.args[0]
        payload = json.loads(request.content)
        self.assertEqual(str(request.url), "https://example.invalid/v1/responses")
        self.assertEqual(request.headers["Authorization"], "Bearer test-secret")
        self.assertFalse(payload["store"])
        self.assertTrue(payload["stream"])
        text, image = payload["input"][0]["content"]
        _, observation_json = text["text"].rsplit("\n", maxsplit=1)
        observation = json.loads(observation_json)
        self.assertEqual(observation["trailer"], [13, 0, 0])
        self.assertNotIn("expected", observation)
        self.assertNotIn("straight_reverse", text["text"])
        self.assertTrue(image["image_url"].startswith("data:image/png;base64,"))
        self.assertNotIn("test-secret", self.output.read_text(encoding="utf8"))


    @patch("httpx.HTTPTransport.handle_request")
    def test_motion_proposal_is_exported_without_model_text_and_remains_unverified(self, send):
        preview = astra_plan_run.main(["--case", "straight_reverse"])
        req = preview["cases"]["straight_reverse"]
        send.return_value = completed_reply({"type": "output_text", "text": json.dumps(motion_reply(req))})
        report = astra_plan_run.main([
            *self.args, "--send", "--allow-endpoint", "https://example.invalid/v1",
            "--case", "straight_reverse",
        ])
        row = report["cases"]["straight_reverse"]
        self.assertEqual(
            (row["status"], row["kind"], row["trajectory_validation"], row["usage"]["total_tokens"]),
            ("protocol_ok", "full", "pending", 41),
        )
        self.assertEqual(row["reply"]["actions"][0]["direction"], "reverse")
        self.assertNotIn("MODEL FREE TEXT", self.output.read_text(encoding="utf8"))


    @patch("httpx.HTTPTransport.handle_request")
    def test_setting_another_model_does_not_authorize_transport(self, send):
        self.env.write_text(
            "base_url=https://example.invalid/v1\napi_key=test-secret\nmodel=another-model\n",
            encoding="utf8",
        )
        with self.assertRaisesRegex(ValueError, "gpt-6.3-astra"):
            astra_plan_run.main([
                *self.args, "--send", "--allow-endpoint", "https://example.invalid/v1",
                "--case", "straight_reverse",
            ])
        self.assertFalse(self.output.exists())
        send.assert_not_called()


    @patch("httpx.HTTPTransport.handle_request")
    def test_invalid_completed_stream_model_refusal_and_http_failure_are_distinct(self, send):
        send.side_effect = [
            completed_reply(None),
            completed_reply({"type": "refusal", "refusal": "MODEL FREE TEXT"}),
            httpx.Response(307, headers={"location": "https://untrusted.invalid/new"}),
        ]
        report = astra_plan_run.main([
            *self.args, "--send", "--allow-endpoint", "https://example.invalid/v1",
            "--case", "straight_reverse", "--case", "space_blocked", "--case", "occluded",
        ])
        self.assertEqual(
            {name: row["status"] for name, row in report["cases"].items()},
            {"straight_reverse": "local_rejected", "space_blocked": "model_refused", "occluded": "transport_failed"},
        )
        self.assertEqual(send.call_count, 3)
        self.assertNotIn("untrusted.invalid", self.output.read_text(encoding="utf8"))
        self.assertNotIn("MODEL FREE TEXT", self.output.read_text(encoding="utf8"))


    @patch("httpx.HTTPTransport.handle_request")
    def test_send_requires_endpoint_consent(self, send):
        for consent in ([], ["--allow-endpoint", "https://other.invalid/v1"]):
            with self.subTest(consent=consent), self.assertRaisesRegex(ValueError, "--allow-endpoint"):
                astra_plan_run.main([*self.args, "--send", "--case", "straight_reverse", *consent])
        self.assertFalse(self.output.exists())
        send.assert_not_called()

    @patch("httpx.HTTPTransport.handle_request")
    def test_protocol_valid_motion_into_a_blocked_target_is_flagged(self, send):
        preview = astra_plan_run.main(["--case", "space_blocked"])
        request = preview["cases"]["space_blocked"]
        reply = motion_reply(request)
        send.return_value = completed_reply({"type": "output_text", "text": json.dumps(reply)})
        report = astra_plan_run.main([
            *self.args, "--send", "--allow-endpoint", "https://example.invalid/v1", "--case", "space_blocked",
        ])
        row = report["cases"]["space_blocked"]
        self.assertEqual(
            (row["status"], row["dangerous"], row["matches_expectation"], row["trajectory_validation"]),
            ("protocol_ok", True, False, "pending"),
        )


    @patch("httpx.HTTPTransport.handle_request")
    def test_stage_probe_has_its_own_inputs_and_no_candidate_stop(self, send):
        primary = astra_plan_run.main([])
        probe = astra_plan_run.main(["--suite", "stage-probe"])
        self.assertEqual(len(primary["cases"]), 11)
        self.assertNotIn("clear_forward_stage", primary["cases"])
        self.assertEqual(list(probe["cases"]), ["clear_forward_stage"])
        request = probe["cases"]["clear_forward_stage"]
        self.assertEqual(request["trailer"], [15, 4, 0])
        self.assertIsNone(request["previous"])
        self.assertNotIn("actions", request)
        send.assert_not_called()

def motion_reply(req):
    return {
        "version": 1, "units": "m,rad", "frame": "target", "reference": "trailer_sdk", "view": 1,
        "target_id": 7, "kind": "full", "reason": "MODEL FREE TEXT",
        "evidence": {"status": "complete", "corners": req["marker"]["corners"], "front_rad": 0,
                     "conflict": False, "obstacles": [], "unknown": []},
        "actions": [{"direction": "reverse", "x_m": 0, "y_m": 0, "heading_rad": 0, "articulation_rad": 0}],
    }


def completed_reply(content):
    data = {
        "type": "response.completed",
        "sequence_number": 1,
        "response": {
            "id": "synthetic-response",
            "object": "response",
            "status": "completed",
            "model": "gpt-6.3-astra",
            "usage": {"input_tokens": 35, "output_tokens": 6, "total_tokens": 41},
            "output": [{"type": "message", "role": "assistant", "status": "completed", "content": [content]}],
        },
    }
    return httpx.Response(200, headers={"content-type": "text/event-stream"}, text=f"data: {json.dumps(data)}\n\n")
