"""One corpus for the offline tool and the native transport double."""
import json
import math
import os
import subprocess
import sys
from pathlib import Path
import unittest

from tools import astra_plan

SAMPLES = json.loads(Path("tests/astra-protocol.json").read_text(encoding="utf8"))


def completed(raw):
    message = {"type": "message", "content": [{"type": "output_text", "text": raw}]}
    response = {"model": "gpt-6.3-astra", "status": "completed", "output": [message],
                "usage": {"input_tokens": 803, "output_tokens": 43}}
    return "data: " + json.dumps({"type": "response.completed", "response": response}) + "\n\n"


class PlanningProtocol(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        executable = os.environ.get("ASTRA_PROTOCOL_TEST")
        cls.native = None
        if executable:
            cls.native = subprocess.Popen([executable], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
            cls.addClassCleanup(cls.native.communicate)

    def check_native(self, stream, expected):
        if self.native:
            print(json.dumps({"stream": stream}), file=self.native.stdin, flush=True)
            self.assertEqual(self.native.stdout.readline().strip(), expected)

    def check_reply(self, answer, expected):
        raw = json.dumps(answer)
        self.assertEqual(astra_plan.review(SAMPLES["request"], raw), expected)
        self.check_native(completed(raw), expected)

    def test_planning_outcomes(self):
        for name, expected in (("reverse", "full"), ("pull", "full"), ("reposition", "full"),
                               ("align", "stage"), ("blind", "more_views"), ("blocked", "hold")):
            with self.subTest(name=name):
                self.check_reply(SAMPLES["replies"][name], expected)

    def test_local_arrival_calibration_controls_serialization_and_endpoint_rejection(self):
        limits = {"longitudinal_m": .12, "lateral_m": .09, "heading_rad": .03, "articulation_rad": .24}
        request = dict(SAMPLES["request"], arrival=limits)
        if self.native:
            print(json.dumps({"request": "initial", "strict_arrival": True}), file=self.native.stdin, flush=True)
            self.assertEqual(json.loads(self.native.stdout.readline()), request)

        full = SAMPLES["replies"]["reverse"]
        for field, value in (("x_m", .15), ("y_m", .13), ("heading_rad", .036), ("articulation_rad", .3)):
            with self.subTest(field=field):
                answer = dict(full, actions=[dict(full["actions"][0], **{field: value})])
                raw = json.dumps(answer)
                self.assertEqual(astra_plan.review(SAMPLES["request"], raw), "full")
                self.assertEqual(astra_plan.review(request, raw), "ASTRA_ENDPOINT")
                if self.native:
                    print(json.dumps({"stream": completed(raw), "strict_arrival": True}),
                          file=self.native.stdin, flush=True)
                    self.assertEqual(self.native.stdout.readline().strip(), "ASTRA_ENDPOINT")

    def test_read_only_transport_can_only_omit_the_target_for_stopped_replies(self):
        for name, expected in (("blind", "more_views"), ("blocked", "hold")):
            reply = dict(SAMPLES["replies"][name])
            del reply["target_id"]
            self.check_reply(reply, expected)

    def test_only_complete_versioned_plans_enter_review(self):
        full = SAMPLES["replies"]["reverse"]
        stage = SAMPLES["replies"]["align"]
        action = full["actions"][0]
        evidence = full["evidence"]
        cases = [
            ({"strategy": "reverse"}, "ASTRA_LEGACY"),
            (dict(full, version=True), "ASTRA_VERSION"),
            (dict(full, units=1), "ASTRA_UNITS"),
            (dict(full, view=True), "VIEW_LOST"),
            (dict(full, target_id="7"), "TARGET_CHANGED"),
            (dict(full, reason=1), "ASTRA_REASON"),
            (dict(full, version=0), "ASTRA_VERSION"),
            (dict(full, units="m,deg"), "ASTRA_UNITS"),
            (dict(full, frame="image"), "ASTRA_FRAME"),
            (dict(full, reference="axle"), "ASTRA_REFERENCE"),
            (dict(full, target_id=8), "TARGET_CHANGED"),
            (dict(full, view=2), "VIEW_LOST"),
            (dict(full, reason=" "), "ASTRA_REASON"),
            (dict(full, reason="\u3000"), "ASTRA_REASON"),
            (dict(stage, improvement="\u00a0"), "ASTRA_STAGE"),
            (dict(stage, recheck=["\u3000"]), "ASTRA_STAGE"),
            (dict(full, actions=[]), "ASTRA_ACTIONS"),
            (dict(full, actions=[{"direction": "forward"}]), "ASTRA_ACTION"),
            (dict(full, actions=[dict(action, direction="drive")]), "ASTRA_ACTION"),
            (dict(full, actions=[dict(action, x_m=float("inf"))]), "ASTRA_NUMBER"),
            (dict(full, actions=[dict(action, y_m=33)]), "ASTRA_RANGE"),
            (dict(full, actions=[dict(action, heading_rad=4)]), "ASTRA_RANGE"),
            (dict(full, actions=[dict(action, articulation_rad=1.15)]), "ASTRA_RANGE"),
            (dict(full, actions=[dict(action, y_m=.23)]), "ASTRA_ENDPOINT"),
            (dict(full, actions=[dict(action, heading_rad=.05)]), "ASTRA_ENDPOINT"),
            (dict(full, actions=[dict(action, articulation_rad=.48)]), "ASTRA_ENDPOINT"),
            (dict(stage, improvement=""), "ASTRA_STAGE"),
            (dict(stage, recheck=[]), "ASTRA_STAGE"),
            (dict(full, evidence=dict(evidence, front_rad=0)), "TARGET_CHANGED"),
            (dict(full, evidence=dict(evidence, conflict=True)), "ASTRA_EVIDENCE"),
            (dict(full, evidence=dict(evidence, unknown=[[1920, 0, 1, 1]])), "ASTRA_EVIDENCE"),
            (dict(full, evidence=dict(evidence, corners=[])), "ASTRA_EVIDENCE"),
            (dict(full, tolerance=100), "ASTRA_FIELDS"),
            (dict(full, actions=[dict(action, steer=1)]), "ASTRA_ACTION"),
        ]
        for field in full:
            cases.append(({k: v for k, v in full.items() if k != field}, "ASTRA_FIELDS"))
        for name in ("blocked", "blind"):
            stopped = SAMPLES["replies"][name]
            for field in ("actions", "key", "steering", "throttle", "brake"):
                cases.append(({**stopped, field: [action]}, "ASTRA_FIELDS"))
            cases.append((dict(stopped, reason="reverse now"), stopped["kind"]))
        for i, (reply, expected) in enumerate(cases):
            with self.subTest(case=i, expected=expected):
                self.check_reply(reply, expected)

    def test_only_a_single_complete_stream_counts(self):
        raw = json.dumps(SAMPLES["replies"]["reverse"])
        ok = completed(raw)
        partial = 'data: {"type":"response.output_text.delta","delta":"reverse"}\n\n'
        null_completion = 'data: {"type":"response.completed","response":null}\n\n'
        for stream, expected in [(null_completion + ok, "ASTRA_STREAM"), (partial, "ASTRA_STREAM"), (ok[:-1], "ASTRA_STREAM"),
                                 (ok.replace(', "output_tokens": 43', ''), "ASTRA_STREAM"),
                                 (ok.replace('"input_tokens": 803', '"input_tokens": -1'), "ASTRA_STREAM"),
                                 (ok + ok, "ASTRA_STREAM"), (ok + partial, "ASTRA_STREAM"),
                                 (ok.replace("response.completed", "response.incomplete"), "ASTRA_STREAM"),
                                 (ok.replace('"status": "completed"', '"status": "incomplete"'), "ASTRA_STREAM"),
                                 (partial + ok, "full"), (ok.replace("\n", "\r\n"), "full"),
                                 (completed("reverse now"), "ASTRA_JSON")]:
            with self.subTest(stream=stream[:60]):
                self.check_native(stream, expected)
                self.assertEqual(astra_plan.review_stream(SAMPLES["request"], stream), expected)

    def test_local_request_is_in_target_frame_and_includes_feedback(self):
        if not self.native:
            return
        for mode in ("initial", "arrived", "rejected", "unknown", "changed"):
            print(json.dumps({"request": mode}), file=self.native.stdin, flush=True)
            request = json.loads(self.native.stdout.readline())
            previous = request.pop("previous")
            self.assertEqual(dict(request, previous=None), SAMPLES["request"])
            if mode == "initial":
                self.assertIsNone(previous)
            elif mode == "arrived":
                self.assertEqual(previous, {"result": "arrived", "actual": [8, 0, 0, .25],
                                            "expected": [8, 1, 0, .2]})
            elif mode == "rejected":
                self.assertEqual(previous, {"result": "rejected", "action": 2,
                                            "reason": "BLOCKED", "conflict_m": [3, 5], "shortfall_m": .4})
            elif mode == "unknown":
                self.assertEqual(previous, {"result": "rejected", "action": 0, "reason": "PLAN_OBSERVATION",
                                            "conflict_m": None, "shortfall_m": None,
                                            "required_m": .8, "missing": ["rear_axle_angles"]})
            else:
                self.assertEqual(previous["failed_action"], ["reverse", 8, 1, 0, .2])
                self.assertEqual(previous["space_change"], {"occupied_added": 2, "occupied_removed": 1,
                                                            "unknown_added": 0, "unknown_removed": 3})

    def test_rotated_sdk_origin_in_request_and_feedback(self):
        if not self.native:
            return
        for mode in ("arrived", "rejected", "unknown"):
            with self.subTest(mode=mode):
                print(json.dumps({"request": mode, "sdk_offset": True}), file=self.native.stdin, flush=True)
                request = json.loads(self.native.stdout.readline())
                self.assertEqual(request["target"], [0, 0, 0])
                self.assertEqual(request["truck"], [9, 1, .25])
                self.assertEqual(request["trailer"], [7, 3, .643501109])
                self.assertEqual(request["yard"], [-5, 0, 0, 45, 32])
                self.assertEqual(request["obstacles"], [[-2, 5, 0, 2, 1]])
                self.assertEqual(request["unknown"], [[2, -9, 0, 1, 1]])
                self.assertEqual(request["limits"]["bodies"], [[False, 3, 0, 2, 1.25], [True, -3, 0, 6, 1.25]])
                previous = request["previous"]
                if mode == "arrived":
                    self.assertEqual(previous["expected"], [3, 1, 0, .2])
                    self.assertEqual(previous["actual"][:3], request["trailer"])
                    self.assertAlmostEqual(previous["actual"][3], -.3935011088)
                elif mode == "rejected":
                    self.assertEqual(previous, {"result": "rejected", "action": 2, "reason": "BLOCKED",
                                                "conflict_m": [-2, 5], "shortfall_m": .4})
                else:
                    self.assertEqual(previous, {"result": "rejected", "action": 0, "reason": "PLAN_OBSERVATION",
                                                "conflict_m": None, "shortfall_m": None,
                                                "required_m": .8, "missing": ["rear_axle_angles"]})

    def test_rotated_sdk_origin_in_decoded_actions_and_protocol_limits(self):
        if not self.native:
            return
        print(json.dumps({"request": "initial", "sdk_offset": True}), file=self.native.stdin, flush=True)
        request = json.loads(self.native.stdout.readline())
        align = SAMPLES["replies"]["align"]
        reverse = SAMPLES["replies"]["reverse"]
        cases = (
            (align, "stage", [99, 46, math.pi / 2 + .1, -.2]),
            (reverse, "full", [100, 35, math.pi / 2, 0]),
            (dict(align, actions=[dict(align["actions"][0], x_m=42)]), "ASTRA_RANGE", None),
            (dict(align, actions=[dict(align["actions"][0], x_m=-48)]), "stage",
             [99, -13, math.pi / 2 + .1, -.2]),
            # The protocol bounds the requested SDK pose. Validation separately
            # bounds the solved axle pose against the local target.
            (dict(reverse, actions=[dict(reverse["actions"][0], x_m=.17, y_m=-.21, heading_rad=.04)]),
             "full", [100.21, 35.17, math.pi / 2 + .04, 0]),
            (dict(reverse, actions=[dict(reverse["actions"][0], y_m=-.221)]), "ASTRA_ENDPOINT", None),
        )
        for reply, expected, world_stop in cases:
            with self.subTest(actions=reply["actions"], expected=expected):
                stream = completed(json.dumps(reply))
                self.assertEqual(astra_plan.review_stream(request, stream), expected)
                print(json.dumps({"stream": stream, "sdk_offset": True}), file=self.native.stdin, flush=True)
                result = self.native.stdout.readline().strip()
                if world_stop is None:
                    self.assertEqual(result, expected)
                else:
                    decoded = json.loads(result)
                    self.assertEqual(decoded["kind"], expected)
                    self.assertEqual(len(decoded["pose"]), len(world_stop))
                    for actual, value in zip(decoded["pose"], world_stop):
                        self.assertAlmostEqual(actual, value)

    def test_invalid_ground_masks_stop_before_transport(self):
        if not self.native:
            return
        for mask in ("missing", "size", "channels", "image"):
            with self.subTest(mask=mask):
                print(json.dumps({"mask": mask}), file=self.native.stdin, flush=True)
                self.assertEqual(self.native.stdout.readline().strip(), "ASTRA_INVALID")

    def test_model_hazards_need_same_class_current_pixel_evidence(self):
        if not self.native:
            return
        for hazards, expected in (("matching", "corroborated"), ("swapped", "unverified"),
                                  ("fixed", "unverified"), ("intrusion", "unverified"), ("hole", "unverified")):
            with self.subTest(hazards=hazards):
                print(json.dumps({"hazards": hazards}), file=self.native.stdin, flush=True)
                self.assertEqual(self.native.stdout.readline().strip(), expected)

    def test_ambiguous_or_nonfinite_action_is_rejected(self):
        raw = json.dumps(SAMPLES["replies"]["reverse"])
        for value, expected in [('0, "x_m": 1', "ASTRA_JSON"), ("1e999", "ASTRA_NUMBER"),
                                ("true", "ASTRA_NUMBER"), ("NaN", "ASTRA_NUMBER")]:
            with self.subTest(value=value):
                malformed = raw.replace('"x_m": 0', '"x_m": ' + value)
                self.check_native(completed(malformed), expected)
                self.assertEqual(astra_plan.review(SAMPLES["request"], malformed), expected)

    def test_offline_prompt_includes_the_request_without_reference_answers(self):
        result = subprocess.run([sys.executable, "-B", "-m", "tools.astra_plan",
                                 "tests/astra-protocol.json", "--input"], capture_output=True, encoding="utf8")
        self.assertEqual(result.returncode, 0, result.stderr)
        preview = json.loads(result.stdout)
        self.assertEqual(preview["request"], SAMPLES["request"])
        self.assertNotIn("replies", preview)
        for token in ("full", "stage", "hold", "more_views", "articulation_rad", "trailer_sdk"):
            self.assertIn(token, preview["prompt"])


if __name__ == "__main__":
    unittest.main()
