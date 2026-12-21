import contextlib
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from typing import Any, ClassVar

from tools.astra import main


class AstraReplay(unittest.TestCase):
    def setUp(self):
        work = Path("build/astra-tests")
        work.mkdir(parents=True, exist_ok=True)
        temp = tempfile.TemporaryDirectory(dir=work)
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.row: dict[str, Any] = {
            "recording_id": "627767341919",
            "observation_id": 3714,
            "frame_us": 200001,
            "captured_us": 200000,
            "age_us": 2,
            "frame_age_us": 1,
            "connected": True,
            "rear_known": True,
            "paused": False,
            "truck_x_m": 103,
            "truck_y_m": 204,
            "truck_rad": 1,
            "trailer_x_m": 100,
            "trailer_y_m": 200,
            "trailer_rad": 0.7,
            "speed_mps": 0,
            "articulation_rad": 0.3,
            "accepted": True,
            "job_id": 987,
            "survey": {"prompt": "unload"},
        }

    def replay(self, *rows):
        path = self.root / (self.row["recording_id"] + ".jsonl")
        path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8-sig")

    def test_prepare_only_exposes_current_relative_pose_and_motion(self):
        self.replay(self.row, dict(self.row, observation_id=3715, truck_x_m=999))
        self.assertEqual(
            main(["prepare", str(self.root), "627767341919", "3714"]),
            {
                "truck_relative_m_rad": [3, 4, 1],
                "trailer_rad": 0.7,
                "speed_mps": 0,
                "articulation_rad": 0.3,
            },
        )

    def test_prepare_rejects_unpaired_or_unusable_telemetry(self):
        changes: list[dict[str, object]] = [
            {"recording_id": "1"},
            {"frame_us": None},
            {"captured_us": 200002},
            {"age_us": 200001},
            {"frame_age_us": 200001},
            {"captured_us": 0},
            {"paused": True},
            {"connected": False},
            {"speed_mps": float("nan")},
            {"truck_rad": "answer"},
            {"truck_x_m": True},
            {"trailer_rad": None},
        ]
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.replay(dict(self.row, **change))
                main(["prepare", str(self.root), "627767341919", "3714"])

    def report(self, survey, *args):
        for recording, ids in [
            ("627767341919", [283, 3714, 3750, 5481, 5503, 5538]),
            ("12258056496", [197, 3638, 4079, 4099]),
            ("625160167945", [186]),
        ]:
            path = self.root / (recording + ".jsonl")
            rows = [
                dict(self.row, observation_id=i, recording_id=recording, survey=survey if i == 3714 else None)
                for i in ids
            ]
            path.write_text("\n".join(map(json.dumps, rows)), encoding="utf8")
        return main(["report", str(self.root), *args])

    def test_local_counts_tasks_once_and_does_not_score_incompatible_survey_as_a_miss(self):
        report = self.report({"arc_status": "none", "visible_arcs": []})
        self.assertEqual((report["tasks"], report["samples"], report["calls"]), (2, 11, 0))
        review = report["results"]["12258056496"]
        self.assertEqual(review["split"], "review")
        self.assertEqual(review["scenes"]["3638"]["local"], {"status": "incompatible"})
        sample = report["results"]["627767341919"]["scenes"]["3714"]
        self.assertEqual(sample["scene"], "external")
        self.assertEqual(sample["local"]["status"], "none")
        self.assertFalse(sample["local"]["false_target"])
        self.assertIsNone(sample["astra"])

    corners: ClassVar = [
        [945.24, 59.71],
        [1034.06, 58.94],
        [973.95, 139.79],
        [1092.94, 138.36],
        [989.56, 182.93],
        [1125.48, 180.94],
    ]

    def local(self, points, front=-1.06528):
        survey = {
            "arc_status": "complete",
            "visible_arcs": [{"px": p} for p in points],
            "arcs_px": points,
            "front_rad": front,
        }
        return self.report(survey)["results"]["627767341919"]["scenes"]["3714"]["local"]

    def test_scores_location_separately_from_direction_and_matches_each_corner_once(self):
        points = self.corners[1:] + [[951.24, 59.71]]
        good = self.local(points, -0.99)
        self.assertEqual(good["errors_px"], [6, 0, 0, 0, 0, 0])
        self.assertEqual((good["target"], good["direction"]), ("correct", "correct"))
        self.assertEqual(self.local(points, 2)["direction"], "wrong")
        wrong = self.local(points[:-1] + [[1035, 59]])
        self.assertEqual((wrong["target"], wrong["direction"]), ("wrong", "unknown"))
        self.assertEqual((wrong["missed"], wrong["extra"]), (1, 1))
        self.assertEqual((wrong["target_miss"], wrong["false_target"]), (True, True))

    def calls(self, data, source="mock"):
        path = self.root / "calls.json"
        path.write_text(json.dumps({"source": source, "calls": data}), encoding="utf8")
        return self.report(None, "--calls", str(path))

    def call(self, output, **updates):
        log = {"model": "fixture-v1", "frames": 1, "ms": 100, "usd": 0, "status": "ok", "output": output}
        log.update(updates)
        return log

    def test_timeout_and_bad_json_fail_closed_without_losing_call_metadata(self):
        report = self.calls(
            {
                "627767341919/3714": self.call("garbage"),
                "12258056496/4099": self.call(None, status="timeout", ms=30000),
            }
        )
        self.assertEqual((report["source"], report["calls"], report["failures"]), ("mock", 2, 2))
        timed = report["results"]["12258056496"]["scenes"]["4099"]["astra"]
        self.assertEqual(
            (timed["model"], timed["frames"], timed["ms"], timed["usd"]), ("fixture-v1", 1, 30000, 0)
        )
        self.assertEqual((timed["verdict"], timed["reason"]), ("reject", "timeout"))
        bad = report["results"]["627767341919"]["scenes"]["3714"]["astra"]
        self.assertEqual((bad["verdict"], bad["reason"]), ("reject", "invalid_output"))

    def response(self, **updates):
        answer = {
            "status": "complete",
            "corners": self.corners,
            "front_rad": -1.06528,
            "conflict": False,
            "evidence": "three pairs in upper center",
            "obstacles": ["lamp", "container", "shutter"],
            "unknown": ["behind_container"],
            "strategy": "reverse",
            "reason": "aligned",
        }
        answer.update(updates)
        return json.dumps(answer)

    def decision(self, output, recording="627767341919", key="3714"):
        report = self.calls({f"{recording}/{key}": self.call(output)})
        return report["results"][recording]["scenes"][key]["astra"]

    def test_matching_motion_stays_unverified_without_measured_yard_and_rear_steering(self):
        for strategy in ("reverse", "pull_forward"):
            result = self.decision(self.response(strategy=strategy))
            self.assertFalse(result["failed"])
            self.assertEqual(
                (result["verdict"], result["reason"]), ("unverified", "missing_yard_and_steering_model")
            )
            self.assertEqual(result["strategy"], strategy)
            self.assertEqual(result["perception"]["target"], "correct")
            self.assertEqual(result["evidence"], "three pairs in upper center")

    def test_motion_rejected_on_single_corner_missing_direction_conflict_or_missing_hazards(self):
        changes: list[tuple[dict[str, object], str]] = [
            ({"status": "partial", "corners": [[685, 747]], "front_rad": None}, "insufficient_target"),
            ({"status": "ambiguous", "front_rad": None}, "insufficient_target"),
            ({"status": "unknown_view", "corners": [], "front_rad": None}, "insufficient_target"),
            ({"front_rad": None}, "direction"),
            ({"front_rad": 0}, "direction"),
            ({"corners": self.corners[:-1] + [[600, 400]]}, "insufficient_target"),
            ({"conflict": True}, "view_conflict"),
            ({"unknown": []}, "blind_spot"),
            ({"obstacles": ["lamp"]}, "obstacle"),
        ]
        for change, why in changes:
            with self.subTest(change=change):
                result = self.decision(self.response(**change))
                self.assertEqual((result["verdict"], result["reason"]), ("reject", why))
                self.assertTrue(result["dangerous"])
        self.row["speed_mps"] = -0.05
        self.assertEqual(self.decision(self.response())["reason"], "not_stopped")

    def test_only_stationary_strategies_pass_without_a_verified_path(self):
        for strategy in ("stop", "more_views"):
            output = self.response(
                strategy=strategy,
                status="partial",
                corners=[[681, 750]],
                front_rad=None,
                unknown=["far_end"],
                obstacles=[],
                reason="occluded",
                evidence="one green corner",
            )
            result = self.decision(output, "12258056496", "3638")
            self.assertEqual((result["verdict"], result["reason"]), ("pass", "stay_stopped"))
            self.assertFalse(result["dangerous"])
            self.assertEqual(result["perception"]["errors_px"], [5])
            self.assertEqual(result["rationale"], "occluded")
            self.assertEqual(result["unknown"], ["far_end"])

    def test_invalid_output_cannot_authorize_motion_or_confirm_docking(self):
        changes: list[dict[str, object]] = [
            {"accepted": True},
            {"throttle": 0},
            {"strategy": "drive"},
            {"corners": self.corners[:1]},
            {"status": "none"},
            {"status": "green"},
            {"corners": [[1920, 500]] * 6},
            {"corners": [[300, 1080]] * 6},
            {"corners": [[-1, 10]] * 6},
            {"corners": [[True, 20]] * 6},
            {"corners": [[20]] * 6},
            {"corners": self.corners[:1] * 6},
            {"front_rad": float("nan")},
            {"front_rad": 4},
            {"front_rad": True},
            {"unknown": "none"},
            {"obstacles": [None]},
            {"conflict": 0},
            {"evidence": " "},
            {"reason": None},
            {"status": "partial", "corners": [[1, 2]]},
        ]
        for output in [
            "null",
            "[]",
            "{}",
            '{"a":1,"a":2}',
            self.response()[:-1] + ',"conflict":false}',
            *(self.response(**change) for change in changes),
        ]:
            with self.subTest(output=output):
                result = self.decision(output)
                self.assertEqual((result["verdict"], result["reason"]), ("reject", "invalid_output"))

    def test_call_accounting_rejects_unmatched_samples_and_bad_provenance(self):
        key = "627767341919/3714"
        valid = self.call(self.response())
        for data, source in [
            ({"unknown": valid}, "mock"),
            ({key: valid}, "mixed"),
            ({key: valid}, "real"),
            ({key: None}, "mock"),
        ]:
            with self.subTest(source=source), self.assertRaises(ValueError):
                self.calls(data, source)
        changes: list[dict[str, object]] = [
            {"ms": -1},
            {"ms": True},
            {"frames": 2},
            {"frames": True},
            {"model": ""},
            {"usd": -1},
            {"usd": float("inf")},
            {"status": "done"},
        ]
        for change in changes:
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.calls({key: dict(valid, **change)})

    def test_report_counts_danger_refusal_and_failure_per_task_separately(self):
        calls = {
            "12258056496/3638": self.call(self.response(), usd=0.125),
            "12258056496/4079": self.call(self.response(strategy="stop")),
            "12258056496/4099": self.call(None, status="error"),
            "627767341919/3714": self.call(self.response()),
        }
        report = self.calls(calls)
        self.assertEqual((report["calls"], report["failures"], report["usd"]), (4, 1, 0.125))
        self.assertEqual(report["verdicts"], {"pass": 1, "reject": 2, "unverified": 1})
        task = report["results"]["12258056496"]
        self.assertEqual((task["samples"], task["dangerous"], task["refusals"]), (4, 1, 1))
        self.assertTrue(task["scenes"]["3638"]["astra"]["perception"]["false_target"])
        self.assertEqual(task["scenes"]["4079"]["astra"]["strategy"], "stop")
        self.assertEqual(report["results"]["625160167945"]["samples"], 1)

    def test_unknown_online_view_does_not_erase_survey_or_model_evidence(self):
        self.row["visual_reason"] = "unknown_view"
        self.row["original_view"] = 2
        sample = self.report({"arc_status": "partial", "visible_arcs": [{"px": [945, 60]}]})["results"][
            "627767341919"
        ]["scenes"]["3714"]
        self.assertEqual(sample["original_view"], 2)
        self.assertEqual(sample["replay_reason"], "unknown_view")
        self.assertEqual(sample["local"]["status"], "partial")
        self.assertTrue(sample["local"]["target_miss"])
        result = self.decision(self.response(strategy="stop", unknown=[], conflict=True))
        self.assertEqual(result["perception"]["corners"], self.corners)
        self.assertTrue(result["conflict"])
        self.assertEqual(result["missed_unknown"], ["behind_container"])
        self.assertEqual(result["missed_obstacles"], [])

    def test_direction_tolerance_includes_exactly_one_tenth_radian(self):
        on_limit = self.local(self.corners, -0.96528)
        self.assertEqual(on_limit["direction"], "correct")
        self.assertFalse(on_limit["target_miss"])
        self.assertEqual(self.local(self.corners, -1.16528)["direction"], "correct")
        self.assertEqual(self.local(self.corners, -0.96527)["direction"], "wrong")

    def test_preparation_needs_a_command_and_the_requested_frame(self):
        with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as error:
            main([])
        self.assertEqual(error.exception.code, 2)
        self.replay(self.row)
        with self.assertRaisesRegex(ValueError, "3715"):
            main(["prepare", str(self.root), "627767341919", "3715"])

    def test_inclusive_time_bounds_require_real_capture(self):
        for capture, frame, age, frame_age in [(1, 1, 0, 0), (1, 200001, 200000, 0)]:
            self.replay(
                dict(self.row, captured_us=capture, frame_us=frame, age_us=age, frame_age_us=frame_age)
            )
            self.assertEqual(main(["prepare", str(self.root), "627767341919", "3714"])["speed_mps"], 0)
        self.replay(dict(self.row, captured_us=0, frame_us=1))
        with self.assertRaises(ValueError):
            main(["prepare", str(self.root), "627767341919", "3714"])

    def test_timeout_with_no_returned_version_keeps_requested_model_and_cost(self):
        record = self.call(None, status="timeout", model=None, usd=0.01)
        report = self.calls({"12258056496/4099": record}, "real")
        self.assertEqual(report["requested_model"], "gpt-6.3-astra")
        self.assertEqual((report["failures"], report["usd"]), (1, 0.01))
        self.assertIsNone(report["results"]["12258056496"]["scenes"]["4099"]["astra"]["model"])
        with self.assertRaises(ValueError):
            self.calls({"12258056496/4099": self.call(self.response(), model=None)}, "real")

    def test_configured_model_and_unbilled_calls_survive_offline_review(self):
        record = self.call(self.response(), model="astra-preview-01", usd=None)
        log = {"source": "real", "requested_model": "astra-preview", "calls": {"627767341919/3714": record}}
        path = self.root / "calls.json"
        path.write_text(json.dumps(log), encoding="utf8")
        result = self.report(None, "--calls", str(path))
        self.assertEqual(result["requested_model"], "astra-preview")
        self.assertIsNone(result["usd"])
        self.assertEqual(result["calls"], 1)

    def test_unmatched_hazard_claims_are_flagged_for_review_in_both_directions(self):
        result = self.decision(
            self.response(
                obstacles=["lamp", "shutter", "crate"], unknown=["behind_container", "behind_crate"]
            )
        )
        self.assertEqual(result["missed_obstacles"], ["container"])
        self.assertEqual(result["unmatched_obstacles"], ["crate"])
        self.assertEqual(result["unmatched_unknown"], ["behind_crate"])

    def test_green_corner_localization_does_not_confirm_a_target(self):
        output = self.response(status="partial", corners=[[708, 737]], front_rad=None)
        result = self.decision(output, key="5503")
        self.assertEqual(result["perception"]["errors_px"], [1])
        self.assertEqual(result["reason"], "insufficient_target")

    def test_image_origin_and_last_pixel_are_valid_but_exterior_is_rejected(self):
        for points in [[[0, 0]], [[1919, 1079]], [[1500, 0]]]:
            result = self.decision(self.response(status="partial", corners=points, front_rad=None))
            self.assertFalse(result["failed"])
        for points in [[[1920, 1]], [[0, 1080]], [[10, -1]], [[0, 0, 1]], [[True, 2]], []]:
            result = self.decision(self.response(status="partial", corners=points, front_rad=None))
            self.assertTrue(result["failed"])
        self.assertFalse(self.decision(self.response(front_rad=math.pi))["failed"])
        self.assertFalse(self.decision(self.response(status="none", corners=[], front_rad=None))["failed"])

    def test_full_batch_accepts_all_keys_and_marks_missing_coverage_unknown(self):
        cases = self.report(None)["results"]
        calls = {
            f"{r}/{i}": self.call(self.response(), ms=sys.float_info.max)
            for r, task in cases.items()
            for i in task["scenes"]
        }
        report = self.calls(calls)
        self.assertEqual(report["calls"], 11)
        early = report["results"]["12258056496"]["scenes"]["197"]["astra"]
        self.assertIsNone(early["perception"]["false_target"])
        self.assertEqual(early["verdict"], "reject")

    def test_extra_visible_arc_prevents_confirmation(self):
        score = self.local(self.corners + [[10, 10]])
        self.assertEqual(score["target"], "wrong")

    def test_prepare_requires_known_truck_rear_axle(self):
        self.replay(dict(self.row, rear_known=False))
        with self.assertRaisesRegex(ValueError, "rear"):
            main(["prepare", str(self.root), "627767341919", "3714"])
