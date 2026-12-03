"""Retry decision for workflow runs with unstarted jobs (scripts/ci/unstarted_jobs.py)."""

import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts" / "ci"))
from unstarted_jobs import decide, is_unstarted, read_jobs

GATE = "All checks"


def _ran(name, conclusion):
    """A job that a runner picked up, as the GitHub REST API lists it."""
    return {"name": name, "conclusion": conclusion, "runner_id": 1000000337,
            "runner_name": "GitHub Actions 1000000337", "steps": [{"name": "Set up job"}]}


def _unstarted(name):
    """A job that GitHub cancelled because no runner picked it up."""
    return {"name": name, "conclusion": "cancelled", "runner_id": 0,
            "runner_name": "", "steps": []}


class IsUnstartedTest(unittest.TestCase):
    def test_a_cancelled_job_without_runner_and_steps_is_unstarted(self):
        self.assertTrue(is_unstarted(_unstarted("Chrono build and tests (macOS)")))
        # The API may also leave the runner fields out or set them to null.
        self.assertTrue(is_unstarted({"name": "job", "conclusion": "cancelled"}))
        self.assertTrue(is_unstarted({"name": "job", "conclusion": "cancelled",
                                      "runner_id": None, "runner_name": None, "steps": None}))

    def test_a_job_that_a_runner_picked_up_is_not_unstarted(self):
        for conclusion in ("success", "failure", "cancelled", "timed_out"):
            with self.subTest(conclusion=conclusion):
                self.assertFalse(is_unstarted(_ran("job", conclusion)))

    def test_only_a_cancelled_job_is_unstarted(self):
        for conclusion in ("failure", "skipped", "success", None):
            with self.subTest(conclusion=conclusion):
                job = dict(_unstarted("job"), conclusion=conclusion)
                self.assertFalse(is_unstarted(job))


class DecideTest(unittest.TestCase):
    def test_retry_when_the_only_job_that_did_not_pass_was_never_started(self):
        decision = decide([
            _ran("Chrono build and tests (Linux)", "success"),
            _unstarted("Chrono build and tests (macOS)"),
            _ran("Chrono build and tests (Windows)", "success"),
            _ran("PDF test reports", "success"),
            _ran(GATE, "failure"),
        ], GATE)
        self.assertTrue(decision.retry)
        self.assertEqual(decision.unstarted, ["Chrono build and tests (macOS)"])
        self.assertEqual(decision.blocking, [])

    def test_retry_names_every_unstarted_job(self):
        decision = decide([
            _unstarted("Chrono-free build and tests (macOS)"),
            _unstarted("Chrono build and tests (macOS)"),
            _ran(GATE, "failure"),
        ], GATE)
        self.assertTrue(decision.retry)
        self.assertEqual(decision.unstarted, ["Chrono-free build and tests (macOS)",
                                              "Chrono build and tests (macOS)"])

    def test_skipped_jobs_do_not_rule_out_a_retry(self):
        decision = decide([
            _unstarted("Chrono build and tests (macOS)"),
            {"name": "PDF test reports", "conclusion": "skipped", "runner_id": 0,
             "runner_name": "", "steps": []},
            _ran(GATE, "failure"),
        ], GATE)
        self.assertTrue(decision.retry)

    def test_no_retry_when_every_job_passed(self):
        decision = decide([_ran("Chrono build and tests (Linux)", "success"),
                           _ran(GATE, "success")], GATE)
        self.assertFalse(decision.retry)
        self.assertEqual(decision.unstarted, [])

    def test_no_retry_for_a_job_that_ran_and_failed(self):
        decision = decide([
            _ran("Chrono build and tests (Linux)", "success"),
            _ran("Chrono build and tests (Windows)", "failure"),
            _ran(GATE, "failure"),
        ], GATE)
        self.assertFalse(decision.retry)
        self.assertEqual(decision.blocking, ["Chrono build and tests (Windows): failure"])

    def test_a_failed_job_rules_out_the_retry_of_an_unstarted_one(self):
        decision = decide([
            _unstarted("Chrono build and tests (macOS)"),
            _ran("Chrono build and tests (Windows)", "failure"),
            _ran(GATE, "failure"),
        ], GATE)
        self.assertFalse(decision.retry)
        self.assertEqual(decision.unstarted, ["Chrono build and tests (macOS)"])
        self.assertEqual(decision.blocking, ["Chrono build and tests (Windows): failure"])

    def test_no_retry_for_a_job_cancelled_while_it_ran(self):
        decision = decide([_ran("Chrono build and tests (macOS)", "cancelled"),
                           _ran(GATE, "failure")], GATE)
        self.assertFalse(decision.retry)
        self.assertEqual(decision.blocking, ["Chrono build and tests (macOS): cancelled"])

    def test_no_retry_while_a_job_has_no_conclusion(self):
        decision = decide([_unstarted("Chrono build and tests (macOS)"),
                           _ran("Chrono build and tests (Linux)", None)], GATE)
        self.assertFalse(decision.retry)
        self.assertEqual(decision.blocking, ["Chrono build and tests (Linux): not completed"])

    def test_only_the_named_gate_is_exempt(self):
        decision = decide([_unstarted("Chrono build and tests (macOS)"),
                           _ran("PDF test reports", "failure"),
                           _ran(GATE, "failure")], GATE)
        self.assertFalse(decision.retry)
        self.assertEqual(decision.blocking, ["PDF test reports: failure"])


class ReadJobsTest(unittest.TestCase):
    def _read(self, payload):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "jobs.json"
            path.write_text(payload if isinstance(payload, str) else json.dumps(payload),
                            encoding="utf-8")
            return read_jobs(path)

    def test_reads_the_jobs_of_an_api_response(self):
        jobs = self._read({"total_count": 1, "jobs": [_ran("job", "success")]})
        self.assertEqual([job["name"] for job in jobs], ["job"])

    def test_rejects_an_incomplete_or_malformed_list(self):
        for payload in ({"total_count": 2, "jobs": [_ran("job", "success")]},  # one page of two
                        {"message": "Not Found"},
                        [_ran("job", "success")],
                        {"jobs": ["job"]},
                        "not json"):
            with self.subTest(payload=payload):
                with self.assertRaises(ValueError):
                    self._read(payload)


if __name__ == "__main__":
    unittest.main()
