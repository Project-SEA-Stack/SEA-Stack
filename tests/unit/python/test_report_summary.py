"""Summary of checks against limits in the test reports (tests/utilities/report_generator.py)."""

from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "utilities"))
from report_generator import check_limit_share, generate_checks_summary


def _case(name, status, checks, note=None):
    payload = {"test_name": name, "status": status, "checks": checks}
    if note:
        payload["note"] = note
    return payload


class CheckLimitShareTest(unittest.TestCase):
    def test_share_is_value_over_upper_limit(self):
        self.assertAlmostEqual(check_limit_share({"value": 0.5, "max": 2.0}), 0.25)
        self.assertEqual(check_limit_share({"value": 0.0, "max": 2.0}), 0.0)
        # A value above its limit uses more than all of it.
        self.assertAlmostEqual(check_limit_share({"value": 3.0, "max": 2.0}), 1.5)

    def test_no_share_without_a_usable_upper_limit(self):
        for check in ({"value": 0.99, "min": 0.9},          # lower limit only
                      {"value": 0.3, "warn_max": 0.1},       # warning threshold only
                      {"name": "files exist"},               # yes/no check
                      {"value": "nan", "max": 1.0},          # not a number
                      {"value": float("nan"), "max": 1.0},
                      {"value": -0.1, "max": 1.0},           # signed quantity
                      {"value": 0.1, "max": 0.0},
                      {"value": True, "max": 1.0}):
            with self.subTest(check=check):
                self.assertIsNone(check_limit_share(check))


class ChecksSummaryTest(unittest.TestCase):
    def test_no_cases_gives_no_section(self):
        self.assertEqual(generate_checks_summary([]), [])

    def test_each_case_shows_the_check_closest_to_its_limit(self):
        lines = generate_checks_summary([_case("decay", "PASS", [
            {"name": "rms", "value": 1.0e-4, "max": 1.0e-2, "status": "PASS"},
            {"name": "max_abs", "value": 5.0e-3, "max": 1.0e-2, "status": "PASS"},
        ])])
        row = next(line for line in lines if line.startswith("| decay "))
        self.assertEqual(row, "| decay | PASS | 2 | max_abs | 0.005 | max 0.01 | 50.0% |")
        self.assertIn("All 2 checks in 1 cases are within their limits and warning thresholds.", lines)

    def test_cases_that_are_not_pass_come_first_and_their_checks_are_listed(self):
        lines = generate_checks_summary([
            _case("b_pass", "PASS", [{"name": "rms", "value": 0.0, "max": 1.0, "status": "PASS"}]),
            _case("a_info", "INFO", []),
            _case("c_warn", "WARN", [
                {"name": "l2", "value": 0.2, "max": 1.0, "status": "PASS"},
                {"name": "linf", "value": 0.6, "max": 1.0, "warn_max": 0.5, "status": "WARN"}]),
            _case("d_fail", "FAIL", [{"name": "rms", "value": 2.0, "max": 1.0, "status": "FAIL"}],
                  note="rms: outside its limit"),
        ])
        rows = [line.split("|")[1].strip() for line in lines if line.startswith("| ") and "Case" not in line]
        # First table in status order, then the two checks outside a limit or
        # threshold, in the same case order.
        self.assertEqual(rows, ["d_fail", "c_warn", "a_info", "b_pass", "d_fail", "c_warn"])
        self.assertIn("| c_warn | WARN | 2 | linf | 0.6 | max 1 | 60.0% |", lines)
        self.assertIn("| c_warn | linf | 0.6 | max 1 | max 0.5 | WARN |", lines)
        self.assertIn("| d_fail | rms | 2 | max 1 | - | FAIL |", lines)
        self.assertIn("| a_info | INFO | 0 | - | - | - | - |", lines)
        self.assertIn("- **d_fail** (FAIL): rms: outside its limit", lines)
        self.assertFalse(any(line.startswith("All ") for line in lines))

    def test_small_shares_and_zero_are_distinguished(self):
        lines = generate_checks_summary([
            _case("exact", "PASS", [{"name": "rms", "value": 0.0, "max": 1.0, "status": "PASS"}]),
            _case("tiny", "PASS", [{"name": "rms", "value": 1.0e-6, "max": 1.0, "status": "PASS"}]),
        ])
        self.assertIn("| exact | PASS | 1 | rms | 0 | max 1 | 0% |", lines)
        self.assertIn("| tiny | PASS | 1 | rms | 1e-06 | max 1 | <0.1% |", lines)

    def test_a_pipe_in_a_name_does_not_break_the_table(self):
        lines = generate_checks_summary([_case("case", "PASS", [
            {"name": "|phase difference| (deg)", "value": 0.5, "max": 1.0, "status": "PASS"}])])
        self.assertIn("| case | PASS | 1 | \\|phase difference\\| (deg) | 0.5 | max 1 | 50.0% |", lines)


if __name__ == "__main__":
    unittest.main()
