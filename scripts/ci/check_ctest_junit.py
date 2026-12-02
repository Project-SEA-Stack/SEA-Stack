#!/usr/bin/env python3
"""Check a CTest JUnit report: every registered test must have run and passed.

Usage:
  python3 scripts/ci/check_ctest_junit.py <report.xml> [--summary FILE] [--slowest N]

Write the report with `ctest --output-junit <report.xml>`.

CTest exits with 0 when a test is skipped, for example when a Python test
returns its SKIP_RETURN_CODE because a package is missing. On a continuous
integration runner every dependency is expected to be installed, so a skipped
test means that the run did not check what it claims to check. This script
fails when:
  - the report contains no tests;
  - a test failed;
  - a test was skipped, disabled or not run.

--summary appends a Markdown summary to FILE (for example the file named by
GITHUB_STEP_SUMMARY). --slowest sets how many of the slowest tests are listed
(default 10).

Exit code 0 = pass, 1 = fail, 2 = usage error or unreadable report.
Standard library only.
"""
from __future__ import annotations

import argparse
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import NamedTuple


class TestResult(NamedTuple):
    name: str
    outcome: str  # "passed", "failed" or "not run"
    detail: str
    seconds: float


def classify(case: ET.Element) -> TestResult:
    """Map one <testcase> element to passed / failed / not run."""
    name = case.get("name", "<unnamed>")
    status = case.get("status", "")
    try:
        seconds = float(case.get("time", "0") or 0.0)
    except ValueError:
        seconds = 0.0

    failure = case.find("failure")
    if failure is None:
        failure = case.find("error")
    skipped = case.find("skipped")

    if status == "run" and failure is None and skipped is None:
        return TestResult(name, "passed", "", seconds)
    if status == "fail" or failure is not None:
        message = failure.get("message", "") if failure is not None else ""
        return TestResult(name, "failed", message, seconds)
    message = skipped.get("message", "") if skipped is not None else ""
    return TestResult(name, "not run", message or f"status={status or 'missing'}", seconds)


def read_results(report: Path) -> list[TestResult]:
    root = ET.parse(report).getroot()
    return [classify(case) for case in root.iter("testcase")]


def markdown_summary(title: str, results: list[TestResult], slowest: int) -> str:
    passed = sum(r.outcome == "passed" for r in results)
    failed = [r for r in results if r.outcome == "failed"]
    not_run = [r for r in results if r.outcome == "not run"]
    total_seconds = sum(r.seconds for r in results)

    lines = [
        f"### {title}",
        "",
        "| Tests | Passed | Failed | Skipped or not run | Summed test time |",
        "|------:|-------:|-------:|-------------------:|-----------------:|",
        f"| {len(results)} | {passed} | {len(failed)} | {len(not_run)} | {total_seconds:.1f} s |",
        "",
    ]
    problems = failed + not_run
    if problems:
        lines += ["| Test | Outcome | Detail |", "|------|---------|--------|"]
        lines += [f"| `{r.name}` | {r.outcome} | {r.detail} |" for r in problems]
        lines.append("")
    if slowest > 0 and results:
        ranked = sorted(results, key=lambda r: r.seconds, reverse=True)[:slowest]
        lines += ["| Slowest tests | Time |", "|---------------|-----:|"]
        lines += [f"| `{r.name}` | {r.seconds:.1f} s |" for r in ranked]
        lines.append("")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("report", type=Path, help="JUnit XML written by ctest --output-junit")
    parser.add_argument("--summary", type=Path, help="append a Markdown summary to this file")
    parser.add_argument("--slowest", type=int, default=10, help="number of slowest tests to list")
    args = parser.parse_args()

    if not args.report.is_file():
        print(f"[FAIL] JUnit report not found: {args.report}", file=sys.stderr)
        return 2
    try:
        results = read_results(args.report)
    except ET.ParseError as error:
        print(f"[FAIL] cannot parse {args.report}: {error}", file=sys.stderr)
        return 2

    summary = markdown_summary(f"CTest results: {args.report.stem}", results, args.slowest)
    if args.summary is not None:
        with args.summary.open("a", encoding="utf-8") as handle:
            handle.write(summary)

    failed = [r for r in results if r.outcome == "failed"]
    not_run = [r for r in results if r.outcome == "not run"]
    passed = len(results) - len(failed) - len(not_run)
    print(f"{args.report}: {len(results)} tests, {passed} passed, "
          f"{len(failed)} failed, {len(not_run)} skipped or not run")
    for result in failed + not_run:
        print(f"  [{result.outcome}] {result.name}: {result.detail}")

    if not results:
        print("[FAIL] the report contains no tests", file=sys.stderr)
        return 1
    if failed or not_run:
        print("[FAIL] every registered test must run and pass", file=sys.stderr)
        return 1
    print("[OK] every registered test ran and passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
