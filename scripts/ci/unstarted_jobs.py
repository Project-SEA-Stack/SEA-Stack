#!/usr/bin/env python3
"""Decide whether a failed workflow run should be retried because of unstarted jobs.

Usage:
  python3 scripts/ci/unstarted_jobs.py <jobs.json> --gate NAME [--github-output FILE]

<jobs.json> is the response of the GitHub REST API for the jobs of one workflow
run (GET /repos/{owner}/{repo}/actions/runs/{run_id}/jobs).

GitHub cancels a job when no hosted runner picks it up. Such a job ran nothing:
it has no runner and no steps. It says nothing about the code under test, so
repeating it is safe. A job that ran and failed must not be repeated
automatically, because a second attempt could hide a test that fails only
sometimes.

The run is retried only when both conditions hold:
  - at least one job was never started;
  - every other job passed or was skipped. The job named by --gate is exempt:
    it fails whenever another job did not pass.

--github-output appends "retry=true" or "retry=false" to FILE (for example the
file named by GITHUB_OUTPUT).

Exit code 0 = decision made, 2 = usage error or unreadable job list.
Standard library only.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path
from typing import NamedTuple


class Decision(NamedTuple):
    retry: bool
    unstarted: list[str]  # names of the jobs that GitHub never started
    blocking: list[str]   # "name: conclusion" of the jobs that rule out a retry


def is_unstarted(job: dict) -> bool:
    """True for a job that was cancelled before any runner picked it up."""
    return (job.get("conclusion") == "cancelled"
            and not job.get("runner_id")
            and not job.get("runner_name")
            and not job.get("steps"))


def decide(jobs: list[dict], gate: str) -> Decision:
    unstarted: list[str] = []
    blocking: list[str] = []
    for job in jobs:
        name = job.get("name", "<unnamed>")
        conclusion = job.get("conclusion")
        if conclusion in ("success", "skipped"):
            continue
        if is_unstarted(job):
            unstarted.append(name)
        elif name != gate:
            blocking.append(f"{name}: {conclusion or 'not completed'}")
    return Decision(bool(unstarted) and not blocking, unstarted, blocking)


def read_jobs(path: Path) -> list[dict]:
    """Read the job list; raise ValueError if it is malformed or incomplete."""
    payload = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(payload, dict) or not isinstance(payload.get("jobs"), list):
        raise ValueError('expected a JSON object with a "jobs" list')
    jobs = payload["jobs"]
    total = payload.get("total_count", len(jobs))
    if total != len(jobs):
        raise ValueError(f"the list holds {len(jobs)} of {total} jobs; request a larger page")
    if not all(isinstance(job, dict) for job in jobs):
        raise ValueError("every job must be a JSON object")
    return jobs


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("jobs", type=Path, help="JSON list of the jobs of one workflow run")
    parser.add_argument("--gate", required=True,
                        help="name of the job that fails whenever another job did not pass")
    parser.add_argument("--github-output", type=Path,
                        help="append retry=true or retry=false to this file")
    args = parser.parse_args()

    try:
        jobs = read_jobs(args.jobs)
    except (OSError, ValueError) as error:
        print(f"[FAIL] cannot read {args.jobs}: {error}", file=sys.stderr)
        return 2

    decision = decide(jobs, args.gate)
    for name in decision.unstarted:
        print(f"  [not started] {name}")
    for entry in decision.blocking:
        print(f"  [did not pass] {entry}")
    if decision.retry:
        print("[RETRY] the only jobs that did not pass were never started")
    elif decision.unstarted:
        print("[NO RETRY] a job that ran did not pass; that result stands")
    else:
        print("[NO RETRY] every job was started")

    if args.github_output is not None:
        with args.github_output.open("a", encoding="utf-8") as handle:
            handle.write(f"retry={'true' if decision.retry else 'false'}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
