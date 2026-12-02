#!/usr/bin/env python3
"""Render the Markdown test reports of several platforms as PDF.

Usage:
  python3 scripts/ci/render_reports.py <sources> <output> [--require SUITE ...]

<sources> holds one folder per platform (linux, macos, windows), each with the
layout of build/bin/<Config>/results/tests: <suite>/report/<report>.md and the
figures that the report refers to. For every report found, this writes
<output>/<platform>/<suite>_test_report.pdf with the same PDF settings as the
report generators (tests/utilities/report_generator.py), and the platform
added to the subtitle.

The continuous integration workflow uses this to make the PDFs of all three
platforms on one Linux runner, where pandoc and LaTeX are installed.

--require names suites whose report must exist for every platform folder;
a missing one fails the run. A report that is found but cannot be converted
always fails the run.

Exit code 0 = all reports converted, 1 = a conversion failed or a required
report is missing, 2 = usage error.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tests" / "utilities"))
from report_generator import generate_pdf  # noqa: E402

# Suite -> (report path under the suite folder, title, subtitle); as in the
# generate_*_report.py scripts under tests/.
REPORTS = {
    "regression": ("report/regression_test_report.md", "SEA-Stack Regression Test Report",
                   "Compares current outputs to stored reference data for core cases."),
    "verification": ("report/verification_report.md", "SEA-Stack Verification Test Report",
                     "Cross-code verification of hydrodynamic simulation capabilities"),
    "comparison": ("report/comparison_test_report.md", "SEA-Stack Comparison Test Report",
                   "Internal method comparisons within SEA-Stack"),
}
PLATFORM_NAMES = {"linux": "Linux", "macos": "macOS", "windows": "Windows"}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("sources", type=Path, help="folder with one sub-folder per platform")
    parser.add_argument("output", type=Path, help="folder for <platform>/<suite>_test_report.pdf")
    parser.add_argument("--require", nargs="*", default=[], choices=sorted(REPORTS),
                        help="suites whose report must exist for every platform")
    args = parser.parse_args()

    platforms = sorted(p for p in args.sources.iterdir() if p.is_dir()) if args.sources.is_dir() else []
    if not platforms:
        print(f"[FAIL] no platform folders in {args.sources}", file=sys.stderr)
        return 1

    problems = []
    for platform_dir in platforms:
        platform = platform_dir.name
        label = PLATFORM_NAMES.get(platform, platform)
        for suite, (relative, title, subtitle) in REPORTS.items():
            markdown = platform_dir / suite / relative
            if not markdown.is_file():
                if suite in args.require:
                    problems.append(f"{platform}: {suite} report not found ({markdown})")
                continue
            pdf = args.output / platform / f"{suite}_test_report.pdf"
            pdf.parent.mkdir(parents=True, exist_ok=True)
            result = generate_pdf(markdown, pdf, quiet=True, report_title=title,
                                  report_subtitle=f"{subtitle} ({label})")
            if result is None or not pdf.is_file() or pdf.stat().st_size == 0:
                problems.append(f"{platform}: {suite} report could not be converted to PDF")
            else:
                print(f"[OK] {platform}/{pdf.name} ({pdf.stat().st_size / 1e6:.1f} MB)")

    for problem in problems:
        print(f"::error::{problem}")
    return 1 if problems else 0


if __name__ == "__main__":
    raise SystemExit(main())
