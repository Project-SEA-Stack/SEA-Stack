#!/usr/bin/env python3
"""Copy one section of a Markdown test report to another file.

Usage:
  python3 scripts/ci/report_section.py <report.md> --summary FILE
      [--heading "Checks against limits"] [--title TEXT]

The continuous integration jobs use this to show the summary of checks against
limits (written by the report generators under tests/) on the page of a
workflow run: FILE is then the file named by GITHUB_STEP_SUMMARY.

The section starts at the level-2 heading with the given text and ends before
the next level-2 heading or page break. --title replaces the heading text in
the copy, for example to name the suite and platform.

Exit code 0 = section copied, 1 = report or section not found, 2 = usage error.
Standard library only.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path


def extract_section(lines: list[str], heading: str) -> list[str]:
    """Lines of the section under '## <heading>', without the heading line."""
    start = next((i for i, line in enumerate(lines) if line.strip() == f"## {heading}"), None)
    if start is None:
        return []
    section = []
    for line in lines[start + 1:]:
        if line.startswith("## ") or line.strip() == "\\clearpage":
            break
        section.append(line)
    return section


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("report", type=Path, help="Markdown report written by a report generator")
    parser.add_argument("--summary", type=Path, required=True, help="file to append the section to")
    parser.add_argument("--heading", default="Checks against limits", help="heading text of the section")
    parser.add_argument("--title", help="heading text to use in the copy (default: --heading)")
    args = parser.parse_args()

    if not args.report.is_file():
        print(f"[FAIL] report not found: {args.report}", file=sys.stderr)
        return 1
    section = extract_section(args.report.read_text(encoding="utf-8").splitlines(), args.heading)
    if not section:
        print(f"[FAIL] no section '## {args.heading}' in {args.report}", file=sys.stderr)
        return 1
    with args.summary.open("a", encoding="utf-8") as handle:
        handle.write(f"### {args.title or args.heading}\n")
        handle.write("\n".join(section).rstrip() + "\n\n")
    print(f"[OK] copied '## {args.heading}' from {args.report} ({len(section)} lines)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
