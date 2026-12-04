#!/usr/bin/env python3
"""
SEA-Stack Verification Test Report Generator

Generates a verification report (markdown + optional PDF) from .status.json
files written by verification comparison scripts.  This is the verification
counterpart to tests/regression/utilities/generate_regression_report.py.

Usage:
    python generate_verification_report.py --build-dir <dir> --output-dir <dir> [--pdf] [--exit-on-failure]
"""

import argparse
import sys
from collections import defaultdict
from pathlib import Path
from typing import Optional

# Import shared report generation infrastructure
sys.path.insert(0, str(Path(__file__).resolve().parent.parent.parent / "utilities"))
from report_generator import (
    display_name,
    find_status_files,
    generate_checks_summary,
    find_plot_files as shared_find_plot_files,
    generate_report_header,
    embed_plot_image,
    generate_pdf as shared_generate_pdf,
)

# Built-in group names: the report order and scope when the build has no expected_groups.txt
VERIFICATION_TEST_GROUPS = (
    "sphere_decay_multicode",
    "sphere_rao_sweep",
    "sphere_rao_sweep_nl",
    "oswec_decay_wecsim",
    "oswec_rao_sweep",
    "f3of_decay_multicode",
    "rm3_mooring",
    "rm3_hydraulic_pto_wecsim",
)

# Section titles for groups whose generated name is not descriptive enough.
GROUP_TITLES = {
    "sphere_rao_sweep_nl":
        "Sphere RAO Sweep, Nonlinear Froude-Krylov (IEA Task 10, Steepness 0.01)",
}


# Optional per-case context for the report: data/verification/<group>/report_context.md,
# markdown printed after the case's results. It is text only: it adds no
# comparison and has no effect on the verdict or the gate.
REPO_ROOT = Path(__file__).resolve().parent.parent.parent.parent


def group_report_context(group):
    """Text of the case's report_context.md, or None when the case has none."""
    path = REPO_ROOT / "data" / "verification" / group / "report_context.md"
    try:
        text = path.read_text(encoding="utf-8").strip()
    except (OSError, UnicodeDecodeError):
        return None
    return text or None


def infer_config_from_output_dir(output_dir: Path) -> Optional[str]:
    """Return CMake config name if ``output_dir`` is under ``bin/<Config>/``."""
    parts = output_dir.resolve().parts
    for i, p in enumerate(parts):
        if p == "bin" and i + 1 < len(parts):
            cand = parts[i + 1]
            if cand in (
                "Release",
                "Debug",
                "RelWithDebInfo",
                "MinSizeRel",
            ):
                return cand
    return None


def _find_status_files(build_dir, config=None):
    """Scan for verification .status.json files under results/tests/verification only."""
    status_records = find_status_files(
        build_dir, suite_filter="verification", config=config
    )
    results = {}
    for record in status_records:
        path = record.get("path")
        if path is not None and "verification" not in path.parts:
            continue
        status_data = record.get("status_data", {})
        test_name = status_data.get("test_name", record.get("test_name"))
        if isinstance(test_name, str) and test_name:  # other names: see gate_problems
            results[test_name] = status_data
    return results


def _counted(value) -> bool:
    """A verdict's comparison count: an integer of at least one (bool excluded)."""
    return isinstance(value, int) and not isinstance(value, bool) and value >= 1


def registered_groups(build_dir):
    """Verification groups registered in this build, from the build's
    tests/verification/expected_groups.txt (written by CMake at configure
    time), as (groups, error); error is a message, or None."""
    expected_file = Path(build_dir) / "tests" / "verification" / "expected_groups.txt"
    try:
        if not expected_file.is_file():
            return [], f"no registered verification groups in {expected_file} (configure the build first)"
        groups = [line.strip() for line in expected_file.read_text(encoding="utf-8").splitlines() if line.strip()]
    except (OSError, UnicodeDecodeError) as error:
        return [], f"cannot read {expected_file} ({error})"
    if not groups:
        return [], f"no registered verification groups in {expected_file} (configure the build first)"
    return groups, None


def gate_problems(build_dir, config):
    """Reasons the verification results are not a complete, valid set.

    Empty when every group registered in this build (`expected_groups.txt`,
    written by CMake at configure time) has exactly one readable verdict that
    names it in `test_name`, no verdict belongs to another name, and every
    verdict found is a real outcome: PASS, WARN or INFO, a PASS or WARN with
    at least one executed comparison.
    """
    groups, error = registered_groups(build_dir)
    problems = [error] if error else []
    unreadable = []
    records = [r for r in find_status_files(build_dir, suite_filter="verification", config=config,
                                            errors=unreadable)
               if "verification" in r["path"].parts]
    verdicts = []  # (test_name, payload) of every readable status file
    for record in records:
        name = record["status_data"].get("test_name")  # not the file name: a verdict names its case
        if isinstance(name, str) and name:
            verdicts.append((name, record["status_data"]))
        else:
            unreadable.append((record["path"], "test_name is missing or not a nonempty string"))
    names = [name for name, _ in verdicts]
    problems += [f"unreadable status file {path} ({reason})" for path, reason in unreadable]
    problems += [f"more than one status file for {n}" for n in sorted({n for n in names if names.count(n) > 1})]
    problems += [f"no status file for verification group {g}" for g in groups if g not in names]
    if groups:
        problems += [f"status file for {n}, which is not a verification group of this build"
                     for n in sorted(set(names)) if n not in groups]
    if not names and not unreadable:
        problems.append("no verification status files found")
    for name, payload in verdicts:
        status = payload.get("status")
        if status not in ("PASS", "WARN", "INFO"):
            problems.append(f"{name}: status {status}")
        elif status in ("PASS", "WARN") and not _counted(payload.get("comparisons")):
            problems.append(f"{name}: {status} without an executed comparison")
    return problems


def _find_plot_files(build_dir, config=None):
    """Find verification comparison plots (excluding basic overlay debug artifacts)."""
    plot_records = shared_find_plot_files(
        build_dir,
        suite_filter="verification",
        pattern="*.png",
        exclude_patterns=["*_overlay.png"],
        config=config,
    )
    plots = defaultdict(list)
    groups, _ = registered_groups(build_dir)
    allowed_groups = frozenset(groups or VERIFICATION_TEST_GROUPS)
    for record in plot_records:
        plot_path = record.get("path")
        if not plot_path:
            continue
        if "verification" not in plot_path.parts:
            continue
        group = plot_path.parent.parent.name
        if group not in allowed_groups:
            continue
        plots[group].append(plot_path)
    for group in plots:
        plots[group].sort(key=lambda p: p.name)
    return plots


def generate_report(build_dir, output_dir, config=None, html_styling=False):
    """Generate the verification report markdown.

    Returns:
        (markdown_text, status_data, gate problems); the summary's outcome
        is "Passed" only when there are no gate problems.
    """
    status_data = _find_status_files(build_dir, config=config)
    plots = _find_plot_files(build_dir, config=config)

    # The cases reported are the groups registered in this build (the gate's
    # list); without that list, the built-in names (and the gate fails).
    groups, _ = registered_groups(build_dir)
    group_order = list(groups or VERIFICATION_TEST_GROUPS)
    reported = set(group_order)
    ver_status = {name: payload for name, payload in status_data.items() if name in reported}

    all_statuses = [p.get("status", "UNKNOWN") for p in ver_status.values()]
    problems = gate_problems(build_dir, config)
    if not all_statuses:
        outcome_line = "**Failed** — no verification data was found; run the verification suite first."
    elif "FAIL" in all_statuses:
        outcome_line = (
            "**Failed** — one or more cases exceeded cross-code failure tolerances."
        )
    elif problems:
        shown = "; ".join(problems[:3]) + (f"; and {len(problems) - 3} more" if len(problems) > 3 else "")
        outcome_line = f"**Failed** — the verification results are incomplete or invalid: {shown}."
    else:
        outcome_line = (
            "**Passed** — all cases are within published verification tolerances "
            "(including advisory margin checks)."
        )

    content = []

    header_lines = generate_report_header(
        "Verification",
        "Cross-code verification of hydrodynamic simulation capabilities",
    )
    content.extend(header_lines)

    content.append("## Summary")
    content.append("")
    if ver_status:
        content.append(f"- **Cases included:** {len(ver_status)}")
    content.append(f"- **Outcome:** {outcome_line}")
    content.append("")

    # Measured values against their limits, from the status files of the cases.
    content.extend(generate_checks_summary(
        [dict(payload, test_name=name) for name, payload in ver_status.items()]))

    ver_plot_groups = {g: ps for g, ps in plots.items() if g in reported}

    # Cases with a context file are listed even when they have no plot.
    context_groups = {g: group_report_context(g) for g in group_order if g in reported}
    context_groups = {g: text for g, text in context_groups.items() if text}
    sections = {g: ver_plot_groups.get(g, []) for g in set(ver_plot_groups) | set(context_groups)}

    if sections:
        content.append("## Results")
        content.append("")

        def _plot_sort_key(item):
            group = item[0]
            if group in group_order:
                return (group_order.index(group), group)
            return (len(group_order), group)

        for group, plot_files in sorted(sections.items(), key=_plot_sort_key):
            # Keep the section title with its first figure in PDF output.
            content.append("\\clearpage")
            content.append("")
            title = GROUP_TITLES.get(group, display_name(group))
            content.append(f"### {title}")
            content.append("")
            content.append("\\nopagebreak")
            content.append("")
            for pf in plot_files:
                rel = embed_plot_image(pf, output_dir)
                stem_words = [
                    w for w in pf.stem.split("_")
                    if w not in ("comparison", "verification", "overlay")
                ]
                caption = display_name("_".join(stem_words))
                content.append(f"![{caption}]({rel})")
                content.append("")
            if context_groups.get(group):
                content.append(context_groups[group])
                content.append("")

    content.append("---")
    content.append("")
    content.append(
        "*This report was automatically generated by the SEA-Stack verification test suite.*"
    )

    return "\n".join(content), ver_status, problems


def main():
    parser = argparse.ArgumentParser(description="Generate SEA-Stack verification report")
    parser.add_argument("--build-dir", default="build")
    parser.add_argument("--output-dir", default=None)
    parser.add_argument(
        "--config",
        default=None,
        help="CMake build type (Release, Debug, ...). When omitted, inferred from "
        "--output-dir if it contains bin/<Config>/; otherwise legacy Release + "
        "bin/results discovery is used.",
    )
    parser.add_argument("--pdf", action="store_true")
    parser.add_argument("--exit-on-failure", action="store_true")
    parser.add_argument(
        "--quiet",
        action="store_true",
        help="Less console output (warnings and errors still print)",
    )

    args = parser.parse_args()

    default_cfg = args.config or "Release"
    if args.output_dir is None:
        output_dir = (
            Path(args.build_dir)
            / "bin"
            / default_cfg
            / "results"
            / "tests"
            / "verification"
            / "report"
        )
    else:
        output_dir = Path(args.output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)

    config = args.config or infer_config_from_output_dir(output_dir)

    if not args.quiet:
        print("Generating verification report...")
    markdown, ver_status, problems = generate_report(args.build_dir, output_dir, config=config)

    md_file = output_dir / "verification_report.md"
    with open(md_file, "w", encoding="utf-8") as f:
        f.write(markdown)
    if not args.quiet:
        print(f"Verification report: {md_file}")

    if args.pdf:
        pdf_file = output_dir / "verification_report.pdf"
        shared_generate_pdf(
            md_file,
            pdf_file,
            quiet=args.quiet,
            report_title="SEA-Stack Verification Test Report",
            report_subtitle=(
                "Cross-code verification of hydrodynamic simulation capabilities"
            ),
        )

    if args.exit_on_failure and problems:
        # The same checks as the summary's outcome (gate_problems).
        print(f"\nFAILED: verification results incomplete or invalid ({len(problems)}):")
        for problem in problems:
            print(f"  - {problem}")
        sys.exit(1)

if __name__ == "__main__":
    main()
