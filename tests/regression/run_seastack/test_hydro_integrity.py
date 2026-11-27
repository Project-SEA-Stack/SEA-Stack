"""Check named RM3 loads, required hydro inputs and synchronized HDF5 output."""

import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

import h5py
import numpy as np


RM3 = Path(__file__).resolve().parents[3] / "data/demos/run_seastack/rm3"


def prepare(root, name, source="regular_waves"):
    case = root / name
    shutil.copytree(RM3 / source, case, ignore=shutil.ignore_patterns("expected", "outputs"))
    sim = next(case.glob("*.simulation.yaml"))
    sim.write_text(re.sub(r"end_time: [\d.]+", "end_time: 0.73", sim.read_text()))
    return case


def run(exe, case, *args, error=None):
    env = os.environ.copy()
    if env.get("SEASTACK_RUN_DLL_DIRS"):
        env["PATH"] = env["SEASTACK_RUN_DLL_DIRS"].replace("|", os.pathsep) + os.pathsep + env["PATH"]
    ret = subprocess.run([exe, *args], cwd=case, env=env, capture_output=True, timeout=120)
    output = (ret.stdout + ret.stderr).decode(errors="replace")
    if error is not None:
        assert ret.returncode != 0 and error in output, output
        assert not list(case.rglob("results.*.h5"))
    else:
        assert ret.returncode == 0, output
    return output


def results(case):
    file, = case.rglob("results.*.h5")
    datasets = {}
    with h5py.File(file) as f:
        def collect(key, obj):
            if isinstance(obj, h5py.Dataset):
                datasets[key] = obj[()]
        f["results"].visititems(collect)
        assert f["meta/run"].attrs["time_final_s"] >= 0.73
    return datasets


def swap_bodies(case, section, next_key):
    path = next(case.glob(f"*.{section}.yaml"))
    text = path.read_text()
    first = text.index("    - name: body1")
    second = text.index("    - name: body2", first)
    end = text.index(f"\n  {next_key}:", second)
    path.write_text(text[:first] + text[second:end].rstrip() + "\n"
                    + text[first:second].rstrip() + "\n" + text[end:])


def check_order(root, exe):
    for name in ("canonical", "model", "hydro", "both"):
        case = prepare(root, name)
        path = next(case.glob("*.hydro.yaml"))
        path.write_text(path.read_text().replace(
            "- name: body2", "- name: body2\n      linear_damping: [0, 0, 100000, 0, 0, 0]"))
        if name in ("model", "both"):
            swap_bodies(case, "model", "joints")
        if name in ("hydro", "both"):
            swap_bodies(case, "hydro", "waves")
        run(exe, case, ".", "--nogui", "--output-level", "detailed")
        data = results(case)
        if name == "canonical":
            canonical = data
            forces = [data[f"hydro/component_sum/body{i}/force"] for i in (1, 2)]
            assert not np.array_equal(*forces)
            continue
        assert data.keys() == canonical.keys()
        for key in data:
            np.testing.assert_array_equal(data[key], canonical[key], err_msg=f"{name}: {key}")


def check_export(root, exe, mooring):
    source = "mooring" if mooring else "regular_waves"
    for level in ("compact", "standard", "detailed"):
        for stride in (1, 10):
            case = prepare(root, f"{level}-{stride}", source)
            setup = next(case.glob("*.setup.yaml"))
            with setup.open("a") as f:
                f.write(f"\noutput:\n  level: {level}\n  decimation: {stride}\n")
            run(exe, case, ".", "--nogui")
            data = results(case)
            assert "model/tsdas/PTO/absorbed_energy" in data
            if mooring:
                assert "mooring/line_1/line_max_tension" in data
            if level == "detailed":
                assert "hydro/component_sum/body2/force" in data
            if stride == 1:
                reference = data
                assert len(data["time/time"]) % 10 != 0
                continue
            assert data.keys() == reference.keys()
            for key, values in data.items():
                # Mooring geometry uses a separate clock (~10 Hz at standard level).
                group, field = key.rsplit("/", 1)
                if group.startswith("mooring/") and field in ("sample_time", "node_positions", "node_tensions"):
                    clock = group + "/sample_time"
                    indices = np.searchsorted(reference[clock], data[clock])
                    expected = reference[key][indices]
                else:
                    expected = reference[key][::stride]
                np.testing.assert_array_equal(values, expected, err_msg=f"{level}: {key}")


def check_sources(root, exe):
    for name, suffix, original, changed, diagnostic in (
        ("missing-yaml", "setup", "rm3_regular_waves.hydro.yaml", "absent.yaml", "absent.yaml"),
        ("missing-bem", "hydro", "rm3.h5", "absent.h5", "absent.h5"),
        ("duplicate", "hydro", "name: body2", "name: body1", "Duplicate hydrodynamic body"),
        ("sparse", "hydro", "name: body2", "name: body3", "body3"),
        ("empty-name", "hydro", "name: body2", "name:", "nonempty name"),
        ("empty-file", "hydro", "h5_file: ../assets/hydroData/rm3.h5", "h5_file:", "empty h5_file"),
        ("unmatched", "model", ": body2", ": plate", "not found in Chrono"),
        ("no-radiation", "hydro", "name: body2", "name: body2\n      include_radiation: false",
         "body 'body2': include_radiation: false is not supported"),
        ("no-excitation", "hydro", "name: body1", "name: body1\n      include_excitation: false",
         "body 'body1': include_excitation: false is not supported"),
        ("ramp-shape", "hydro", "type: regular", "type: regular\n    ramp_type: tanh",
         "waves.ramp_type must be 'linear' or 'cosine'"),
        ("short-truncation", "hydro", "method: rirf_convolution",
         "method: rirf_convolution\n    truncation_time: 0.001", "fewer than two RIRF samples"),
    ):
        case = prepare(root, name)
        path = next(case.glob(f"*.{suffix}.yaml"))
        path.write_text(path.read_text().replace(original, changed))
        run(exe, case, ".", "--nogui", error=diagnostic)

    # Radiation truncation is defined for RIRF convolution only.
    case = prepare(root, "ss-truncation")
    path = next(case.glob("*.hydro.yaml"))
    text = path.read_text()
    path.write_text(text[:text.index("  radiation:")] +
                    "  radiation:\n    method: state_space\n    truncation_time: 10\n")
    run(exe, case, ".", "--nogui", error="truncation_time applies only to RIRF convolution")

    # Part of a coupled BEM file: body2 stays in the model as a mechanical body.
    incomplete = prepare(root, "incomplete")
    path = next(incomplete.glob("*.hydro.yaml"))
    text, removed = re.subn(r"    - name: body2\n(?:      .*\n)*", "", path.read_text())
    assert removed == 1
    path.write_text(text)
    run(exe, incomplete, ".", "--nogui", error="configure the complete set body1..body2")

    mixed = prepare(root, "mixed")
    path = next(mixed.glob("*.hydro.yaml"))
    shutil.copyfile(root / "assets/hydroData/rm3.h5", mixed / "other.h5")
    path.write_text(path.read_text().replace("../assets/hydroData/rm3.h5", "other.h5", 1))
    run(exe, mixed, ".", "--nogui", error="must share a BEM file")

    # The campaign file sits in the base case, so model paths are bare
    # filenames: assets must still resolve, and the summary keeps them as given.
    prepare(root, "campaign-valid")
    for name in ("missing-yaml", "missing-bem", "campaign-valid"):
        case = root / name
        heights = "[1, 2]" if name == "campaign-valid" else "[1]"
        (case / "campaign.yaml").write_text(
            f"kind: performance_matrix\ncase: .\naxes:\n  hs: {heights}\n  tp: [8]\n"
            "execution:\n  max_workers: 1\nscatter:\n  file: scatter.csv\n"
            "output:\n  directory: campaign-output\n  per_cell_h5: true\n")
        (case / "scatter.csv").write_text("Hs,Tp,probability\n1,8,0.885\n")
        if name == "campaign-valid":
            run(exe, case, "--campaign", "campaign.yaml")
        else:
            run(exe, case, "--campaign", "campaign.yaml",
                error="absent.yaml" if name == "missing-yaml" else "absent.h5")
        summary = case / "campaign-output/power_matrix_summary.h5"
        if name == "missing-yaml":
            assert not summary.exists()
            continue
        with h5py.File(summary) as f:
            assert f["meta"].attrs["model_file"] == "rm3_regular_waves.model.yaml"
            assert f["meta"].attrs["hydro_template"] == "rm3_regular_waves.hydro.yaml"
            if name == "campaign-valid":
                assert f["cells/status"][0] == 0 and f["cells/exit_code"][0] == 0
                assert np.isfinite(f["cells/mean_absorbed_power_W"][0]) and f["cells/mean_absorbed_power_W"][0] > 0
                power_w = f["cells/mean_absorbed_power_W"][0]
                assert f["aep"].attrs["matched_cells"] == 1
                assert list(f["cells/status"][:]) == [0, 0]
                assert f["aep"].attrs["annual_energy_Wh"] == power_w * 0.885 * 8766
            else:
                assert f["cells/status"][0] == 2 and f["cells/exit_code"][0] != 0
                assert np.isnan(f["cells/mean_absorbed_power_W"][0])
                assert "aep" not in f and "timeseries" not in f

    write_failure = prepare(root, "write-failure")
    (write_failure / "outputs").write_text("output path is a regular file")
    run(exe, write_failure, ".", "--nogui", error="Could not initialize results")

    still = prepare(root, "still")
    path = next(still.glob("*.hydro.yaml"))
    path.write_text(path.read_text().replace("type: regular", "type: still"))
    run(exe, still, ".", "--nogui")
    dry = prepare(root, "no-hydro")
    setup = next(dry.glob("*.setup.yaml"))
    setup.write_text(re.sub(r"^hydro_file:.*\n", "", setup.read_text(), flags=re.MULTILINE))
    run(exe, dry, ".", "--nogui")
    z = "model/bodies/body1/position"
    assert results(dry)[z][-1, 2] < results(still)[z][-1, 2] - 1.0


def check_kernel_grids(root, exe):
    control = prepare(root, "full-grid")
    run(exe, control, ".", "--nogui")
    full = results(control)
    zero = prepare(root, "zero-truncation")
    path = next(zero.glob("*.hydro.yaml"))
    path.write_text(path.read_text().replace("method: rirf_convolution",
                                            "method: rirf_convolution\n    truncation_time: 0"))
    run(exe, zero, ".", "--nogui")
    explicit = results(zero)
    assert full.keys() == explicit.keys()
    for key in full:
        np.testing.assert_array_equal(full[key], explicit[key], err_msg=key)
    for method in ("frequency_domain", "irf_convolution"):
        case = prepare(root, method)
        bem = case / "shorter.h5"
        shutil.copyfile(root / "assets/hydroData/rm3.h5", bem)
        with h5py.File(bem, "r+") as f:
            irf = f["body2/hydro_coeffs/excitation/impulse_response_fun"]
            times = irf["t"][1:-1]
            values = irf["f"][:, :, 1:-1]
            del irf["f"], irf["t"]
            irf["t"], irf["f"] = times, values
        path = next(case.glob("*.hydro.yaml"))
        path.write_text(path.read_text().replace("../assets/hydroData/rm3.h5", "shorter.h5") +
                        f"\n  excitation:\n    method: {method}\n")
        if method == "irf_convolution":
            run(exe, case, ".", "--nogui", error="body2/hydro_coeffs/excitation/impulse_response_fun/t")
        else:
            run(exe, case, ".", "--nogui")
            data = results(case)
            for key in full:
                np.testing.assert_array_equal(full[key], data[key], err_msg=key)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--exe", required=True, type=Path)
    parser.add_argument("--mooring", action="store_true")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="seastack_hydro_") as temp:
        root = Path(temp)
        shutil.copytree(RM3 / "assets", root / "assets")
        exe = args.exe.resolve()
        check_order(root, exe)
        check_export(root, exe, args.mooring)
        check_sources(root, exe)
        check_kernel_grids(root, exe)


if __name__ == "__main__":
    main()
