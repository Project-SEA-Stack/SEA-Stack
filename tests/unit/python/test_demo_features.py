"""Tests for the demo feature tools in data/demos/run_seastack/features.

h5_reader.py  : HDF5 results plotter (needs h5py, numpy, matplotlib).
MHKiT_writer.py: NDBC / spectrum-file to hydro YAML writer (needs mhkit,
                 ruamel.yaml, PyYAML). Its tests are skipped when MHKiT is
                 not installed; nothing here downloads NDBC data.

Run with pytest, or as a script (CTest). As a script, exit code 77 means that
pytest is missing or that pytest skipped at least one test; CTest then reports
the test as skipped, not as passed.

Analytic references:
  - Significant wave height Hm0 = 4 * sqrt(m0), m0 = integral S(f) df.
  - Bretschneider (Pierson-Moskowitz) spectrum
        S(f) = (5/16) Hs^2 fp^4 f^-5 exp(-5/4 (fp/f)^4)   [m^2/Hz]
    has m0 = Hs^2 / 16 over 0 < f < inf, and in closed form
        m_n = (Hs^2 / 16) (5/4)^(n/4) fp^n Gamma(1 - n/4).
  - Energy-equivalent regular wave height H = Hm0 / sqrt(2).

Published JONSWAP references:
  - IEC TS 62600-2 Annex C.2, as implemented by mhkit.wave.resource.
  - DNV-RP-C205 3.5.5: normalising factor A = 1 - 0.287 ln(gamma) and the
    period ratios Tz/Tp and T1/Tp as polynomials in gamma (1 <= gamma <= 7).
  - Goda's JONSWAP formula (also used by OpenFOAM's GodaJONSWAP).
  - Hasselmann et al. (1973) peak widths 0.07 / 0.09 (used by all of the above).
"""

import importlib.util
import math
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

os.environ.setdefault("MPLBACKEND", "Agg")

try:
    import pytest
except ImportError:  # CTest SKIP_RETURN_CODE
    if __name__ == "__main__":
        print("pytest is not installed; skipping test_demo_features")
        sys.exit(77)
    raise

REPO_ROOT = Path(__file__).resolve().parents[3]
FEATURES_DIR = REPO_ROOT / "data" / "demos" / "run_seastack" / "features"
SPHERE_DIR = REPO_ROOT / "data" / "demos" / "run_seastack" / "iea_sphere"


def _import_from(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def bretschneider(freq, hs, tp):
    """Closed-form Bretschneider spectrum S(f) [m^2/Hz]."""
    import numpy as np

    fp = 1.0 / tp
    f = np.asarray(freq, dtype=float)
    return (5.0 / 16.0) * hs**2 * fp**4 * f**-5 * np.exp(-1.25 * (fp / f) ** 4)


# --------------------------------------------------------------------------
# h5_reader.py
# --------------------------------------------------------------------------


@pytest.fixture(scope="module")
def reader():
    pytest.importorskip("h5py")
    pytest.importorskip("matplotlib")
    return _import_from(FEATURES_DIR / "h5_reader.py", "h5_reader")


@pytest.fixture()
def results_h5(tmp_path):
    """Minimal results file with the layout run_seastack writes."""
    h5py = pytest.importorskip("h5py")
    import numpy as np

    n = 11
    t = np.linspace(0.0, 1.0, n)
    path = tmp_path / "results.test.h5"
    with h5py.File(path, "w") as f:
        f["results/time/time"] = t
        for i, name in enumerate(("body1", "body2", "ground"), start=1):
            pos = np.zeros((n, 3))
            pos[:, 2] = i * t  # heave = i * t
            f[f"results/model/bodies/{name}/position"] = pos
            f[f"results/model/bodies/{name}/velocity"] = np.zeros((n, 3))
        torque = np.column_stack([t, 2 * t, 3 * t])
        f["results/model/joints/hinge/reaction1_force"] = np.zeros((n, 3))
        f["results/model/joints/hinge/reaction1_torque"] = torque
        f["results/model/tsdas/names"] = np.array([b"pto_a", b"pto_b"])
        for k, name in enumerate(("pto_a", "pto_b"), start=1):
            f[f"results/model/tsdas/{name}/absorbed_energy"] = k * t
            f[f"results/model/tsdas/{name}/absorbed_power"] = np.full(n, float(k))
            f[f"results/model/tsdas/{name}/reaction_force_body1"] = np.zeros((n, 3))
    return path


def test_reader_loads_bodies_joints_tsdas(reader, results_h5):
    import numpy as np

    time, data = reader.load_data(str(results_h5), None, ["position", "joint_torque", "energy"], None, None)
    assert time.shape == (11,)
    assert set(k for k in data if k.startswith("body")) == {"body1", "body2"}  # ground excluded
    np.testing.assert_allclose(data["body2"]["position"][:, 2], 2 * time)
    np.testing.assert_allclose(data["joint_hinge"]["joint_torque"][:, 1], 2 * time)
    np.testing.assert_allclose(data["tsda_pto_b"]["energy"], 2 * time)


def test_reader_selects_bodies_and_sums_tsdas(reader, results_h5):
    import numpy as np

    time, data = reader.load_data(str(results_h5), [2], ["position", "energy", "power"], None, ["all"])
    assert "body1" not in data and "body2" in data
    np.testing.assert_allclose(data["TSDA_total"]["energy"], 3 * time)  # 1*t + 2*t
    np.testing.assert_allclose(data["TSDA_total"]["power"], 3.0)


def test_reader_joint_torque_plot_title(reader, results_h5, monkeypatch):
    import matplotlib.pyplot as plt

    monkeypatch.setattr(plt, "show", lambda *a, **k: None)
    plt.close("all")
    time, data = reader.load_data(str(results_h5), None, ["joint_torque"], None, None)
    reader.plot_data(time, data, ["joint_torque"], ["heave"], None)
    ax = plt.gcf().axes[0]
    assert ax.get_title() == "Reaction Torque"
    assert ax.get_ylabel() == "Torque [N m]"
    plt.close("all")


def test_reader_list_outputs(reader, results_h5, capsys):
    reader.list_outputs(str(results_h5))
    out = capsys.readouterr().out
    assert "hinge" in out and "joint_torque" in out
    assert "pto_a" in out and "tsda_force" in out


def test_reader_without_path_gives_clear_error(reader, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["h5_reader.py"])
    with pytest.raises(SystemExit) as exc:
        reader.main()
    assert "path to a results .h5 file" in str(exc.value)


# --------------------------------------------------------------------------
# MHKiT_writer.py
# --------------------------------------------------------------------------


@pytest.fixture(scope="module")
def writer():
    pytest.importorskip("mhkit")
    pytest.importorskip("ruamel.yaml")
    pytest.importorskip("yaml")
    return _import_from(FEATURES_DIR / "MHKiT_writer.py", "MHKiT_writer")


def test_writer_regular_height_is_energy_equivalent(writer, monkeypatch):
    monkeypatch.setattr(writer, "args", SimpleNamespace(height=None, significant_height=None), raising=False)
    h_reg, _ = writer._resolve_height("regular", 2.0)
    h_irr, _ = writer._resolve_height("irregular", 2.0)
    assert h_reg == pytest.approx(2.0 / math.sqrt(2.0), rel=1e-12)
    assert h_irr == pytest.approx(2.0, rel=1e-12)

    monkeypatch.setattr(writer, "args", SimpleNamespace(height=None, significant_height=3.0), raising=False)
    assert writer._resolve_height("regular", 2.0)[0] == pytest.approx(3.0 / math.sqrt(2.0), rel=1e-12)


@pytest.mark.parametrize("hs,tp", [(1.0, 6.0), (2.5, 9.0), (6.0, 14.0)])
def test_writer_spectra_match_hm0_and_bretschneider(writer, hs, tp):
    import numpy as np
    from scipy import integrate

    f = np.linspace(0.005, 1.0, 4000)
    s_pm = writer.pm_spectrum(f, hs, tp)
    s_js = writer.jonswap_spectrum(f, hs, tp, gamma=3.3)
    for s in (s_pm, s_js):
        assert 4.0 * math.sqrt(integrate.trapezoid(s, f)) == pytest.approx(hs, rel=0.01)
    # PM shape against the closed form (independent of the writer's normalisation)
    s_ref = bretschneider(f, hs, tp)
    assert np.max(np.abs(s_pm - s_ref)) < 0.01 * np.max(s_ref)
    # JONSWAP peak at fp
    assert f[np.argmax(s_js)] == pytest.approx(1.0 / tp, abs=2 * (f[1] - f[0]))


def test_writer_load_spectrum_file_layouts(writer, tmp_path):
    import numpy as np

    freq = np.array([0.30, 0.10, 0.20, 0.40])
    dens = np.array([3.0, 1.0, 2.0, 4.0])
    rows = tmp_path / "rows.txt"
    rows.write_text("# two rows\n" + " ".join(map(str, freq)) + "\n" + ",".join(map(str, dens)) + "\n")
    cols = tmp_path / "cols.txt"
    cols.write_text("freq dens\n" + "\n".join(f"{a} {b}  % c" for a, b in zip(freq, dens)) + "\n")
    for path in (rows, cols):
        f, s = writer.load_spectrum_file(str(path))
        np.testing.assert_allclose(f, [0.1, 0.2, 0.3, 0.4])
        np.testing.assert_allclose(s, [1.0, 2.0, 3.0, 4.0])

    bad = tmp_path / "bad.txt"
    bad.write_text("0.1 0.2 0.3\n1 -2 3\n")
    with pytest.raises(ValueError):
        writer.load_spectrum_file(str(bad))


def test_writer_yaml_round_trip_keeps_comments(writer, tmp_path):
    path = tmp_path / "case.hydro.yaml"
    path.write_text(
        "# header comment\n"
        "hydrodynamics:\n"
        "  bodies:\n"
        "    - name: body1   # inline body comment\n"
        "      h5_file: ../assets/hydroData/sphere.h5\n"
        "  waves:\n"
        "    # waves comment\n"
        "    type: regular\n"
        "    height: 2.0  # crest-to-trough [m]\n"
        "    period: 8.0\n"
    )
    data = writer._load_hydro_yaml(str(path))
    data["hydrodynamics"]["waves"]["height"] = 1.25
    writer._dump_hydro_yaml(data, str(path))
    text = path.read_text()
    for comment in ("# header comment", "# inline body comment", "# waves comment", "# crest-to-trough [m]"):
        assert comment in text
    assert re.search(r"height:\s*1\.25", text)


def _find_run_seastack():
    exe = os.environ.get("SEASTACK_RUN_SEASTACK")
    if exe and Path(exe).is_file():
        return Path(exe)
    for cand in ("build/bin/Release/run_seastack.exe", "build/bin/run_seastack", "build/bin/Release/run_seastack"):
        p = REPO_ROOT / cand
        if p.is_file():
            return p
    return None


def test_writer_spectrum_file_end_to_end(writer, tmp_path):
    """Spectrum file -> eta record + hydro YAML -> short run_seastack run (offline)."""
    import numpy as np
    import yaml

    hs, tp, duration, dt = 2.0, 8.0, 60.0, 0.05

    # Case: sphere regular-wave case with an extra comment, plus its H5 file
    (tmp_path / "assets" / "hydroData").mkdir(parents=True)
    shutil.copy(SPHERE_DIR / "assets" / "hydroData" / "sphere.h5", tmp_path / "assets" / "hydroData")
    case = tmp_path / "case"
    shutil.copytree(SPHERE_DIR / "regular_waves_lin", case, ignore=shutil.ignore_patterns("outputs"))
    hydro = case / "iea_sphere_regular_waves_lin.hydro.yaml"
    hydro.write_text("# Sphere case - comment must survive the writer\n" + hydro.read_text())

    f = np.linspace(0.02, 1.0, 400)
    spec = case / "pm_spectrum.txt"
    spec.write_text("# Bretschneider Hs=2 m Tp=8 s\n" + "\n".join(f"{a:.6f} {b:.8e}" for a, b in zip(f, bretschneider(f, hs, tp))))

    proc = subprocess.run(
        [sys.executable, str(FEATURES_DIR / "MHKiT_writer.py"), str(hydro), "--spectrum_file", spec.name,
         "--no_plot", "--elevation_duration", str(duration), "--elevation_dt", str(dt), "--seed", "3"],
        capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=600)
    assert proc.returncode == 0, proc.stdout[-3000:] + proc.stderr[-3000:]

    # Hm0 of the file as reported by the writer: 4 sqrt(m0), m0 = Hs^2/16 (closed form)
    m = re.search(r"Hm0 = ([0-9.]+) m", proc.stdout)
    assert m, proc.stdout[-2000:]
    assert float(m.group(1)) == pytest.approx(hs, rel=0.01)

    # Hydro YAML points at the eta file and kept its comment
    text = hydro.read_text()
    assert "comment must survive the writer" in text
    waves = yaml.safe_load(text)["hydrodynamics"]["waves"]
    assert waves["type"] == "irregular"
    eta_path = case / waves["eta_file"]
    assert eta_path.is_file()

    # Eta record: time:elevation, covers the duration, realised Hm0 near the target
    rec = np.array([[float(x) for x in line.split(":")] for line in eta_path.read_text().split()])
    assert rec[0, 0] == pytest.approx(0.0, abs=1e-9)
    assert rec[-1, 0] >= duration - dt
    assert 4.0 * np.std(rec[:, 1]) == pytest.approx(hs, rel=0.15)

    sim = yaml.safe_load(next(case.glob("*.simulation.yaml")).read_text())["simulation"]
    assert float(sim["end_time"]) == pytest.approx(duration)

    exe = _find_run_seastack()
    if exe is None:
        pytest.skip("run_seastack not found (set SEASTACK_RUN_SEASTACK); YAML checks passed")
    run = subprocess.run([str(exe), "--nogui", "--nobanner", "--quiet", str(case)],
                         capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=600)
    assert run.returncode == 0, run.stdout[-3000:] + run.stderr[-3000:]
    assert list((case / "outputs").glob("results*.h5")), "run_seastack wrote no results file"


# --------------------------------------------------------------------------
# MHKiT_writer.py: spectra and fitting against published references
# --------------------------------------------------------------------------

GAMMAS = (1.0, 1.5, 3.3, 5.0, 7.0, 10.0)


def iec_jonswap(freq, hs, tp, gamma):
    """IEC TS 62600-2 JONSWAP (MHKiT), scaled to variance hs^2/16 on this grid."""
    import numpy as np
    from mhkit.wave.resource import jonswap_spectrum
    from scipy import integrate

    s = np.asarray(jonswap_spectrum(np.array(freq, dtype=float), float(tp), float(hs),
                                    gamma=float(gamma))).ravel()
    return s * (hs / 4.0) ** 2 / integrate.trapezoid(s, freq)


def goda_jonswap(freq, hs, tp, gamma):
    """Goda's JONSWAP formula. Its amplitude is defined on H1/3, not Hm0."""
    import numpy as np

    f = np.asarray(freq, dtype=float)
    beta = 0.0624 / (0.230 + 0.0336 * gamma - 0.185 / (1.9 + gamma)) * (1.094 - 0.01915 * math.log(gamma))
    sigma = np.where(f <= 1.0 / tp, 0.07, 0.09)
    r = np.exp(-((tp * f - 1.0) ** 2) / (2.0 * sigma**2))
    return beta * hs**2 / f / (tp * f) ** 4 * np.exp(-1.25 / (tp * f) ** 4) * gamma**r


@pytest.mark.parametrize("gamma", GAMMAS)
def test_jonswap_matches_iec_62600_2(writer, gamma):
    import numpy as np

    f = np.linspace(0.02, 0.50, 481)  # peak, shoulders and tail
    for hs, tp in ((2.0, 10.0), (0.8, 4.5), (6.0, 15.0)):
        ref = iec_jonswap(f, hs, tp, gamma)
        np.testing.assert_allclose(writer.jonswap_spectrum(f, hs, tp, gamma=gamma), ref,
                                   rtol=1e-10, atol=1e-12 * ref.max())


@pytest.mark.parametrize("gamma", GAMMAS)
def test_fit_recovers_published_spectra(writer, gamma):
    """Noiseless IEC and Goda spectra: the fit must return their gamma and Tp."""
    import numpy as np
    from scipy import integrate

    f = np.linspace(0.02, 0.50, 481)
    for s in (iec_jonswap(f, 2.0, 10.0, gamma), goda_jonswap(f, 2.0, 10.0, gamma)):
        hs = 4.0 * math.sqrt(integrate.trapezoid(s, f))
        g, error, tp, _ = writer.fit_jonswap_gamma(s, f, 10.0, hs)
        assert g == pytest.approx(gamma, abs=1e-6)
        assert tp == pytest.approx(10.0, abs=1e-6)
        assert error < 1e-6


def test_pm_period_ratios_match_closed_form(writer):
    import numpy as np
    from scipy import integrate

    f = np.geomspace(0.03, 10.0, 40000)
    s = writer.pm_spectrum(f, 2.0, 10.0)
    m = {n: integrate.trapezoid(f**n * s, f) for n in (-1, 0, 1, 2)}
    assert m[0] / m[1] / 10.0 == pytest.approx(1.0 / (1.25**0.25 * math.gamma(0.75)), rel=1e-4)
    assert math.sqrt(m[0] / m[2]) / 10.0 == pytest.approx(
        1.0 / (1.25**0.25 * math.sqrt(math.gamma(0.5))), rel=2e-4)
    assert m[-1] / m[0] / 10.0 == pytest.approx(1.25**-0.25 * math.gamma(1.25), rel=1e-4)


@pytest.mark.parametrize("gamma", [1.0, 2.0, 3.3, 5.0, 7.0])  # DNV's validity range
def test_jonswap_matches_dnv_rp_c205(writer, gamma):
    import numpy as np
    from scipy import integrate

    f = np.geomspace(0.03, 10.0, 40000)
    s = writer.jonswap_spectrum(f, 2.0, 10.0, gamma=gamma)
    m0, m1, m2 = (integrate.trapezoid(f**n * s, f) for n in (0, 1, 2))
    tz_tp = 0.6673 + 0.05037 * gamma - 0.006230 * gamma**2 + 0.0003341 * gamma**3
    t1_tp = 0.7303 + 0.04936 * gamma - 0.006556 * gamma**2 + 0.0003610 * gamma**3
    assert math.sqrt(m0 / m2) / 10.0 == pytest.approx(tz_tp, rel=0.003)
    assert m0 / m1 / 10.0 == pytest.approx(t1_tp, rel=0.003)
    # S_J = A(gamma) * S_PM * gamma^r, and r = 1 at the peak
    factor = np.interp(0.1, f, s) / (np.interp(0.1, f, writer.pm_spectrum(f, 2.0, 10.0)) * gamma)
    assert factor == pytest.approx(1.0 - 0.287 * math.log(gamma), rel=0.02)


def test_fit_on_uneven_and_mixed_grids(writer):
    import numpy as np
    import pandas as pd

    f = np.concatenate([np.arange(0.02, 0.35, 0.005), np.arange(0.35, 0.486, 0.01)])  # NDBC-like
    fit = writer.fit_spectrum(pd.Series(iec_jonswap(f, 2.0, 10.0, 3.3), index=f))
    assert (fit.gamma, fit.tp) == (pytest.approx(3.3, abs=1e-3), pytest.approx(10.0, abs=1e-3))
    assert fit.error < 1e-3 < fit.pm_error
    assert fit.n_peaks == 1 and not fit.gamma_bound and not fit.tp_bound

    mixed = iec_jonswap(f, 1.5, 16.0, 3.3) + iec_jonswap(f, 1.5, 6.0, 3.3)
    fit = writer.fit_spectrum(pd.Series(mixed, index=f))
    assert fit.n_peaks == 2 and fit.error > 0.2


def test_fit_works_in_a_fresh_import(writer):
    code = ("import sys, numpy as np\n"
            f"sys.path.insert(0, {str(FEATURES_DIR)!r})\n"
            "import MHKiT_writer as w\n"
            "f = np.linspace(0.02, 0.5, 97)\n"
            "print(w.fit_jonswap_gamma(w.jonswap_spectrum(f, 2.0, 10.0), f, 10.0, 2.0)[0])\n")
    proc = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, timeout=300)
    assert proc.returncode == 0, proc.stderr[-2000:]
    assert float(proc.stdout.split()[-1]) == pytest.approx(3.3, abs=1e-6)


@pytest.mark.parametrize("freq,dens,message", [
    ("0.1 0.2 0.2", "1 2 3", "strictly increasing"),
    ("0.1 0.2 0.3", "1 nan 3", "NaN"),
    ("0.1 0.2 0.3", "0 0 0", "no energy"),
])
def test_spectrum_file_rejects_unusable_data(writer, tmp_path, freq, dens, message):
    path = tmp_path / "bad.txt"
    path.write_text(f"{freq}\n{dens}\n")
    with pytest.raises(ValueError, match=message):
        writer.load_spectrum_file(str(path))


# --------------------------------------------------------------------------
# MHKiT_writer.py: command line, run in-process with NDBC replaced (offline)
# --------------------------------------------------------------------------


def _times(year):
    import pandas as pd

    return pd.DatetimeIndex([f"{year}-01-01 00:40", f"{year}-01-01 01:40",
                             f"{year}-02-01 00:40", f"{year}-03-05 00:40"])


def fake_ndbc(writer, monkeypatch, records, directional_times=None):
    """Serve records {year: (freq, density)} as if downloaded from NDBC.

    Returns the list of archive file names the writer asked for.
    """
    import numpy as np
    import pandas as pd
    import xarray as xr

    requested = []
    available = pd.DataFrame({"year": [str(y) for y in records], "filename": [f"file{y}" for y in records]})

    def request_data(parameter, filenames):
        requested.extend(filenames)
        out = {}
        for name in filenames:
            year = name[4:]
            freq, dens = records[int(year)]
            out[year] = pd.DataFrame(np.tile(dens, (len(_times(year)), 1)), index=_times(year), columns=freq)
        return out

    def request_directional_data(buoy, year):
        freq, dens = records[int(year)]
        times = _times(year) if directional_times is None else directional_times
        ones = np.ones((freq.size, times.size))
        s = 8.0  # cos2s: r1 = s/(s+1), r2 = s(s-1)/((s+1)(s+2)), coming from 90 deg
        return xr.Dataset(
            {name: (("frequency", "date"), values) for name, values in (
                ("swden", dens[:, None] * ones), ("swdir", 90.0 * ones), ("swdir2", 90.0 * ones),
                ("swr1", s / (s + 1) * ones), ("swr2", s * (s - 1) / ((s + 1) * (s + 2)) * ones))},
            coords={"frequency": freq, "date": times})

    monkeypatch.setattr(writer.ndbc, "available_data", lambda parameter, buoy: available)
    monkeypatch.setattr(writer.ndbc, "request_data", request_data)
    monkeypatch.setattr(writer.ndbc, "to_datetime_index", lambda parameter, data: data)
    monkeypatch.setattr(writer.ndbc, "get_buoy_metadata", lambda buoy: {"Water depth": "100 m"})
    monkeypatch.setattr(writer.ndbc, "request_directional_data", request_directional_data)
    return requested


def run_writer(writer, monkeypatch, capsys, *args):
    """writer.main() with these arguments; returns (exit code, output)."""
    import matplotlib.pyplot as plt

    monkeypatch.setattr(plt, "show", lambda *a, **k: None)
    monkeypatch.setattr(sys, "argv", ["MHKiT_writer.py", *map(str, args), "--no_plot"])
    code = 0
    try:
        writer.main()
    except SystemExit as exc:
        code = exc.code or 0
    plt.close("all")
    out = capsys.readouterr()
    return code, out.out + out.err


def record(tp=10.0, gamma=3.3, hs=2.0):
    import numpy as np

    f = np.linspace(0.02, 0.50, 97)  # 0.005 Hz
    return f, iec_jonswap(f, hs, tp, gamma)


@pytest.fixture()
def sphere_case(tmp_path):
    """Copy of the sphere regular-wave case; returns its hydro YAML."""
    (tmp_path / "assets" / "hydroData").mkdir(parents=True)
    shutil.copy(SPHERE_DIR / "assets" / "hydroData" / "sphere.h5", tmp_path / "assets" / "hydroData")
    shutil.copytree(SPHERE_DIR / "regular_waves_lin", tmp_path / "case", ignore=shutil.ignore_patterns("outputs"))
    return tmp_path / "case" / "iea_sphere_regular_waves_lin.hydro.yaml"


def waves_of(hydro):
    import yaml

    return yaml.safe_load(hydro.read_text())["hydrodynamics"]["waves"]


def set_waves(writer, hydro, **waves):
    data = writer._load_hydro_yaml(str(hydro))
    data["hydrodynamics"]["waves"] = waves
    writer._dump_hydro_yaml(data, str(hydro))


JONSWAP_ARGS = ("--buoy", "1", "--type", "irregular", "--spectrum", "jonswap")


def test_writer_saves_fitted_or_fixed_period(writer, monkeypatch, capsys, sphere_case):
    import numpy as np

    f, s = record(tp=10.23)  # between frequency bins
    fake_ndbc(writer, monkeypatch, {2020: (f, s)})

    code, out = run_writer(writer, monkeypatch, capsys, sphere_case, *JONSWAP_ARGS)
    assert code == 0, out
    waves = waves_of(sphere_case)
    assert waves["period"] == pytest.approx(10.23, abs=1e-3)
    assert waves["gamma"] == pytest.approx(3.3, abs=1e-3)
    # the saved (rounded) values reproduce the measured spectrum
    model = writer.jonswap_spectrum(f, waves["height"], waves["period"], gamma=waves["gamma"])
    np.testing.assert_allclose(model, s, atol=2e-3 * s.max())

    code, out = run_writer(writer, monkeypatch, capsys, sphere_case, *JONSWAP_ARGS, "--period", "8")
    assert code == 0, out
    assert waves_of(sphere_case)["period"] == 8.0
    assert waves_of(sphere_case)["gamma"] < 2.0  # refitted with Tp held at 8 s

    for spectrum_args in ((), ("--spectrum", "pm")):  # default and explicit PM
        code, out = run_writer(writer, monkeypatch, capsys, sphere_case, "--buoy", "1",
                               "--type", "irregular", *spectrum_args, "--period", "8")
        assert code == 0, out
        assert waves_of(sphere_case)["period"] == 8.0


def test_writer_height_aliases_change_amplitude_only(writer, monkeypatch, capsys, sphere_case):
    fake_ndbc(writer, monkeypatch, {2020: record()})
    written = []
    for flag in ("--Hs", "--height"):
        code, out = run_writer(writer, monkeypatch, capsys, sphere_case, *JONSWAP_ARGS, flag, "4")
        assert code == 0, out
        written.append(waves_of(sphere_case))
    assert written[0] == written[1]
    assert written[0]["height"] == 4.0
    assert written[0]["gamma"] == pytest.approx(3.3, abs=1e-3)


def test_writer_mode_changes_leave_one_wave_source(writer, monkeypatch, capsys, sphere_case):
    fake_ndbc(writer, monkeypatch, {2020: record()})
    set_waves(writer, sphere_case, type="irregular", seed=7, ramp_duration=5.0, depth=50.0,
              discretization={"n_omega": 32, "n_theta": 21},
              partitions=[{"spectrum": "jonswap", "Hs": 1.0, "Tp": 6.0, "gamma": 2.0}])
    kept = {"seed": 7, "ramp_duration": 5.0, "depth": 50.0}

    def write(*args):
        code, out = run_writer(writer, monkeypatch, capsys, sphere_case, "--buoy", "1", *args)
        assert code == 0, out
        waves = waves_of(sphere_case)
        for key in ("ramp_duration", "depth"):
            assert waves[key] == kept[key]
        return waves

    waves = write("--type", "irregular", "--spectrum", "jonswap")
    assert not {"partitions", "discretization"} & set(waves) and waves["seed"] == 7

    waves = write("--type", "irregular", "--spectrum", "custom", "--year", "2020",
                  "--elevation_duration", "60")
    assert "eta_file" in waves and not {"height", "period", "gamma", "spectrum"} & set(waves)

    waves = write("--type", "irregular", "--spectrum", "jonswap")
    assert not {"eta_file", "nfrequencies"} & set(waves)

    data = writer._load_hydro_yaml(str(sphere_case))
    data["hydrodynamics"]["waves"]["nfrequencies"] = 200  # a deliberate resolution setting
    writer._dump_hydro_yaml(data, str(sphere_case))
    waves = write("--type", "irregular", "--spectrum", "pm")
    assert "gamma" not in waves and waves["nfrequencies"] == 200

    write("--type", "irregular", "--spectrum", "jonswap")
    waves = write("--type", "regular", "--seed", "7")
    assert not {"gamma", "spectrum", "partitions", "eta_file"} & set(waves)


@pytest.mark.parametrize("args", [("--gamma", "40"), ("--gamma", "nan"), ("--period", "0"),
                                  ("--Hs", "inf")])
def test_writer_rejects_bad_numbers_before_writing(writer, monkeypatch, capsys, sphere_case, args):
    fake_ndbc(writer, monkeypatch, {2020: record()})
    before = sphere_case.read_bytes()
    code, out = run_writer(writer, monkeypatch, capsys, sphere_case, *JONSWAP_ARGS, *args)
    assert code == 2 and "must be" in out
    assert sphere_case.read_bytes() == before


def test_writer_fails_without_waves_section(writer, monkeypatch, capsys, sphere_case, tmp_path):
    fake_ndbc(writer, monkeypatch, {2020: record()})
    sphere_case.write_text("hydrodynamics:\n  bodies: []\n")
    case = sphere_case.parent
    spec = case / "spec.txt"
    spec.write_text("\n".join(f"{a} {b}" for a, b in zip(*record())))
    _directional_csv(case / "dir.csv")
    before = {p.name: p.read_bytes() for p in case.iterdir() if p.is_file()}
    for args in (JONSWAP_ARGS, ("--spectrum_file", "spec.txt"),
                 ("--direction_file", "dir.csv", "--partitions")):
        code, out = run_writer(writer, monkeypatch, capsys, sphere_case, *args)
        assert code == 1 and "hydrodynamics.waves" in out, out
    assert {p.name: p.read_bytes() for p in case.iterdir() if p.is_file()} == before


def _directional_csv(path, bearing=90.0, gamma=3.3, s=8.0):
    """96 frequencies x 36 directions, cos2s spreading, m^2/Hz/deg."""
    import numpy as np

    f = np.linspace(0.025, 0.500, 96)
    theta = np.arange(0.0, 360.0, 10.0)
    d = np.abs(np.cos(0.5 * np.radians(theta - bearing))) ** (2 * s)
    d /= d.sum() * 10.0
    table = iec_jonswap(f, 2.0, 10.0, gamma)[:, None] * d[None, :]
    rows = ["frequency," + ",".join(f"{t:g}" for t in theta)]
    rows += [",".join(f"{v:.12g}" for v in (fi, *row)) for fi, row in zip(f, table)]
    path.write_text("\n".join(rows) + "\n")


def test_writer_directional_partition_recovers_system(writer, monkeypatch, capsys, sphere_case):
    _directional_csv(sphere_case.parent / "dir.csv")
    code, out = run_writer(writer, monkeypatch, capsys, sphere_case, "--direction_file", "dir.csv",
                           "--partitions", "1")
    assert code == 0, out
    (part,) = waves_of(sphere_case)["partitions"]
    assert part["Hs"] == pytest.approx(2.0, abs=0.005)
    assert part["Tp"] == pytest.approx(10.0, abs=0.01)
    assert part["gamma"] == pytest.approx(3.3, abs=0.02)
    assert part["direction"] == pytest.approx(180.0, abs=0.1)
    assert part["spreading"]["s"] == pytest.approx(8.0, abs=0.05)


@pytest.mark.parametrize("args", [
    ("--date", "2020-01-01", "--gamma", "1.0", "3.3"),
    ("--date", "2020-01-01", "--time", "00:40", "--Hs", "3"),
    ("--year", "2020", "--plot_spectrum_js", "jan", "feb", "--plot_spectrum_pm", "jan", "feb"),
    ("--year", "2020", "--plot_spectrum_js", "jan", "--plot_spectrum_pm", "jan", "--gamma", "2"),
    ("--year", "2019", "--plot_spectrum_js", "2020", "--plot_spectrum_pm", "2020", "--height", "3"),
    ("--year", "2019", "2020", "--gamma", "2", "--Hs", "3"),
])
def test_writer_plots_use_the_same_fit(writer, monkeypatch, capsys, tmp_path, args):
    requested = fake_ndbc(writer, monkeypatch, {2018: record(), 2019: record(), 2020: record()})
    monkeypatch.chdir(tmp_path)  # the single-month plot saves a PNG to the working directory
    if "--plot_spectrum_js" not in args:
        args = (*args, "--plot_spectrum_js", "--plot_spectrum_pm")
    code, out = run_writer(writer, monkeypatch, capsys, "--buoy", "1", *args)
    assert code == 0, out
    fits = re.findall(r"(?<!Manual )gamma=(\d+\.\d+)", out)
    assert fits and set(fits) == {"3.300"}, out
    assert "file2018" not in requested  # only the selected years are downloaded


@pytest.mark.parametrize("plot", [("--partitions", "1"), ("--plot_wavedirection",),
                                  ("--plot_wavedirection_cos",)])
def test_writer_directional_selection_has_no_substitutes(writer, monkeypatch, capsys, sphere_case, plot):
    fake_ndbc(writer, monkeypatch, {2019: record(), 2020: record()},
              directional_times=_times(2020)[:2])
    path = [sphere_case] if plot[0] == "--partitions" else []
    before = sphere_case.read_bytes()

    code, out = run_writer(writer, monkeypatch, capsys, *path, "--buoy", "1", "--year", "2019", "2020", *plot)
    assert code == 1 and "one year at a time" in out, out
    # February has spectra but no directional record
    code, out = run_writer(writer, monkeypatch, capsys, *path, "--buoy", "1", "--date",
                           "2020-01-01", "2020-02-01", *plot)
    assert code == 1 and "no directional record for 2020-02-01" in out, out
    assert sphere_case.read_bytes() == before

    code, out = run_writer(writer, monkeypatch, capsys, *path, "--buoy", "1", "--date", "2020-01-01", *plot)
    assert code == 0, out
    assert "Records used: 2020-01-01 00:40, 2020-01-01 01:40" in out


def test_writer_eta_record_truncation(writer, monkeypatch, capsys, sphere_case):
    case = sphere_case.parent
    (case / "spec.txt").write_text("\n".join(f"{a} {b}" for a, b in zip(*record())))

    def write(dt, *extra):
        return run_writer(writer, monkeypatch, capsys, sphere_case, "--spectrum_file", "spec.txt",
                          "--elevation_duration", "600", "--elevation_dt", dt, *extra)

    code, out = write(0.05)
    assert code == 0 and "resolved by this record: 100.00%" in out, out

    before = sphere_case.read_bytes()
    code, out = write(4.0)  # Nyquist 0.125 Hz cuts off much of a 10 s sea
    assert code == 1 and "would be lost" in out, out
    code, out = write(40.0, "--allow_truncation")  # Nyquist 0.0125 Hz: nothing left
    assert code == 1 and "no spectral energy" in out, out
    assert sphere_case.read_bytes() == before

    code, out = write(4.0, "--allow_truncation")
    assert code == 0, out
    kept = float(re.search(r"record: ([0-9.]+)%", out).group(1)) / 100.0
    target = float(re.search(r"target ([0-9.]+) m", out).group(1))
    assert target == pytest.approx(2.0 * math.sqrt(kept), rel=0.02)  # lost energy is not moved


@pytest.mark.parametrize("mode", ["jonswap", "partitions"])
def test_writer_parametric_case_runs(writer, monkeypatch, capsys, sphere_case, mode):
    """Parametric writer output accepted by the solver."""
    case = sphere_case.parent
    if mode == "jonswap":
        fake_ndbc(writer, monkeypatch, {2020: record()})
        args = JONSWAP_ARGS
    else:
        _directional_csv(case / "dir.csv", bearing=270.0)  # travels along +X
        args = ("--direction_file", "dir.csv", "--partitions", "1")
    code, out = run_writer(writer, monkeypatch, capsys, sphere_case, *args,
                           "--elevation_duration", "20", "--ramp_time", "5")
    assert code == 0, out

    exe = _find_run_seastack()
    if exe is None:
        pytest.skip("run_seastack not found (set SEASTACK_RUN_SEASTACK); YAML checks passed")
    run = subprocess.run([str(exe), "--nogui", "--nobanner", "--quiet", str(case)],
                         capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=600)
    assert run.returncode == 0, run.stdout[-3000:] + run.stderr[-3000:]
    assert list((case / "outputs").glob("results*.h5")), "run_seastack wrote no results file"


class _SkipRecorder:
    """pytest plugin: collects the tests that were skipped."""

    def __init__(self):
        self.skipped = []

    def pytest_runtest_logreport(self, report):
        if report.skipped:
            self.skipped.append(report.nodeid)


if __name__ == "__main__":
    recorder = _SkipRecorder()
    status = pytest.main([__file__, "-q", "-rs"], plugins=[recorder])
    if status == 0 and recorder.skipped:
        # A run that left tests out must not count as passed: report it to
        # CTest as skipped (SKIP_RETURN_CODE).
        print(f"{len(recorder.skipped)} test(s) skipped; reporting test_demo_features as skipped")
        sys.exit(77)
    sys.exit(status)
