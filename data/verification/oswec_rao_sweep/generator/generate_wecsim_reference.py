#!/usr/bin/env python3
"""
Generate the WEC-Sim OSWEC pitch RAO reference (raw/RAO_dat.xlsx) for oswec_rao_sweep.

Two steps (run them with any Python; only `extract` needs numpy and openpyxl):

  1. run      Drive WEC-Sim (MATLAB, headless) once per wave period and write the pitch records.
              python generate_wecsim_reference.py run --work <scratch dir> --matlab <matlab.exe> \
                  --wecsim-example <WEC-Sim>/examples/OSWEC --h5 <SEA-Stack oswec.h5>
  2. extract  Extract the steady-state RAO from the records (single-frequency DFT of the last half of the
              record, the verification suite's own rao_extraction.extract_rao) and write raw/RAO_dat.xlsx and
              raw/GENERATION.json. Then run normalize.py to refresh normalized/wecsim/pitch_rao.txt.
              python generate_wecsim_reference.py extract --work <scratch dir>

Settings recorded in raw/GENERATION.json: WEC-Sim version and commit, regularCIC regular waves, ode4, dt, ramp,
run length, wave height, PTO damping 0, the sha256 of the hydrodynamic data file.
The WEC-Sim model is the OSWEC example (flap mass 127000 kg, inertia 1.85e6 kg m^2, fixed base, PTO at z = -8.9 m)
with its hydrodynamic data replaced by the SEA-Stack oswec.h5.
"""
import argparse, datetime, hashlib, json, os, shutil, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
DATA = HERE.parent                      # data/verification/oswec_rao_sweep
PERIODS = [4, 6, 8, 10, 12, 14, 16, 18, 18.5, 19, 19.25, 19.5, 20, 21, 22, 24]
TAG = "oswec_rao"


def sha256(p):
    h = hashlib.sha256()
    with open(p, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def git_head(path):
    try:
        out = subprocess.run(["git", "-C", str(path), "describe", "--tags", "--always", "--long"],
                             capture_output=True, text=True, check=True).stdout.strip()
        sha = subprocess.run(["git", "-C", str(path), "rev-parse", "HEAD"],
                             capture_output=True, text=True, check=True).stdout.strip()
        return out, sha
    except Exception:
        return "unknown", "unknown"


def cmd_run(a):
    work = Path(a.work).resolve()
    case = work / "case"
    rec = work / "records"
    if case.exists():
        shutil.rmtree(case)
    ex = Path(a.wecsim_example).resolve()
    for item in ("OSWEC.slx", "userDefinedFunctions.m", "geometry"):
        s = ex / item
        if s.is_dir():
            shutil.copytree(s, case / item)
        else:
            case.mkdir(parents=True, exist_ok=True)
            shutil.copy2(s, case / item)
    (case / "hydroData").mkdir()
    shutil.copy2(a.h5, case / "hydroData" / "oswec.h5")
    rec.mkdir(parents=True, exist_ok=True)
    env = os.environ.copy()
    env.update(OS_CASE=str(case), OS_OUT=str(rec), OS_TAG=TAG,
               OS_PERIODS=",".join(str(p) for p in PERIODS), OS_DT=str(a.dt), OS_END=str(a.end),
               OS_RAMP=str(a.ramp), OS_SOLVER=a.solver, OS_WAVETYPE=a.wavetype, OS_CIC=str(a.cic),
               OS_HEIGHT=str(a.height))
    log = work / "matlab.log"
    r = subprocess.run([a.matlab, "-batch", "os_sweep", "-sd", str(HERE), "-logfile", str(log)], env=env,
                       capture_output=True, text=True)   # MATLAB needs a valid stdout
    if r.returncode:
        sys.exit(f"MATLAB failed (exit {r.returncode}); see {log}")
    desc, sha = git_head(ex.parents[1])
    info = {
        "generator": "generate_wecsim_reference.py (+ os_sweep.m, wecSimInputFile.m)",
        "run_date": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
        "tool": "WEC-Sim", "wecsim_describe": desc, "wecsim_commit": sha,
        "wave_type": a.wavetype, "solver": a.solver, "dt_s": a.dt, "ramp_time_s": a.ramp,
        "end_time_s": a.end, "cic_end_time_s": a.cic, "wave_height_m": a.height,
        "periods_s": PERIODS, "pto_damping": 0.0, "pto_stiffness": 0.0,
        "hydro_h5": "oswec.h5", "hydro_h5_sha256": sha256(a.h5),
        "base": "fixed (OSWEC example constraint)", "pitch_signal": "output.bodies(1).position(:,5)",
    }
    (work / "run_info.json").write_text(json.dumps(info, indent=2) + "\n")
    print("records:", rec)


def cmd_extract(a):
    import numpy as np
    import openpyxl
    sys.path.insert(0, str(HERE.parents[3] / "tests" / "verification" / "utilities"))
    from rao_extraction import extract_rao
    work = Path(a.work).resolve()
    info = json.loads((work / "run_info.json").read_text())
    rows, details = [], []
    for T in info["periods_s"]:
        f = work / "records" / f"{TAG}_T{T:.3f}.csv"
        head = f.open().readline()
        amp = float(head.split("amplitude=")[1].split()[0])
        arr = np.loadtxt(f, delimiter=",", comments="#")
        t, y = arr[:, 0], arr[:, 1]
        res = extract_rao(t, y, 2 * np.pi / T, amp, steady_state_fraction=0.5)
        pitch_amp = res["rao_amplitude"] * amp
        rows.append((T, pitch_amp, pitch_amp / info["wave_height_m"], info["wave_height_m"]))
        details.append({"period_s": T, "record_end_s": float(t[-1]), "stationarity_ok": bool(res["stationarity_ok"]),
                        "pitch_amplitude_rad": pitch_amp, "rao_rad_per_m": res["rao_amplitude"],
                        "record_sha256": sha256(f)})
    wb = openpyxl.Workbook()
    ws = wb.active
    ws.title = "PTO_damping=0.0"
    ws.append(["Wave Period (s)", "Pitch", "RAO", "Wave height (m)"])
    for r in rows:
        ws.append(list(r))
    wb.properties.creator = "generate_wecsim_reference.py"
    out = DATA / "raw" / "RAO_dat.xlsx"
    wb.save(out)
    info.update({
        "extraction": "single-frequency DFT at the wave frequency over the last half of each record (mean removed), "
                      "rao_extraction.extract_rao(steady_state_fraction=0.5)",
        "xlsx_columns": "Pitch = pitch amplitude (rad); RAO = Pitch / wave height; normalize.py doubles RAO to rad per metre of wave amplitude",
        "xlsx_sha256": sha256(out), "periods": details,
    })
    (DATA / "raw" / "GENERATION.json").write_text(json.dumps(info, indent=2) + "\n")
    print("wrote", out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run")
    r.add_argument("--work", required=True)
    r.add_argument("--matlab", required=True)
    r.add_argument("--wecsim-example", required=True)
    r.add_argument("--h5", required=True)
    r.add_argument("--dt", type=float, default=0.03)
    r.add_argument("--end", type=float, default=2500.02)   # 83334 steps of 0.03 s; a whole number of steps
    r.add_argument("--ramp", type=float, default=0.0)
    r.add_argument("--cic", type=float, default=30.0)
    r.add_argument("--solver", default="ode4")
    r.add_argument("--wavetype", default="regularCIC")
    r.add_argument("--height", type=float, default=0.02)
    r.set_defaults(fn=cmd_run)
    e = sub.add_parser("extract")
    e.add_argument("--work", required=True)
    e.set_defaults(fn=cmd_extract)
    a = p.parse_args()
    a.fn(a)


if __name__ == "__main__":
    main()
