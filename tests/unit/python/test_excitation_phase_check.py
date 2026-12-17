"""A BEM file with conjugated excitation phases is flagged and stops a wave run.

Makes exp(-i*omega*t) copies of shipped BEM files (phase negated, as an
unconverted Capytaine writer produces) and runs test_excitation_phase_convention
on them, then checks that scripts/fix_capytaine_excitation_phase.py turns a
flagged file back into one that passes.
"""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

try:
    import h5py
    import numpy as np
except ImportError:
    print("h5py or numpy not available: skipped")
    sys.exit(77)

ROOT = Path(__file__).resolve().parents[3]
DEMOS = ROOT / "data/demos/run_seastack"
FIX = ROOT / "scripts/fix_capytaine_excitation_phase.py"
CASES = [("iea_sphere/assets/hydroData/sphere.h5", 1),      # one body at the origin, one heading
         ("rm3/assets/hydroData/rm3.h5", 2),                # two bodies at the origin
         ("5sa/assets/hydroData/5sa.h5", 5),                # five bodies up to 162 m from the origin
         ("oswec/assets/hydroData/oswec.h5", 2)]            # shallow water, ten headings


def conjugate(path):
    with h5py.File(path, "r+") as f:
        for name in (k for k in f if k.startswith("body")):
            exc = f[f"{name}/hydro_coeffs/excitation"]
            exc["phase"][...] = -exc["phase"][...]
            for part in ("re", "im"):
                if part in exc:
                    exc[part][...] = exc[part][...] * (-1.0 if part == "im" else 1.0)
            irf = exc.get("impulse_response_fun")
            if irf is not None and "f" in irf:
                irf["f"][...] = irf["f"][...][..., ::-1]


def main(checker):
    with tempfile.TemporaryDirectory(prefix="seastack_phase_") as folder:
        for rel, bodies in CASES:
            path = Path(folder) / Path(rel).name
            shutil.copyfile(DEMOS / rel, path)
            conjugate(path)
            ret = subprocess.run([checker, str(path), str(bodies)], capture_output=True, timeout=120)
            text = (ret.stdout + ret.stderr).decode(errors="replace")
            assert ret.returncode == 0 and "0 failed" in text, f"{rel}: conjugated copy not handled\n{text}"
            print(rel, "conjugated copy flagged")

        # The shipped converter repairs a flagged file: the conjugated-mode run must now fail
        # on its first expectation (the file is no longer flagged).
        path = Path(folder) / "sphere.h5"
        ret = subprocess.run([sys.executable, str(FIX), str(path)], capture_output=True, timeout=120)
        assert ret.returncode == 0, (ret.stdout + ret.stderr).decode(errors="replace")
        with h5py.File(path, "r") as fixed, h5py.File(DEMOS / CASES[0][0], "r") as original:
            a = fixed["body1/hydro_coeffs/excitation/phase"][...]
            b = original["body1/hydro_coeffs/excitation/phase"][...]
            assert np.allclose(np.exp(1j * a), np.exp(1j * b)), "converter did not restore the phases"
        ret = subprocess.run([checker, str(path), "1"], capture_output=True, timeout=120)
        text = (ret.stdout + ret.stderr).decode(errors="replace")
        assert ret.returncode == 1 and "conjugated file: body flagged" in text, text
        print("converted file is no longer flagged")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))
