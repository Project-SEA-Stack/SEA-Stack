"""Check named BEM dataset diagnostics and equivalent scalar/vector layouts."""

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import h5py
import numpy as np


RM3 = Path(__file__).resolve().parents[2] / "data/demos/run_seastack/rm3/assets/hydroData/rm3.h5"


def main(reader):
    with tempfile.TemporaryDirectory(prefix="seastack_bem_") as folder:
        path = Path(folder) / "input.h5"

        def check(field, replacement, valid=False):
            shutil.copyfile(RM3, path)
            with h5py.File(path, "r+") as f:
                old = f[field][()]
                del f[field]
                f[field] = replacement(old)
            ret = subprocess.run([reader, path, "2"], capture_output=True, timeout=30)
            text = (ret.stdout + ret.stderr).decode(errors="replace")
            if valid:
                assert ret.returncode == 0 and "rho=1000, depth=inf" in text, text
            else:
                assert ret.returncode == 1 and field in text and str(path) in text, text
            print(field, "accepted" if valid else "rejected")

        radiation = "body2/hydro_coeffs/radiation_damping/impulse_response_fun/"
        excitation = "body2/hydro_coeffs/excitation/"
        check("simulation_parameters/rho", lambda _: np.int32(1000), valid=True)
        check("simulation_parameters/water_depth", lambda _: "infinite", valid=True)
        check("simulation_parameters/w", np.ravel, valid=True)
        check("body2/properties/cg", np.transpose, valid=True)
        check("simulation_parameters/rho", lambda _: [1000.0, 1000.0])
        check("body2/properties/cg", lambda _: np.zeros((1, 1, 1)))
        check("body2/properties/cb", lambda _: np.zeros(2))
        check("body2/properties/body_number", lambda _: 1)
        check(radiation + "t", lambda _: [0.0])
        check(radiation + "t", lambda old: old[::-1])
        check(radiation + "K", lambda old: old[:, :-1, :])
        check(excitation + "phase", lambda old: old[:, :, :-1])
        check(excitation + "impulse_response_fun/t", lambda old: old[::-1])


if __name__ == "__main__":
    main(Path(sys.argv[1]).resolve())
