#!/usr/bin/env python3
"""Compare RM3 regular-wave heave and drift in metres."""

from compare_displacements import compare

if __name__ == "__main__":
    # The 200 s run records the post-step state of its final iteration at 200.01 s.
    raise SystemExit(compare("rm3_reg_waves", "RM3 Regular Waves Test",
                             ["Float Heave (m)", "Plate Heave (m)", "Float Drift (x) (m)"], 20001))
