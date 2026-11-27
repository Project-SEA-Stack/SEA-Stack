#!/usr/bin/env python3
"""Compare RM3 decay heave in metres; both test modes run for 40 s."""

from compare_displacements import compare

if __name__ == "__main__":
    raise SystemExit(compare("rm3_decay", "RM3 Decay Test",
                             ["Float Heave (m)", "Plate Heave (m)"], 4000))
