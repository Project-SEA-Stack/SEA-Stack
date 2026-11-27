#!/usr/bin/env python3
"""Compare OSWEC flap pitch with state-space radiation."""

from compare_oswec_decay import compare

if __name__ == "__main__":
    raise SystemExit(compare("OSWEC Decay Test (State-Space) - Flap Pitch",
                             "oswec_decay_ss", (5e-4, 0.05)))
