#!/usr/bin/env python3
from compare_decay import compare

if __name__ == "__main__":
    raise SystemExit(compare("f3of_decay_c2", "F3OF Decay C2 Pitch Decay",
                             [1e-10, 1e-6, 1e-6, 1e-6], [1]))
