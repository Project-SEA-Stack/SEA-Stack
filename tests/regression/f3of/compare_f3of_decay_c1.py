#!/usr/bin/env python3
from compare_decay import compare

if __name__ == "__main__":
    raise SystemExit(compare("f3of_decay_c1", "F3OF Decay C1 Surge Decay",
                             [1e-6, 1e-10, 1e-10, 1e-10], [0]))
