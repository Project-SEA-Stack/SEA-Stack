#!/usr/bin/env python3
"""Normalize the WEC-Sim reference of the RM3 hydraulic PTO verification case.

Reads raw/wecsim/*.csv (written by extract_wecsim_ref.py) and writes the
standard-format files in normalized/wecsim/. No sample is dropped or
resampled here. The only transformation is that the float heave of the
coupled run is given relative to its initial position (CONVENTIONS.md).
"""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import numpy as np
from normalize_utils import write_timeseries

HERE = os.path.dirname(os.path.abspath(__file__))
RAW = os.path.join(HERE, 'raw', 'wecsim')
NORMALIZED = os.path.join(HERE, 'normalized', 'wecsim')
MODEL = 'rm3_hydraulic_pto_wecsim'

SIGNS = "RelDisp, RelVel: float minus plate along z, RelDisp from the initial position"
POWER = "PtoForce opposes positive RelVel; absorbed power = -PtoForce * RelVel"


def main():
    # Open loop: time, rel_pos, rel_vel, F_pto, p_hp, p_lp (every 0.01 s sample).
    open_loop = np.loadtxt(os.path.join(RAW, 'open_loop_irregular_dt0p01.csv'), delimiter=',')
    write_timeseries(
        os.path.join(NORMALIZED, 'open_loop_irregular.txt'),
        open_loop,
        source='wecsim', model=MODEL,
        quantity='open_loop_pto_signals', units='s, m, m/s, N, Pa, Pa',
        columns='Time(s) RelDisp(m) RelVel(m/s) PtoForce(N) HpPressure(Pa) LpPressure(Pa)',
        extra_comments=[
            "WEC-Sim RM3_cHydraulic_PTO as shipped: irregular PM, Hs 2.5 m, Tp 8 s, seed 1, dt 0.01 s",
            "RelDisp and RelVel are also the input of the SEA-Stack open-loop replay",
            SIGNS, POWER,
        ],
    )
    print(f"Wrote normalized open-loop signals ({open_loop.shape[0]} rows)")

    # Coupled: time, float_z, rel_pos, rel_vel, F_pto, p_hp, p_lp (every 5th 0.005 s sample).
    coupled = np.loadtxt(os.path.join(RAW, 'coupled_regular_dt0p005_every5.csv'), delimiter=',')
    float_rest = coupled[0, 1]  # z of the float centre of gravity at t = 0 [m]
    coupled[:, 1] -= float_rest
    write_timeseries(
        os.path.join(NORMALIZED, 'coupled_regular.txt'),
        coupled,
        source='wecsim', model=MODEL,
        quantity='coupled_motions_and_pto_signals', units='s, m, m, m/s, N, Pa, Pa',
        columns='Time(s) FloatHeave(m) RelDisp(m) RelVel(m/s) PtoForce(N) HpPressure(Pa) LpPressure(Pa)',
        extra_comments=[
            "WEC-Sim RM3_cHydraulic_PTO with regularCIC, H 2.5 m, T 8 s, simu.b2b = 1, dt 0.005 s",
            "Every 5th sample of the WEC-Sim output (0.025 s apart)",
            f"FloatHeave: z of the float centre of gravity minus its initial value ({float_rest:g} m)",
            SIGNS, POWER,
        ],
    )
    print(f"Wrote normalized coupled signals ({coupled.shape[0]} rows)")


if __name__ == '__main__':
    main()
