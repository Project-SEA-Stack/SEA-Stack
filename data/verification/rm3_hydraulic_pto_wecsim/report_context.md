#### Context for the matched result (not part of the pass/fail)

- **What is compared.** The registered test compares only the matched
  configuration (Config A) with WEC-Sim. The two other configurations below are
  context only: they are not compared with WEC-Sim here, have no limits, and
  take no part in the PASS, WARN or FAIL verdict.
- **v1 is a negative control, and its numbers are not physical.** v1 is the
  ideal rectifier with ideal make-up and empty accumulators on the WEC-Sim
  device (`--config v1`). Oil is created at the accumulator bounds, so the
  circuit is not closed. Open loop: 123.50 against 77.413 kW absorbed, force
  NRMSE 113 %. Coupled, both codes at 0.01 s: 378.9 against 185.542 kW, with
  4.557 m^3 of make-up oil.
- **Realistic (Config B) is a different, closed device and is not validated.**
  It uses the chamber bridge with engineering judgement values for hardware
  that could be built, and a generator torque `T = kp omega`. It is not expected
  to match WEC-Sim. Coupled, it absorbs about 386.1 kW with 0 make-up and 0
  blocked flow.
- **Source of these numbers.** They are copied from the case README,
  `data/verification/rm3_hydraulic_pto_wecsim/README.md` (section "Why the
  matched set is a verification case and not a default"), where the parameter
  sets are tabulated. v1 and realistic were not rerun for this report and are
  not registered tests; if the README changes, update this file with it.
