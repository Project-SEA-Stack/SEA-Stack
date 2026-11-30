"""RMS relative error of a simulated signal against its reference.

Used by run_tests.py (the packaged regression runner) and compare_results.py,
and installed beside them.
"""
import numpy as np

# Default limit on the RMS relative error of a demo against its stored reference.
# The same build reproduces its references to rounding; the Windows and Linux
# release builds of v1.2.0 differ from them by at most 8e-7 over the 21 packaged
# comparisons. 1e-4 leaves two orders of magnitude for other compilers and
# processors, and still fails a change of 0.01 % in a signal.
DEFAULT_TOLERANCE = 1e-4

# Inside this range of largest magnitudes, squares neither overflow nor lose
# the largest terms to underflow, so the direct formula is exact to rounding.
_DIRECT_RANGE = (1e-150, 1e150)


def _direct(largest: float) -> bool:
    return largest == 0.0 or _DIRECT_RANGE[0] <= largest <= _DIRECT_RANGE[1]


def _rms_parts(values: np.ndarray):
    """RMS of finite values as (scale, root), RMS = scale * root.

    The scale is the largest magnitude, so the squares of values / scale lie in
    [0, 1] and root lies in [1/sqrt(N), 1] for nonzero values.
    """
    scale = np.float64(np.max(np.abs(values)))
    if scale == 0.0:
        return scale, np.float64(0.0)
    return scale, np.float64(np.sqrt(np.mean(np.square(values / scale))))


def rms_relative_error(ref: np.ndarray, pred: np.ndarray) -> float:
    """RMS of (pred - ref) divided by the RMS of ref (the RMS of pred when ref is all zero).

    When the largest magnitudes of ref, pred and pred - ref are each zero or in
    [1e-150, 1e150], the direct formula is used, as in v1.1.0. Otherwise each
    RMS is formed as a scale times a root (see _rms_parts) and the ratio is
    assembled from mantissas and binary exponents, so it is rounded once: a
    tiny nonzero reference is not taken for zero, a ratio beyond the double
    range is inf, and a ratio below it is the nearest subnormal or zero.
    pred - ref is halved before subtraction only if it would overflow.
    Returns NaN for non-finite input.
    """
    ref = np.asarray(ref, dtype=float)
    pred = np.asarray(pred, dtype=float)
    if not (np.isfinite(ref).all() and np.isfinite(pred).all()):
        return float("nan")
    with np.errstate(over="ignore"):
        diff = pred - ref
    factor = 1.0
    if not np.isfinite(diff).all():
        diff, factor = pred / 2.0 - ref / 2.0, 2.0
    ref_max = float(np.max(np.abs(ref)))
    pred_max = float(np.max(np.abs(pred)))
    diff_max = float(np.max(np.abs(diff)))
    if factor == 1.0 and _direct(ref_max) and _direct(pred_max) and _direct(diff_max):
        ref_rms = float(np.sqrt(np.mean(np.square(ref))))
        if ref_rms == 0.0:
            return float(np.sqrt(np.mean(np.square(pred))))
        return float(np.sqrt(np.mean(np.square(pred - ref))) / ref_rms)
    if diff_max == 0.0:
        return 0.0
    diff_scale, diff_root = _rms_parts(diff)
    if ref_max == 0.0:
        ref_scale, ref_root = np.float64(1.0), np.float64(1.0)
    else:
        ref_scale, ref_root = _rms_parts(ref)
    diff_mantissa, diff_exponent = np.frexp(diff_scale)
    ref_mantissa, ref_exponent = np.frexp(ref_scale)
    quotient = (factor * diff_mantissa * diff_root) / (ref_mantissa * ref_root)
    with np.errstate(over="ignore", under="ignore"):
        return float(np.ldexp(quotient, int(diff_exponent) - int(ref_exponent)))
