"""Coverage and error checks for regression histories on a prescribed time grid."""

from dataclasses import dataclass
import os

import numpy as np


def load_history(path):
    """Read a regression table, retaining its channel labels and wave-condition metadata."""
    with open(path) as stream:
        header = []
        while True:
            start = stream.tell()
            line = stream.readline()
            if not line:
                raise ValueError(f"{path}: missing numerical samples")
            fields = line.split()
            if not fields or set("".join(fields)) == {"-"}:
                continue
            try:
                float(fields[0])
            except ValueError:
                # Regular-wave files identify the condition, amplitude and angular frequency.
                if line.lstrip().startswith("Wave ") and ":" in line:
                    key, value = line.split(":", 1)
                    header.append((key.strip(), float(value)))
                else:
                    header.append("".join(fields))
                continue
            stream.seek(start)
            return header, np.loadtxt(stream, ndmin=2)


def load_pair(reference_path, result_path):
    reference_header, reference = load_history(reference_path)
    result_header, result = load_history(result_path)
    if result_header != reference_header:
        raise ValueError(f"{result_path}: channel labels or wave condition differ from {reference_path}")
    return reference, result


@dataclass(frozen=True)
class HistoryGrid:
    """Post-step interval (seconds), number of columns, and short/long sample counts."""

    interval: float
    columns: int
    short_samples: int
    long_samples: int

    def reference_window(self, reference, result):
        """Verify both complete histories before selecting the frozen reference window."""
        long_run = os.environ.get("SEASTACK_LONG_TESTS") in ("1", "true", "TRUE", "ON")
        settings = dict(columns=self.columns, first_time=self.interval, interval=self.interval)
        validate_grid(reference, samples=self.short_samples, **settings)
        validate_grid(result, samples=self.long_samples if long_run else self.short_samples, **settings)
        return result[:self.short_samples]


def validate_grid(history, *, samples, columns, first_time, interval):
    """Check every timestamp, including the first recorded step and the endpoint."""
    if history.shape != (samples, columns):
        raise ValueError(f"Expected {samples} samples and {columns} columns, got {history.shape}")
    if not np.isfinite(history).all():
        raise ValueError("History contains a non-finite time or channel value")
    expected = first_time + np.arange(samples) * interval
    # Allow binary rounding of the printed decimal times, not a shifted sample.
    tolerance = 8 * np.finfo(float).eps * max(1.0, abs(expected[-1]))
    wrong = np.flatnonzero(np.abs(history[:, 0] - expected) > tolerance)
    if wrong.size:
        i = wrong[0]
        raise ValueError(f"Sample {i + 1}: expected {expected[i]:g} s, got {history[i, 0]:g} s")


def channel_errors(reference, result):
    """RMS and maximum absolute residual in each channel's original units."""
    if reference.shape != result.shape or reference.size == 0:
        raise ValueError("Error metrics require matching, nonempty channel arrays")
    with np.errstate(over="raise", invalid="raise"):
        residual = reference - result
        return np.sqrt(np.mean(np.square(residual), axis=0)), np.max(np.abs(residual), axis=0)
