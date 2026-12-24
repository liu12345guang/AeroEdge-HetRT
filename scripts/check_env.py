#!/usr/bin/env python3
"""Verify headless Python DSP & plotting stack (NumPy, SciPy, Matplotlib, Pandas)."""

import matplotlib
matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
import scipy.signal as signal


def main() -> None:
    fs = 1000.0
    t = np.arange(0, 1.0, 1.0 / fs)
    x = np.sin(2 * np.pi * 150.0 * t)
    b, a = signal.iirnotch(150.0, Q=30.0, fs=fs)
    y = signal.lfilter(b, a, x)
    df = pd.DataFrame({"t": t, "raw": x, "filtered": y})
    assert len(df) == 1000
    assert np.std(y[500:]) < 0.05 * np.std(x[500:])
    fig, ax = plt.subplots()
    ax.plot(t[:100], x[:100])
    plt.close(fig)
    print(
        f"Python DSP & plotting stack OK: numpy={np.__version__}, "
        f"matplotlib={matplotlib.__version__}, pandas={pd.__version__}"
    )


if __name__ == "__main__":
    main()
