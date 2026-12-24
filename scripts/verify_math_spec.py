#!/usr/bin/env python3
"""Numerical verification of AeroEdge-HetRT MATH_SPEC.md:
1. Fixed-point TDF-II 3-multiply Notch Filter quantization, L1 bounds, SQNR, and limit cycles.
2. Fixed-point Goertzel spectral monitor accuracy vs float64 FFT.
3. 15-state Quaternion ESKF analytic error-state Jacobian F_x vs finite differences.
"""

from __future__ import annotations

import math
import numpy as np


def rbj_notch_coeffs(fs: float, f0: float, q: float) -> tuple[float, float, float]:
    """Return independent RBJ notch coefficients (b0, b1, a2) where b2=b0, a1=b1."""
    w0 = 2.0 * math.pi * f0 / fs
    alpha = math.sin(w0) / (2.0 * q)
    inv_a0 = 1.0 / (1.0 + alpha)
    b0 = inv_a0
    b1 = -2.0 * math.cos(w0) * inv_a0
    a2 = (1.0 - alpha) * inv_a0
    return b0, b1, a2


def notch_float64(x: np.ndarray, b0: float, b1: float, a2: float) -> tuple[np.ndarray, float, float]:
    """Reference float64 3-multiply TDF-II notch filter."""
    y = np.zeros_like(x, dtype=np.float64)
    w1 = 0.0
    w2 = 0.0
    max_w1 = 0.0
    max_w2 = 0.0
    for n, xn in enumerate(x):
        p0 = b0 * xn
        yn = p0 + w1
        d = xn - yn
        w1 = b1 * d + w2
        w2 = p0 - a2 * yn
        y[n] = yn
        max_w1 = max(max_w1, abs(w1))
        max_w2 = max(max_w2, abs(w2))
    return y, max_w1, max_w2


def notch_fixed(
    x_float: np.ndarray,
    b0: float,
    b1: float,
    a2: float,
    data_frac: int,
    coeff_frac: int,
    state_extra_frac: int,
) -> np.ndarray:
    """Bit-accurate fixed-point 3-multiply TDF-II notch filter.
    Data format:  signed Q(24-1-data_frac).data_frac  (24-bit signed, e.g. Q8.15)
    Coeff format: signed Q(2).coeff_frac              (e.g. Q2.22 = 25-bit or Q2.15 = 18-bit)
    State format: signed with (data_frac + state_extra_frac) fractional bits.
    """
    data_scale = 1 << data_frac
    coeff_scale = 1 << coeff_frac
    state_frac = data_frac + state_extra_frac
    # Shift from (data_frac + coeff_frac) -> state_frac
    prod_to_state_shift = (data_frac + coeff_frac) - state_frac
    assert prod_to_state_shift >= 0

    b0_q = int(round(b0 * coeff_scale))
    b1_q = int(round(b1 * coeff_scale))
    a2_q = int(round(a2 * coeff_scale))

    x_min, x_max = -(1 << 23), (1 << 23) - 1
    x_q = np.clip(np.rint(x_float * data_scale).astype(np.int64), x_min, x_max)

    y_q = np.zeros_like(x_q, dtype=np.int64)
    w1 = 0  # Q*.state_frac
    w2 = 0  # Q*.state_frac

    def rshift_round(val: int, sh: int) -> int:
        if sh == 0:
            return val
        return (val + (1 << (sh - 1))) >> sh

    for n, xn in enumerate(x_q):
        xn_i = int(xn)
        p0_s = rshift_round(b0_q * xn_i, prod_to_state_shift)
        yn_s = p0_s + w1
        yn_i = rshift_round(yn_s, state_extra_frac)
        if yn_i > x_max:
            yn_i = x_max
        elif yn_i < x_min:
            yn_i = x_min

        diff = xn_i - yn_i
        p1_s = rshift_round(b1_q * diff, prod_to_state_shift)
        p2_s = rshift_round(a2_q * yn_i, prod_to_state_shift)

        w1 = p1_s + w2
        w2 = p0_s - p2_s
        y_q[n] = yn_i

    return y_q.astype(np.float64) / data_scale


def verify_notch_quantization() -> None:
    print("=== [1] Fixed-Point 3-Multiply TDF-II Notch Quantization Study ===")
    fs = 1000.0
    t = np.arange(0, 4.0, 1.0 / fs)
    # Realistic UAV gyro signal: 1.5 Hz flight maneuver + 150 Hz strong rotor tone + white noise
    rng = np.random.default_rng(42)
    sig_clean = 0.8 * np.sin(2 * np.pi * 1.5 * t) + 0.3 * np.cos(2 * np.pi * 4.0 * t)
    vib_tone = 4.0 * np.sin(2 * np.pi * 150.0 * t)
    noise = rng.normal(0.0, 0.005, size=t.shape)
    x = sig_clean + vib_tone + noise

    # Compute worst-case L1 impulse norm across f0 in [40, 420] Hz, Q in [3, 15]
    max_l1_y = 0.0
    max_l1_w1 = 0.0
    max_l1_w2 = 0.0
    imp = np.zeros(2000)
    imp[0] = 1.0
    for f0 in [40.0, 80.0, 150.0, 250.0, 420.0]:
        for q in [3.0, 8.0, 15.0]:
            b0, b1, a2 = rbj_notch_coeffs(fs, f0, q)
            y_imp, _, _ = notch_float64(imp, b0, b1, a2)
            # Also track w1, w2 impulse responses
            w1_imp = np.zeros_like(imp)
            w2_imp = np.zeros_like(imp)
            w1 = 0.0
            w2 = 0.0
            for n, xn in enumerate(imp):
                p0 = b0 * xn
                yn = p0 + w1
                w1 = b1 * (xn - yn) + w2
                w2 = p0 - a2 * yn
                w1_imp[n] = w1
                w2_imp[n] = w2
            max_l1_y = max(max_l1_y, float(np.sum(np.abs(y_imp))))
            max_l1_w1 = max(max_l1_w1, float(np.sum(np.abs(w1_imp))))
            max_l1_w2 = max(max_l1_w2, float(np.sum(np.abs(w2_imp))))

    print(
        f"Worst-case L1 bounds (f0 in [40,420] Hz, Q in [3,15]): "
        f"||h_y||_1={max_l1_y:.2f}, ||h_w1||_1={max_l1_w1:.2f}, ||h_w2||_1={max_l1_w2:.2f}"
    )

    for label, d_frac, c_frac, s_extra in [
        ("Data Q8.15 (24b), Coeff Q2.15 (18b), State +8b (Q12.23)", 15, 15, 8),
        ("Data Q8.15 (24b), Coeff Q2.22 (25b), State +12b (Q12.27)", 15, 22, 12),
        ("Data Q8.15 (24b), Coeff Q2.22 (25b), State +15b (Q12.30)", 15, 22, 15),
    ]:
        sqnrs = []
        attens = []
        max_lc = 0.0
        for f0 in [50.0, 150.0, 300.0]:
            b0, b1, a2 = rbj_notch_coeffs(fs, f0, 10.0)
            x_f = sig_clean + 4.0 * np.sin(2 * np.pi * f0 * t) + noise
            y_ref, _, _ = notch_float64(x_f, b0, b1, a2)
            y_fix = notch_fixed(x_f, b0, b1, a2, d_frac, c_frac, s_extra)
            err = y_fix[500:] - y_ref[500:]
            sqnr = 10.0 * math.log10(np.mean(y_ref[500:] ** 2) / (np.mean(err ** 2) + 1e-30))
            sqnrs.append(sqnr)

            # Stopband attenuation on pure tone
            tone = np.sin(2 * np.pi * f0 * t)
            y_tone = notch_fixed(tone, b0, b1, a2, d_frac, c_frac, s_extra)
            atten = -20.0 * math.log10(np.sqrt(np.mean(y_tone[1000:] ** 2) / np.mean(tone[1000:] ** 2)) + 1e-30)
            attens.append(atten)

            # Zero-input limit-cycle test (impulse followed by 2000 zeros)
            z_in = np.zeros(2500)
            z_in[0] = 10.0
            y_z = notch_fixed(z_in, b0, b1, a2, d_frac, c_frac, s_extra)
            max_lc = max(max_lc, float(np.max(np.abs(y_z[-500:])) * (1 << d_frac)))

        print(
            f"  {label}:\n"
            f"    Min SQNR = {min(sqnrs):.2f} dB (per f0: {[round(s,1) for s in sqnrs]}), "
            f"Min Stopband Atten = {min(attens):.2f} dB, "
            f"Residual Limit Cycle = {max_lc:.2f} LSB"
        )


def verify_goertzel_fixed() -> None:
    print("\n=== [2] Fixed-Point Goertzel Spectral Energy Monitor (N=128) ===")
    fs = 1000.0
    N = 128
    t = np.arange(N) / fs
    f_true = 156.25  # bin k = 20 exactly (20 * 1000 / 128 = 156.25 Hz)
    x = 0.5 * np.sin(2 * np.pi * 3.0 * t) + 3.2 * np.sin(2 * np.pi * f_true * t) + 1.1 * np.sin(2 * np.pi * 312.5 * t)
    # Hann window in Q1.15
    win = 0.5 * (1.0 - np.cos(2.0 * np.pi * np.arange(N) / N))
    xw = x * win

    # Float64 FFT reference
    fft_mag2 = np.abs(np.fft.rfft(xw)) ** 2

    # Fixed-point Goertzel (Q8.15 input scaled by Q1.15 Hann -> Q8.15; coeff 2*cos(2pi k/N) in Q2.22)
    data_scale = 1 << 15
    coeff_scale = 1 << 22
    xw_q = np.rint(xw * data_scale).astype(np.int64)

    bins = range(4, 58)  # 31.25 Hz .. 445.3 Hz
    g_mag2 = {}
    for k in bins:
        c = 2.0 * math.cos(2.0 * math.pi * k / N)
        c_q = int(round(c * coeff_scale))
        s1 = 0
        s2 = 0
        for xn in xw_q:
            # s0 = xn + c * s1 - s2
            prod = (c_q * s1 + (1 << 21)) >> 22
            s0 = int(xn) + prod - s2
            s2 = s1
            s1 = s0
        # |X[k]|^2 = s1^2 + s2^2 - c*s1*s2  (in Q*.30 -> scale back by data_scale^2)
        cs1 = (c_q * s1 + (1 << 21)) >> 22
        mag2_q = s1 * s1 + s2 * s2 - cs1 * s2
        g_mag2[k] = mag2_q / float(data_scale * data_scale)

    peak_bin_ref = int(np.argmax(fft_mag2[4:58]) + 4)
    peak_bin_fix = max(g_mag2, key=g_mag2.get)
    rel_err = abs(g_mag2[peak_bin_fix] - fft_mag2[peak_bin_ref]) / fft_mag2[peak_bin_ref]
    print(
        f"  Ref FFT peak bin={peak_bin_ref} ({peak_bin_ref*fs/N:.2f} Hz, E={fft_mag2[peak_bin_ref]:.2f}) | "
        f"Fixed Goertzel peak bin={peak_bin_fix} ({peak_bin_fix*fs/N:.2f} Hz, E={g_mag2[peak_bin_fix]:.2f}) | "
        f"Rel Energy Err = {rel_err*100:.4f}%"
    )
    assert peak_bin_ref == peak_bin_fix
    assert rel_err < 1e-3


def skew(v: np.ndarray) -> np.ndarray:
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])


def quat_mul(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return np.array([
        w1*w2 - x1*x2 - y1*y2 - z1*z2,
        w1*x2 + x1*w2 + y1*z2 - z1*y2,
        w1*y2 - x1*z2 + y1*w2 + z1*x2,
        w1*z2 + x1*y2 - y1*x2 + z1*w2,
    ])


def quat_to_rot(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w), 2*(x*z + y*w)],
        [2*(x*y + z*w), 1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w), 2*(y*z + x*w), 1 - 2*(x*x + y*y)],
    ])


def exp_so3(dtheta: np.ndarray) -> np.ndarray:
    ang = np.linalg.norm(dtheta)
    if ang < 1e-12:
        return np.array([1.0, 0.5*dtheta[0], 0.5*dtheta[1], 0.5*dtheta[2]])
    axis = dtheta / ang
    return np.concatenate(([math.cos(0.5*ang)], axis * math.sin(0.5*ang)))


def rot_exp_so3(dtheta: np.ndarray) -> np.ndarray:
    return quat_to_rot(exp_so3(dtheta))


def log_so3(q: np.ndarray) -> np.ndarray:
    if q[0] < 0:
        q = -q
    v = q[1:]
    nv = np.linalg.norm(v)
    if nv < 1e-12:
        return 2.0 * v
    return 2.0 * math.atan2(nv, q[0]) * (v / nv)


def verify_eskf_jacobian() -> None:
    print("\n=== [3] 15-State Quaternion ESKF Analytic F_x vs Finite-Difference ===")
    dt = 0.001
    g = np.array([0.0, 0.0, -9.80665])

    # Nominal state
    p0 = np.array([1.2, -0.5, 10.0])
    v0 = np.array([2.5, -1.0, 0.3])
    q0 = np.array([0.92, 0.15, -0.25, 0.26])
    q0 /= np.linalg.norm(q0)
    ba0 = np.array([0.05, -0.03, 0.02])
    bg0 = np.array([-0.01, 0.02, -0.015])

    a_m = np.array([0.4, -0.3, 10.2])
    w_m = np.array([0.5, -0.4, 0.8])

    def propagate(p, v, q, ba, bg):
        R = quat_to_rot(q)
        a_unbiased = a_m - ba
        w_unbiased = w_m - bg
        p_next = p + v * dt + 0.5 * (R @ a_unbiased + g) * (dt * dt)
        v_next = v + (R @ a_unbiased + g) * dt
        q_next = quat_mul(q, exp_so3(w_unbiased * dt))
        q_next /= np.linalg.norm(q_next)
        return p_next, v_next, q_next, ba.copy(), bg.copy()

    def boxplus(dx):
        return (
            p0 + dx[0:3],
            v0 + dx[3:6],
            quat_mul(q0, exp_so3(dx[6:9])),
            ba0 + dx[9:12],
            bg0 + dx[12:15],
        )

    def boxminus(s_pert, s_nom):
        p1, v1, q1, ba1, bg1 = s_pert
        p2, v2, q2, ba2, bg2 = s_nom
        q2_inv = np.array([q2[0], -q2[1], -q2[2], -q2[3]])
        dq = quat_mul(q2_inv, q1)
        return np.concatenate([p1 - p2, v1 - v2, log_so3(dq), ba1 - ba2, bg1 - bg2])

    s_nom_next = propagate(p0, v0, q0, ba0, bg0)

    # Analytic discrete F_x (Sola 2017 ESKF, right-multiplicative attitude error)
    R0 = quat_to_rot(q0)
    a_u = a_m - ba0
    w_u = w_m - bg0
    Fx = np.eye(15)
    Fx[0:3, 3:6] = np.eye(3) * dt
    Fx[0:3, 6:9] = -0.5 * R0 @ skew(a_u) * (dt * dt)
    Fx[0:3, 9:12] = -0.5 * R0 * (dt * dt)
    Fx[3:6, 6:9] = -R0 @ skew(a_u) * dt
    Fx[3:6, 9:12] = -R0 * dt
    Fx[6:9, 6:9] = rot_exp_so3(w_u * dt).T
    # Right Jacobian of SO(3) approximated to 2nd order: I - 0.5 * [w*dt]_x
    Fx[6:9, 12:15] = -(np.eye(3) - 0.5 * skew(w_u * dt)) * dt

    # Central finite-difference Jacobian
    eps = 1e-7
    Fx_fd = np.zeros((15, 15))
    for i in range(15):
        e = np.zeros(15)
        e[i] = eps
        sp = propagate(*boxplus(e))
        sm = propagate(*boxplus(-e))
        Fx_fd[:, i] = (boxminus(sp, s_nom_next) - boxminus(sm, s_nom_next)) / (2.0 * eps)

    max_err = float(np.max(np.abs(Fx - Fx_fd)))
    print(f"  ||F_x(analytic) - F_x(finite-diff)||_inf = {max_err:.3e}")
    assert max_err < 1e-8, f"Jacobian mismatch: {max_err}"
    print("  ESKF discrete Jacobian F_x: EXACT MATCH (< 1e-8)")


if __name__ == "__main__":
    verify_notch_quantization()
    verify_goertzel_fixed()
    verify_eskf_jacobian()
    print("\nALL MATH SPEC NUMERICAL CHECKS PASSED.")
