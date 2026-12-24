# AeroEdge-HetRT Mathematical & Fixed-Point DSP Specification (SSOT)

- **Version**: `1.0.0` (Numerically verified by [`verify_math_spec.py`](../scripts/verify_math_spec.py))

---

## 1. PL Fixed-Point Dynamic Harmonic Notch Filter

### 1.1 Continuous-to-Discrete Transfer Function (RBJ Second-Order Notch)

For sampling frequency $f_s = 1000\,\text{Hz}$, center frequency $f_0 \in [35, 450]\,\text{Hz}$, and quality factor $Q \in [3, 15]$:

$$\omega_0 = \frac{2\pi f_0}{f_s}, \qquad \alpha = \frac{\sin\omega_0}{2Q}, \qquad a_0 = 1 + \alpha$$

$$b_0 = \frac{1}{1+\alpha}, \qquad b_1 = \frac{-2\cos\omega_0}{1+\alpha}, \qquad b_2 = b_0, \qquad a_1 = b_1, \qquad a_2 = \frac{1-\alpha}{1+\alpha}$$

$$H(z) = \frac{b_0 + b_1 z^{-1} + b_0 z^{-2}}{1 + b_1 z^{-1} + a_2 z^{-2}}$$

Because a notch filter satisfies $b_2 = b_0$ and $a_1 = b_1$, there are only **3 independent coefficients** $(b_0, b_1, a_2)$ per biquad stage, bounded strictly within:

$$b_0 \in (0, 1), \qquad b_1 \in (-2, 2), \qquad a_2 \in (0, 1)$$

### 1.2 Hardware-Optimal 3-Multiply Transposed Direct Form II (TDF-II)

Standard TDF-II requires 5 multipliers per sample. Exploiting $b_2 = b_0$ and $a_1 = b_1$ yields an exact algebraic identity requiring only **3 multipliers**:

$$p_0[n] = b_0 \cdot x[n]$$

$$y[n] = p_0[n] + w_1[n-1]$$

$$d[n] = x[n] - y[n]$$

$$w_1[n] = b_1 \cdot d[n] + w_2[n-1]$$

$$w_2[n] = p_0[n] - a_2 \cdot y[n]$$

**Equivalence Proof**: Taking the Z-transform,
$$Y(z) = b_0 X(z) + z^{-1} \bigl[ b_1 (X(z) - Y(z)) + z^{-1}(b_0 X(z) - a_2 Y(z)) \bigr]$$
$$\implies (1 + b_1 z^{-1} + a_2 z^{-2}) Y(z) = (b_0 + b_1 z^{-1} + b_0 z^{-2}) X(z)$$

**Hardware & Numerical Advantages**:
1. Cuts multiplier usage by **40%** (3 vs. 5 multiplies per sample), directly mapping $d[n] = x[n] - y[n]$ onto Xilinx DSP48E1 pre-adders.
2. Computing $b_1(x[n] - y[n])$ eliminates catastrophic cancellation between $b_1 x[n]$ and $-a_1 y[n]$ at low frequencies ($f_0 \ll f_s$), shrinking internal state noise and limit cycles.
3. Two stages are cascaded per axis: Stage 1 tracks fundamental rotor frequency $f_0$, Stage 2 tracks 2nd harmonic $2 f_0$ (automatically bypassed when $2 f_0 \ge 0.45 f_s$).

### 1.3 Fixed-Point Word-Length & Overflow Proof

- **Signal Format (AXI-Stream Data)**: Signed 24-bit **`Q8.15`** (`1 sign + 8 int + 15 frac`), range $[-256, +256 - 2^{-15}]$, LSB $= 3.05 \times 10^{-5}$.
  - Covers $\pm 2000\,\text{deg/s}$ ($\pm 34.9\,\text{rad/s}$) gyro and $\pm 16\,g$ ($\pm 156.9\,\text{m/s}^2$) accelerometer with $> 1.6\times$ physical headroom and $3.1\,\mu g$ / $0.00175\,\text{deg/s}$ resolution.
- **Coefficient Format**: Signed 25-bit **`Q2.22`** (`1 sign + 2 int + 22 frac`), range $[-4, +4)$, LSB $= 2.38 \times 10^{-7}$.
- **Internal State Format ($w_1, w_2$)**: Signed 40-bit **`Q12.27`** (`1 sign + 12 int + 27 frac`, carrying 12 extra guard fractional bits relative to `Q8.15`).
- **Multiplier Product**: `Q8.15 (24b) × Q2.22 (25b) → Q11.37 (49b)`, rounded (half-up) right-shift by 10 bits to `Q12.27`. Output `y[n]` rounds `Q12.27` right-shift by 12 bits with symmetric saturation back to `Q8.15`.

**Worst-Case $L_1$-Norm Overflow Proof** (verified across $f_0 \in [40, 420]\,\text{Hz}, Q \in [3, 15]$ via [`verify_math_spec.py`](../scripts/verify_math_spec.py)):

| Node | Worst-Case Impulse $L_1$ Norm | Max Magnitude for $\|x\|_\infty < 256$ | `Q12.27` Range | Guaranteed Headroom |
| :--- | :--- | :--- | :--- | :--- |
| Output $y[n]$ | $\|h_y\|_1 = 2.26$ | $578.6$ (saturates cleanly at $\pm 256$ only for pathological >113 rad/s step) | $\pm 256$ (out) | $> 3\times$ for full-scale IMU |
| State $w_1[n]$ | $\|h_{w_1}\|_1 = 1.27$ | $325.1$ | $\pm 4096$ (`Q12.27`) | **$12.6\times$ (+22 dB), ZERO overflow** |
| State $w_2[n]$ | $\|h_{w_2}\|_1 = 1.26$ | $322.6$ | $\pm 4096$ (`Q12.27`) | **$12.7\times$ (+22 dB), ZERO overflow** |

**Quantization Trade-Off Justification** (measured at $f_0 \in \{50, 150, 300\}\,\text{Hz}, Q = 10$ against IEEE-754 `float64`):

| Configuration | Min SQNR (50 Hz) | 150 Hz SQNR | 300 Hz SQNR | Min Stopband Atten | Residual Limit Cycle |
| :--- | :---: | :---: | :---: | :---: | :---: |
| `Q2.15` (18b) coeff, `Q12.23` state | 39.3 dB | 60.4 dB | 58.5 dB | 52.7 dB | 32.0 LSB (unacceptable) |
| **`Q2.22` (25b) coeff, `Q12.27` state (Selected)** | **72.3 dB** | **86.5 dB** | **88.2 dB** | **64.9 dB** | **5.0 LSB** ($\approx 0.0087\,\text{deg/s}$, $10\times$ below MEMS noise) |

---

## 2. PL Hardware Goertzel Spectral Energy Monitor

To detect rotor harmonics and blade/motor damage without a multi-BRAM FFT core, PL runs a **time-multiplexed 54-bin Goertzel resonator** over a Hann-windowed frame of $N = 128$ samples ($\Delta f = f_s / N = 7.8125\,\text{Hz}$), scanning bins $k \in [4, 57]$ ($31.25\,\text{Hz}$ to $445.31\,\text{Hz}$):

1. **Windowing**: $x_w[n] = \text{round}\bigl(x[n] \cdot w_{\text{Hann}}[n]\bigr)$ where $w_{\text{Hann}}[n] = 0.5\bigl(1 - \cos(2\pi n / N)\bigr)$ stored in a 128-entry `Q1.15` ROM.
2. **Per-Sample Recurrence** (for each bin $k$, coefficient $c_k = 2\cos(2\pi k / N)$ stored in a 54-entry `Q2.22` ROM):
   $$s_0[k] = x_w[n] + \text{round}\bigl(c_k \cdot s_1[k] \cdot 2^{-22}\bigr) - s_2[k]$$
   $$s_2[k] \leftarrow s_1[k], \qquad s_1[k] \leftarrow s_0[k]$$
   With 1 time-multiplexed MAC pipeline, updating all 54 bins takes $\approx 110$ clock cycles ($1.1\,\mu\text{s}$ @ 100 MHz), occupying $< 0.12\%$ of the 100,000-cycle inter-sample interval at 1 kHz.
3. **End-of-Window Energy Evaluation** ($n = N - 1$):
   $$|X[k]|^2 = s_1[k]^2 + s_2[k]^2 - \text{round}\bigl(c_k \cdot s_1[k] \cdot 2^{-22}\bigr) \cdot s_2[k]$$
   Hardware tracks $k_{\max} = \arg\max_{k \in [4,57]} |X[k]|^2$, $E_{\max} = |X[k_{\max}]|^2 \gg 22$ (`Q24.8`), and $E_{\text{total}} = \sum_k (|X[k]|^2 \gg 22)$.
   - **Word-Length & Overflow Proof**: For Hann-windowed $N = 128$ input bounded by $|x[n]| < 256$ (`Q8.15`), worst-case resonant Goertzel state amplitude is bounded by $|s_1[k]|_{\max} \le \bigl(\sum_{n=0}^{N-1} w_{\text{Hann}}[n] |\sin(\omega_k n)|\bigr) \cdot 256 \approx 40.7 \times 256 \approx 10{,}420 < 2^{14}$. Storing $s_1[k], s_2[k]$ in signed **32-bit `Q16.15`** ($\pm 65{,}536$) guarantees **$> 6.2\times$ (+15.8 dB) zero-overflow headroom**; intermediate squared energy fits safely in a **signed 64-bit accumulator** ($\max \approx 1.18 \times 10^{17} \ll 2^{62}$).
   - **Verified accuracy**: matches `float64` `numpy.fft.rfft` peak bin identically with **0.0001% relative energy error**.
4. **Hardware Anomaly Hysteresis Trigger**:
   - If $E_{\max} > \text{FAULT\_ENERGY\_THRESH}$, increment `hyst_cnt`; else decrement/reset `hyst_cnt`.
   - When `hyst_cnt >= FAULT_HYST_CFG`, latch `STATUS.vibration_fault_latched = 1` and assert `vibration_fault_irq`.

---

## 3. PS 15-State Quaternion Error-State Kalman Filter (ESKF)

Following Joan Solà's right-multiplicative $SO(3)$ ESKF formulation in ENU world frame ($g = [0, 0, -9.80665]^T\,\text{m/s}^2$):

### 3.1 State Definitions

- **Nominal State** (16 scalars, unit quaternion $\mathbf{q} = [q_w, q_x, q_y, q_z]^T$, body-to-world rotation $\mathbf{R} = \mathbf{R}(\mathbf{q}) \in SO(3)$):
  $$\mathbf{x} = \begin{bmatrix} \mathbf{p} & \mathbf{v} & \mathbf{q} & \mathbf{b}_a & \mathbf{b}_g \end{bmatrix}^T$$
- **Error State** (15-dimensional tangent vector in $\mathbb{R}^{15}$):
  $$\delta\mathbf{x} = \begin{bmatrix} \delta\mathbf{p} & \delta\mathbf{v} & \delta\boldsymbol{\theta} & \delta\mathbf{b}_a & \delta\mathbf{b}_g \end{bmatrix}^T$$
- **Manifold Composition ($\boxplus$)**:
  $$\mathbf{p}_t = \mathbf{p} + \delta\mathbf{p}, \quad \mathbf{v}_t = \mathbf{v} + \delta\mathbf{v}, \quad \mathbf{q}_t = \mathbf{q} \otimes \text{Exp}(\delta\boldsymbol{\theta}), \quad \mathbf{b}_{a,t} = \mathbf{b}_a + \delta\mathbf{b}_a, \quad \mathbf{b}_{g,t} = \mathbf{b}_g + \delta\mathbf{b}_g$$

### 3.2 Nominal State Propagation (1000 Hz IMU)

Given bias-corrected IMU measurements $\hat{\mathbf{a}} = \mathbf{a}_m - \mathbf{b}_a$ and $\hat{\boldsymbol{\omega}} = \boldsymbol{\omega}_m - \mathbf{b}_g$ over step $\Delta t$:

$$\mathbf{p}_{k+1} = \mathbf{p}_k + \mathbf{v}_k \Delta t + \frac{1}{2}(\mathbf{R}_k \hat{\mathbf{a}} + \mathbf{g})\Delta t^2$$

$$\mathbf{v}_{k+1} = \mathbf{v}_k + (\mathbf{R}_k \hat{\mathbf{a}} + \mathbf{g})\Delta t$$

$$\mathbf{q}_{k+1} = \text{normalize}\!\left(\mathbf{q}_k \otimes \text{Exp}(\hat{\boldsymbol{\omega}}\Delta t)\right), \qquad \mathbf{b}_{a,k+1} = \mathbf{b}_{a,k}, \qquad \mathbf{b}_{g,k+1} = \mathbf{b}_{g,k}$$

### 3.3 Discrete Error-State Transition Jacobian $\mathbf{F}_x$ & Process Noise

$$\mathbf{F}_x = \begin{bmatrix}
\mathbf{I}_3 & \mathbf{I}_3 \Delta t & -\frac{1}{2}\mathbf{R}[\hat{\mathbf{a}}]_\times \Delta t^2 & -\frac{1}{2}\mathbf{R}\Delta t^2 & \mathbf{0} \\
\mathbf{0} & \mathbf{I}_3 & -\mathbf{R}[\hat{\mathbf{a}}]_\times \Delta t & -\mathbf{R}\Delta t & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{R}(\text{Exp}(\hat{\boldsymbol{\omega}}\Delta t))^T & \mathbf{0} & -\mathbf{J}_r(\hat{\boldsymbol{\omega}}\Delta t)\Delta t \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I}_3 & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{I}_3
\end{bmatrix}$$

where $\mathbf{J}_r(\boldsymbol{\phi}) \approx \mathbf{I}_3 - \frac{1}{2}[\boldsymbol{\phi}]_\times$.
- **Verified numerically** against central finite differences on the $SO(3)$ manifold: $\|\mathbf{F}_x^{\text{analytic}} - \mathbf{F}_x^{\text{FD}}\|_\infty = 6.35 \times 10^{-9}$.

Noise injection matrix $\mathbf{F}_i \in \mathbb{R}^{15 \times 12}$ maps white IMU noise & bias random walks $[\mathbf{v}_i, \boldsymbol{\theta}_i, \mathbf{a}_w, \boldsymbol{\omega}_w]^T$ with discrete covariance $\mathbf{Q}_i = \text{diag}(\sigma_{a_n}^2 \Delta t^2 \mathbf{I}_3, \sigma_{g_n}^2 \Delta t^2 \mathbf{I}_3, \sigma_{a_w}^2 \Delta t \mathbf{I}_3, \sigma_{g_w}^2 \Delta t \mathbf{I}_3)$:

$$\mathbf{P}_{k+1|k} = \mathbf{F}_x \mathbf{P}_{k|k} \mathbf{F}_x^T + \mathbf{F}_i \mathbf{Q}_i \mathbf{F}_i^T$$

### 3.4 Multi-Sensor Observation Models (50 Hz Aiding) & Mahalanobis Gating

1. **Barometer (Altitude $z$)**:
   - $h_{\text{baro}}(\mathbf{x}) = p_z$, Jacobian $\mathbf{H}_{\text{baro}} = [\mathbf{e}_3^T, \mathbf{0}_{1\times 12}] \in \mathbb{R}^{1\times 15}$.
2. **3-Axis Magnetometer (World Magnetic Field $\mathbf{m}_w$ in Body Frame)**:
   - $h_{\text{mag}}(\mathbf{x}) = \mathbf{R}^T \mathbf{m}_w$.
   - Perturbing $\mathbf{R} \leftarrow \mathbf{R}(\mathbf{I} + [\delta\boldsymbol{\theta}]_\times)$ gives $(\mathbf{R}(\mathbf{I} + [\delta\boldsymbol{\theta}]_\times))^T \mathbf{m}_w \approx \mathbf{R}^T \mathbf{m}_w - [\delta\boldsymbol{\theta}]_\times \mathbf{R}^T \mathbf{m}_w = \mathbf{R}^T \mathbf{m}_w + [\mathbf{R}^T \mathbf{m}_w]_\times \delta\boldsymbol{\theta}$.
   - Therefore $\mathbf{H}_{\text{mag}} = [\mathbf{0}_{3\times 6},\; [\mathbf{R}^T \mathbf{m}_w]_\times,\; \mathbf{0}_{3\times 6}] \in \mathbb{R}^{3\times 15}$.
3. **Visual Odometry / Position-Velocity Aid (VO)**:
   - $h_{\text{vo}}(\mathbf{x}) = [\mathbf{p}^T, \mathbf{v}^T]^T$, Jacobian $\mathbf{H}_{\text{vo}} = [\mathbf{I}_6,\; \mathbf{0}_{6\times 9}] \in \mathbb{R}^{6\times 15}$.

**Innovation Gating ($\chi^2$ Mahalanobis Distance)**:
$$\mathbf{r} = \mathbf{z} - h(\mathbf{x}), \qquad \mathbf{S} = \mathbf{H}\mathbf{P}\mathbf{H}^T + \mathbf{R}_{\text{meas}}, \qquad d^2 = \mathbf{r}^T \mathbf{S}^{-1} \mathbf{r}$$
Reject measurement and flag anomaly to `SafetyFsm` if $d^2 > \chi^2_{m, 0.99}$ (e.g., $6.63$ for $m=1$, $11.34$ for $m=3$, $16.81$ for $m=6$).

**Numerically Stable Joseph-Form Update + Error-State Reset**:
$$\mathbf{K} = \mathbf{P}\mathbf{H}^T \mathbf{S}^{-1}, \qquad \delta\hat{\mathbf{x}} = \mathbf{K}\mathbf{r}$$
$$\mathbf{P} \leftarrow (\mathbf{I}_{15} - \mathbf{K}\mathbf{H})\mathbf{P}(\mathbf{I}_{15} - \mathbf{K}\mathbf{H})^T + \mathbf{K}\mathbf{R}_{\text{meas}}\mathbf{K}^T$$
Inject $\mathbf{x} \leftarrow \mathbf{x} \boxplus \delta\hat{\mathbf{x}}$, then apply reset Jacobian $\mathbf{G} = \text{diag}(\mathbf{I}_6,\; \mathbf{I}_3 - \frac{1}{2}[\delta\hat{\boldsymbol{\theta}}]_\times,\; \mathbf{I}_6)$ via $\mathbf{P} \leftarrow \mathbf{G}\mathbf{P}\mathbf{G}^T$ and symmetrize $\mathbf{P} \leftarrow \frac{1}{2}(\mathbf{P} + \mathbf{P}^T)$.
