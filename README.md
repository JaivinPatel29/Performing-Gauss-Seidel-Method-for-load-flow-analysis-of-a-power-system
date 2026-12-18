# Gauss-Seidel AC Load Flow Analysis (MATLAB)

A modular MATLAB solver for steady-state AC power flow analysis of arbitrary $N$-bus power networks using the **accelerated Gauss-Seidel iterative method**.

## Features
- **Generic Bus Admittance Matrix ($Y_{\text{bus}}$) Builder (`ybus.m`):** Constructs the $N \times N$ nodal admittance matrix from external network data, modeling nominal $\pi$-equivalent transmission lines (series impedance $R + jX$, half-line charging admittance $jB/2$), parallel lines, and nodal shunt capacitors/reactors.
- **Full Bus-Type Support:** Handles **Slack (Reference)**, **PV (Voltage-Controlled)**, and **PQ (Load)** buses.
- **Acceleration Factor ($\alpha$):** Accelerates convergence on PQ and PV voltage updates (configurable in `lfdata.m`; set $\alpha = 1.0$ for unaccelerated Gauss-Seidel).
- **PV-to-PQ Reactive Power Limit Switching:** Automatically enforces generator $Q_{\min}$ and $Q_{\max}$ constraints; when violated, reactive power is clamped to the limit and the voltage magnitude constraint is released.
- **Post-Convergence Network Analysis:** Computes Slack bus active/reactive power injection, PV bus reactive power, bidirectional branch power flows ($S_{ij}, S_{ji}$), line losses ($P_{\text{loss}}, Q_{\text{loss}}$), nodal shunt reactive injection, and plots the logarithmic convergence profile.

---

## Repository Structure

| File | Description |
| :--- | :--- |
| `gsmain.m` | Main load flow solver, post-convergence line flow/loss calculator, formatted console tables, and convergence plotter. |
| `ybus.m` | Reusable function that generates the $N \times N$ complex bus admittance matrix ($Y_{\text{bus}}$). |
| `lfdata.m` | Input data file containing solver parameters (`S_base`, `alpha`, `tol`, `max_iter`), nodal shunts, transmission line parameters, and bus specifications for a 3-bus test system. |

---

## Mathematical Formulation

1. **Gauss-Seidel Bus Voltage Update:**
   $$V_i^{(k+1)} = \frac{1}{Y_{ii}} \left[ \frac{P_i - jQ_i}{\left(V_i^{(k)}\right)^*} - \sum_{j=1}^{i-1} Y_{ij} V_j^{(k+1)} - \sum_{j=i+1}^{N} Y_{ij} V_j^{(k)} \right]$$

2. **Voltage Acceleration:**
   $$V_{i,\text{acc}}^{(k+1)} = V_i^{(k)} + \alpha \left( V_i^{(k+1)} - V_i^{(k)} \right)$$
   *(For PV buses operating within $Q$-limits, the voltage magnitude is held strictly at $|V_i^{\text{spec}}|$ while accelerating the phase angle.)*

3. **PV Bus Reactive Power Estimation:**
   $$Q_i = -\operatorname{Im}\left( V_i^* \sum_{j=1}^{N} Y_{ij} V_j \right)$$

4. **Convergence Criterion:**
   $$\max_{i} \left| V_i^{(k+1)} - V_i^{(k)} \right| < \text{tol}$$

5. **Branch Power Flows & Losses (Nominal $\pi$-Model):**
   $$I_{ij} = (V_i - V_j) y_{ij} + V_i \frac{y_{\text{sh},ij}}{2}, \qquad S_{ij} = V_i I_{ij}^*, \qquad S_{\text{loss},ij} = S_{ij} + S_{ji}$$

---

## Input Data Format (`lfdata.m`)

All impedances, susceptances, voltages, and powers are entered in **per-unit (p.u.)** on the specified `S_base` (MVA), with voltage angles in **degrees**.

- **`line_data`:** `[From_Bus, To_Bus, R, X, B_total]`
- **`bus_shunt`:** `[Bus_No, B_shunt]` (set to `[]` if no nodal shunts are present)
- **`bus_data`:** `[Bus_No, Bus_Type, V_mag, V_ang_deg, P_gen, Q_gen, P_load, Q_load, Q_min, Q_max]`
  - `Bus_Type`: `0` = Slack, `1` = PV, `2` = PQ

---

## How to Run

1. Place `gsmain.m`, `ybus.m`, and `lfdata.m` in the same MATLAB working directory.
2. *(Optional)* Edit `lfdata.m` to input your own $N$-bus network or adjust `alpha` and `tol`.
3. Run the solver from the MATLAB Command Window:
   ```matlab
   gsmain
