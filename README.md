# FRA333 — 3-DoF Robot Arm Differential Kinematics & Static Force Analysis

Differential kinematics, singularity detection, and static joint-effort computation for a **3-DoF RRR manipulator** modeled on the first three joints of a **Universal Robots UR5** arm — developed for **FRA333 (Robot Kinematics)** at the **Institute of Field Robotics (FIBO), KMUTT**.

<p align="center">
  <img src="./pic1.png" alt="UR5 3-DoF RRR Manipulator Frame Assignment" width="520" />
</p>

---

## Manipulator Geometry (`HW3_utils.py`)

Forward kinematics (`FKHW3(q)`) computes frame rotation matrices `R[:, :, i]`, joint origin vectors `P[:, i]`, end-effector rotation `R_e`, and end-effector position `p_e` using UR5 link parameters:

| Parameter | Value | Description |
| :--- | :--- | :--- |
| `d_1` | `0.0892 m` | Base-to-shoulder vertical offset |
| `a_2` | `-0.425 m` | Upper arm link length |
| `a_3` | `-0.39243 m` | Forearm link length |
| `d_4`, `d_5`, `d_6` | `0.109 m`, `0.093 m`, `0.082 m` | Wrist & end-effector offsets |
| `r_{n,e}^n` | `[0, -π/2, 0] rad` | Fixed tool orientation (RPY) |

---

## Implemented Modules & Mathematics

### 1. End-Effector Geometric Jacobian — `endEffectorJacobianHW3(q)`

Computes the full **`6 × 3`** geometric Jacobian `J_e(q)` from forward kinematics frames `(R, P, p_e)`:

```math
J_e(q)_{6\times 3} = \begin{bmatrix} J_v(q)_{3\times 3} \\ J_\omega(q)_{3\times 3} \end{bmatrix}, \qquad
J_{v,i} = \hat{z}_i \times (p_e - p_i), \quad J_{\omega,i} = \hat{z}_i
```

where each joint rotation axis $\hat{z}_i = R_i^0 \begin{bmatrix} 0 & 0 & 1 \end{bmatrix}^T$ for $i \in \{0, 1, 2\}$.

### 2. Singularity Detection — `checkSingularityHW3(q)`

Evaluates positional manipulability using the reduced **`3 × 3`** linear-velocity Jacobian $J_{\text{reduce}}(q) = J_v(q)$ against threshold $\varepsilon = 0.001$:

```math
|\det(J_{\text{reduce}}(q))| < \varepsilon \quad (\varepsilon = 0.001) \implies \text{Singular Configuration}
```

Returns `True` when the arm approaches a kinematic boundary or wrist/shoulder alignment where rank drops and inverse velocity solutions become ill-conditioned.

### 3. Static Joint Torque Mapping — `computeEffortHW3(q, w)`

Maps a 6-axis end-effector wrench $w = \begin{bmatrix} n^e & f^e \end{bmatrix}^T \in \mathbb{R}^6$ (matching an **FT300** force/torque sensor frame) to joint efforts $\tau \in \mathbb{R}^3$ via virtual work:

<p align="center">
  <img src="./pic2.png" alt="End-Effector Wrench Vector Definition" width="160" />
</p>

```math
\tau_{3\times 1} = J_{\text{reduce}}^T(q)\, f^e_{3\times 1}
```

where `f^e = [Fx, Fy, Fz]^T` extracts the translational force components acting on the 3 positional degrees of freedom.

---

## Repository Structure

```text
FRA333_HW3_6502_6546/
├── FRA333_HW3_6502_6546.py        # Core implementations: Jacobian, Singularity & Effort
├── HW3_utils.py                   # UR5 3-DoF forward kinematics solver (FKHW3)
├── testScript.py                  # Interactive CLI verification runner
├── Instruction Kinematics HW 3.html # Assignment specification
├── pic1.png                       # UR5 frame assignment diagram
├── pic2.png                       # End-effector wrench diagram
└── README.md
```

---

## Quick Start

### Prerequisites

```bash
pip install numpy
```

### Run Interactive Verification

```bash
git clone https://github.com/mudmini009/FRA333_HW3_6502_6546.git
cd FRA333_HW3_6502_6546
python3 testScript.py
```

Enter joint angles `q = [q1, q2, q3]` in radians (e.g. `0.5, -0.5, 1.0`) and 6D wrench `w = [Mx, My, Mz, Fx, Fy, Fz]` (e.g. `0, 0, 0, 5, 3, -2`) to display:
1. Full `6 × 3` Jacobian matrix `J_e` and reduced `3 × 3` linear Jacobian `J_reduce`
2. Singularity status (`Yes` / `No` for `|det(J_reduce)| < 0.001`)
3. Required joint torque vector `tau = [τ1, τ2, τ3]`

---

**Authors (FIBO, KMUTT):**
- Kantinan Laosuwan (`65340500002`)
- Pollapaat Suttimala (`65340500046`)
