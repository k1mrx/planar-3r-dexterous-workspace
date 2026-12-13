# 🤖 Dexterous Workspace Analysis and Optimization of a 3-Link Robotic Manipulator

<p align="center">
  <img src="https://img.shields.io/badge/Python-3.x-blue?logo=python&logoColor=white" />
  <img src="https://img.shields.io/badge/Jupyter-Notebook-orange?logo=jupyter&logoColor=white" />
  <img src="https://img.shields.io/badge/NumPy-Numerical%20Computing-013243?logo=numpy" />
  <img src="https://img.shields.io/badge/Matplotlib-Visualization-11557c" />
  <img src="https://img.shields.io/badge/Research-Robotics-purple" />
</p>

---


## 📌 Overview

This project investigates the **Dexterous Workspace (DWS)** of a planar 3-link robotic manipulator and explores how link lengths and joint movement restrictions affect its dexterity.

The primary objective is to understand how mechanical joint limitations influence the reachable dexterous workspace and whether optimizing link lengths can compensate for those restrictions.

The project uses analytical calculations, numerical computation, inverse kinematics, grid-based optimization, and visualization to analyze workspace morphology and identify optimal manipulator configurations under different joint-limit scenarios.

## 🎯 Objectives

- Compute and visualize the baseline dexterous workspace of a 3-link planar manipulator.
- Develop analytical and numerical methods for dexterous workspace area computation.
- Implement forward and inverse kinematics for the 3R manipulator.
- Investigate the effect of link-length distribution on dexterous workspace area.
- Analyze how restricting individual joint movements affects workspace size.
- Identify nonlinear workspace reductions (the **Cliff Effect**) caused by joint limitations.
- Compare the sensitivity of different joints to movement restrictions.
- Optimize link lengths under restricted joint configurations.
- Investigate critical transition regions where small changes in joint limits significantly affect workspace performance.
- Perform co-optimization under multiple simultaneous joint restrictions.

---

## ⚙️ Manipulator Configuration

The system consists of a planar robotic manipulator with three revolute joints and three links.

The default link-length configuration is:

| Parameter | Value |
|:---|---:|
| Link 1 ($l_1$) | 0.4 |
| Link 2 ($l_2$) | 0.4 |
| Link 3 ($l_3$) | 0.2 |
| Total link length | 1.0 |
| Number of joints | 3 |

The joint configuration is represented by:

$$
\mathbf{q} = [q_1,q_2,q_3]^T
$$

Each joint has an allowable angular interval:

$$
q_i \in [q_{i,\min},q_{i,\max}]
$$

For unrestricted configurations:

$$
q_i \in [-180^\circ,180^\circ]
$$

Restricted configurations impose smaller angular ranges on individual joints or combinations of joints.

### 🔗 Link-Length Constraint

All optimization experiments maintain a constant total manipulator length:

$$
\boxed{l_1+l_2+l_3=1}
$$

The link lengths satisfy:

$$
l_1>0,\qquad l_2>0,\qquad l_3\geq0
$$

This allows different link-length configurations to be compared under the same overall manipulator-length constraint.

---

## 🧮 Core Mathematical and Computational Functions

The first notebook cell establishes the fundamental computational framework used throughout the project.

It contains the following implementations:

### 1. Forward Kinematics (FK)

Calculates the end-effector position and orientation from the three joint angles.

The end-effector orientation is:

$$
\phi=q_1+q_2+q_3
$$

The Cartesian coordinates are:

$$
x=l_1\cos(q_1)+l_2\cos(q_1+q_2)+l_3\cos(\phi)
$$

$$
y=l_1\sin(q_1)+l_2\sin(q_1+q_2)+l_3\sin(\phi)
$$

Implemented using:

```python
forward_kinematics(q, lengths)
```

The function returns:

```python
[x, y, phi]
```

### 2. Angle Normalization and Equivalence

Handles periodic joint angles and checks whether equivalent angular representations satisfy specified joint limits.

Angle normalization maps an angle into:

$$
[-\pi,\pi)
$$

Using:

$$
\theta_{\mathrm{wrapped}}
=
(\theta+\pi)\bmod 2\pi-\pi
$$

Implemented through:

```python
wrap_angle(angle)
angle_has_equivalent_in_limits(angle, lower, upper)
```

The equivalent-angle condition checks whether an integer $k$ exists such that:

$$
\theta+2k\pi\in[\theta_{\min},\theta_{\max}]
$$

### 3. Inverse Kinematics (IK)

Computes both inverse kinematics branches for a given end-effector pose:

- Elbow-up configuration.
- Elbow-down configuration.

First, the contribution of the third link is removed:

$$
x_w=x-l_3\cos(\phi)
$$

$$
y_w=y-l_3\sin(\phi)
$$

Using the law of cosines:

$$
c_2=
\frac{x_w^2+y_w^2-l_1^2-l_2^2}
{2l_1l_2}
$$

The second joint angle is:

$$
q_2=\pm\cos^{-1}(c_2)
$$

The first joint angle is:

$$
q_1=
\operatorname{atan2}(y_w,x_w)
-
\operatorname{atan2}
\left(
l_2\sin(q_2),
l_1+l_2\cos(q_2)
\right)
$$

Finally:

$$
q_3=\phi-q_1-q_2
$$

Implemented through:

```python
_ik_solutions(x, y, phi, lengths)
```

The implementation uses vectorized NumPy operations to calculate both IK branches.

### 4. Reachability Analysis

Two reachability functions are implemented.

**Unrestricted reachability:**

```python
is_reachable(x, y, phi, lengths)
```

Determines whether a target pose is kinematically reachable without restricted joint ranges.

**Joint-limited reachability:**

```python
is_reachable_limited(
    x, y, phi, lengths, joint_limits
)
```

Determines whether at least one valid IK branch satisfies all three joint-limit constraints.

The reachability condition is:

$$
R_{\mathrm{limited}}
=
R_{\mathrm{IK}}
\land
R_{\mathrm{joint\ limits}}
$$

### 5. Analytical Dexterous Workspace Area

Calculates the theoretical DWS area for unrestricted joints.

Define:

$$
d=|l_1-l_2|
$$

$$
R=l_1+l_2
$$

$$
r_{\max}=R-l_3
$$

The dexterous workspace can consist of two radial regions.

**Central disk:**

When $l_3\geq d$:

$$
0\leq r\leq l_3-d
$$

**Outer annulus:**

$$
l_3+d\leq r\leq r_{\max}
$$

The theoretical workspace area is:

$$
A_{\mathrm{DWS}}
=
\pi\sum_j
\left(
r_{j,\mathrm{outer}}^2
-
r_{j,\mathrm{inner}}^2
\right)
$$

Only valid radial intervals are included.

Implemented through:

```python
theoretical_dws_area(lengths)
```

### 6. Numerical Dexterous Workspace Computation

The project implements numerical DWS calculations using a discretized Cartesian grid and sampled end-effector orientations.

Two functions are provided:

**Unrestricted numerical DWS:**

```python
compute_dws(lengths, n_xy=200, n_phi=72)
```

**Joint-limited numerical DWS:**

```python
compute_dws_limited(
    lengths,
    joint_limits,
    n_xy=200,
    n_phi=72
)
```

The Cartesian workspace is discretized over:

$$
x,y\in[-1,1]
$$

The orientation space is sampled using:

$$
\phi_k=-\pi+\frac{2\pi k}{n_\phi}
$$

where:

$$
k=0,1,\ldots,n_\phi-1
$$

A Cartesian point belongs to the numerical dexterous workspace only if it is reachable for every sampled orientation:

$$
\boxed{
DWS(x,y)=
\bigwedge_{k=0}^{n_\phi-1}
R(x,y,\phi_k)
}
$$

For restricted configurations, each reachability test also considers the specified joint limits.

The numerical workspace area is estimated using:

$$
\Delta x=\frac{2}{n_{xy}}
$$

$$
\boxed{
A_{\mathrm{numerical}}
=
N_{\mathrm{DWS}}(\Delta x)^2
}
$$

Where $N_{\mathrm{DWS}}$ represents the number of grid points classified as belonging to the dexterous workspace.

**Note:** Numerical results depend on the Cartesian resolution (`n_xy`) and orientation resolution (`n_phi`). Higher resolutions provide finer discretization but require additional computational resources.

### 7. Unrestricted Link-Length Optimization

The first optimization algorithm uses grid search to maximize the analytical unrestricted DWS area.

The optimization problem is:

$$
\max_{l_1,l_2,l_3}
A_{\mathrm{DWS}}(l_1,l_2,l_3)
$$

Subject to:

$$
l_1+l_2+l_3=1
$$

$$
l_1>0,\quad l_2>0,\quad l_3\geq0
$$

Implemented through:

```python
optimize_link_lengths(
    step=0.025,
    min_base_length=0.025
)
```

The function:

- Evaluates candidate link-length configurations.
- Calculates their analytical DWS areas.
- Sorts candidates in descending order of workspace area.
- Prints the top 10 configurations.
- Returns the optimal link lengths and the complete list of evaluated configurations.

Unlike the later restricted optimization experiments, this initial optimization uses the analytical unrestricted DWS area as its objective.

---

## 🧪 Experiments and Analysis

### 1. Baseline Dexterous Workspace

Calculates and visualizes the unrestricted dexterous workspace using the default configuration:

$$
[l_1,l_2,l_3]=[0.4,0.4,0.2]
$$

The resulting workspace is represented using a two-dimensional heatmap.

The baseline workspace area serves as a reference for evaluating the effects of joint restrictions and link-length optimization.

### 2. Unrestricted Link-Length Optimization

Explores different link-length combinations while maintaining:

$$
l_1+l_2+l_3=1
$$

A grid-search optimization approach evaluates candidate configurations and identifies the combination that maximizes the dexterous workspace area.

The optimization landscape is visualized using a scatter plot, where each point represents a candidate link-length configuration.

### 3. Effect of Joint 3 Restrictions

Investigates how restricting Joint 3 affects the dexterous workspace.

Several symmetric angular limits are evaluated, including:

$$
q_3\in[-180^\circ,180^\circ]
$$

$$
q_3\in[-90^\circ,90^\circ]
$$

The resulting workspace areas are compared against the unrestricted baseline.

Heatmaps illustrate how workspace morphology changes as the joint movement range becomes more restricted.

### 4. Joint Limit Sensitivity Analysis

Compares the influence of restricting each joint individually.

Three experiments are performed:

- Joint 1 restriction.
- Joint 2 restriction.
- Joint 3 restriction.

The other two joints remain unrestricted during each experiment.

The results are plotted together to identify which joint has the greatest influence on dexterous workspace area.

### 5. Link-Length Optimization Under Joint Restrictions

Investigates whether modifying the manipulator's link lengths can compensate for reduced joint mobility.

A grid-search optimization is performed under a fixed Joint 3 restriction:

$$
q_3\in[-110^\circ,110^\circ]
$$

The optimized configuration is compared against the default configuration under identical joint restrictions.

Both workspace heatmaps and workspace areas are used to evaluate the improvement.

### 6. Co-Optimization Across Multiple Joint-Limit Scenarios

Extends the optimization procedure to multiple joint-limit configurations.

The experiments include:

- Unrestricted joint movement.
- Different Joint 3 restrictions.
- Simultaneous Joint 2 and Joint 3 restrictions.

For each scenario, the optimal link-length distribution is calculated.

The resulting optimal link lengths and maximum dexterous workspace areas are summarized and visualized.

### 7. High-Resolution Critical Transition Analysis

Investigates the critical region of Joint 3 restrictions between approximately ±105° and ±89°.

A finer angular resolution is used to identify changes in:

- Maximum dexterous workspace area.
- Optimal link-length distribution.
- Optimal length of the third link.

This experiment provides a closer examination of potential nonlinear transitions in workspace performance.

### 8. Ultra-High-Resolution Transition Analysis

Further investigates the critical region between ±93° and ±87°.

The purpose is to examine the behavior of optimization results near the transition point and identify how small changes in joint movement restrictions influence optimal manipulator morphology.

### 9. Composite Joint-Limit Co-Optimization

Investigates configurations where both Joint 2 and Joint 3 are restricted simultaneously.

Several combinations of joint limits are evaluated.

For each combination, the optimal link-length distribution is calculated and compared in terms of maximum dexterous workspace area.

This experiment helps understand how multiple mechanical constraints interact and influence optimal manipulator design.

---

## 🔬 Methodology

The project follows a numerical analysis and optimization workflow:

1. Define the manipulator's link lengths and joint-limit constraints.
2. Compute end-effector poses using forward kinematics.
3. Calculate inverse kinematics solutions for both branches.
4. Evaluate unrestricted or joint-limited reachability.
5. Calculate analytical or numerical dexterous workspace area.
6. Modify joint limits or link-length distributions.
7. Repeat workspace computation for each configuration.
8. Apply grid-search optimization to identify the best link-length distribution.
9. Compare workspace areas and morphological changes.
10. Visualize and analyze the resulting trends.

### Optimization Formulation

The link-length optimization problem can be expressed as:

$$
\max_{l_1,l_2,l_3}
A_{\mathrm{DWS}}(l_1,l_2,l_3)
$$

Subject to:

$$
l_1+l_2+l_3=1
$$

$$
l_1>0,\quad l_2>0,\quad l_3\geq0
$$

Where:

- $A_{\mathrm{DWS}}$ represents the dexterous workspace area.
- $l_1,l_2,l_3$ represent the three link lengths.

For restricted configurations, the objective becomes:

$$
\max_{l_1,l_2,l_3}
A_{\mathrm{DWS}}(l_1,l_2,l_3,\mathcal{L})
$$

Where $\mathcal{L}$ represents the imposed joint-limit constraints.

---

## 📊 Visualizations

The notebook generates several types of visualizations:

| Visualization | Purpose |
|:---|:---|
| 🔵 Workspace heatmaps | Show the spatial distribution of the dexterous workspace |
| 🟣 Optimization scatter plots | Illustrate the link-length optimization landscape |
| 📈 Area-versus-limit curves | Show the impact of joint restrictions |
| 📉 Sensitivity curves | Compare the influence of individual joints |
| 🔍 Side-by-side heatmaps | Compare workspace morphology |
| 🎯 Optimization comparison plots | Evaluate optimal configurations across scenarios |
| 🔬 Transition analysis plots | Examine nonlinear changes in workspace performance |

### Workspace Performance Metrics

Relative workspace reduction:

$$
\text{Reduction}(\%)=
\frac{A_{\mathrm{baseline}}-A_{\mathrm{restricted}}}
{A_{\mathrm{baseline}}}
\times100
$$

Workspace improvement through optimization:

$$
\text{Improvement}(\%)=
\frac{A_{\mathrm{optimized}}-A_{\mathrm{default}}}
{A_{\mathrm{default}}}
\times100
$$

---

## 🛠️ Technologies and Libraries

The project is implemented in Python using a Jupyter Notebook environment.

| Technology | Purpose |
|:---|:---|
| ![Python](https://img.shields.io/badge/Python-3776AB?logo=python&logoColor=white) | Main programming language |
| ![NumPy](https://img.shields.io/badge/NumPy-013243?logo=numpy&logoColor=white) | Numerical calculations and array operations |
| ![Matplotlib](https://img.shields.io/badge/Matplotlib-11557c) | Workspace visualization and optimization plots |
| ![Jupyter](https://img.shields.io/badge/Jupyter-F37626?logo=jupyter&logoColor=white) | Interactive experimentation and analysis |

---

## 🚀 Getting Started

### Prerequisites

Install Python and Jupyter Notebook.

Install the required libraries:

```bash
pip install numpy matplotlib jupyter
```

### Running the Project

1. Clone or download the repository.
2. Navigate to the project directory.
3. Launch Jupyter Notebook:

```bash
jupyter notebook
```

4. Open `dws2.ipynb`.
5. Execute the notebook cells sequentially.

The first cell contains the foundational functions required by the subsequent experiments.

### Important Functions

| Function | Description |
|:---|:---|
| `forward_kinematics()` | Calculates end-effector position and orientation |
| `wrap_angle()` | Normalizes angular values |
| `angle_has_equivalent_in_limits()` | Checks equivalent angles against joint limits |
| `_ik_solutions()` | Computes both inverse kinematics branches |
| `is_reachable()` | Tests unrestricted reachability |
| `is_reachable_limited()` | Tests reachability under joint limits |
| `theoretical_dws_area()` | Calculates analytical unrestricted DWS area |
| `compute_dws()` | Computes numerical unrestricted DWS |
| `compute_dws_limited()` | Computes numerical joint-limited DWS |
| `optimize_link_lengths()` | Optimizes unrestricted link lengths using grid search |

---

## 📈 Expected Outcomes

The experiments aim to provide insights into:

- The relationship between manipulator geometry and dexterous workspace.
- The impact of individual joint restrictions on workspace performance.
- Differences in sensitivity between the three joints.
- Nonlinear workspace degradation under increasingly restrictive joint limits.
- The potential of link-length optimization to compensate for mechanical constraints.
- Changes in optimal manipulator morphology under different joint-limit scenarios.
- The interaction between multiple simultaneous joint restrictions.

---

## 🔮 Future Improvements

Potential extensions include:

- Investigating asymmetric joint limits.
- Extending the analysis to manipulators with more than three links.
- Comparing different optimization algorithms.
- Increasing numerical resolution for more accurate workspace estimation.
- Performing sensitivity analysis across different total manipulator lengths.
- Investigating alternative dexterity metrics.
- Comparing analytical and numerical workspace calculations.
- Comparing theoretical workspace results with physical or simulated robotic manipulators.

---

## 📁 Repository Structure

```text
.
├── dws2.ipynb
└── README.md
```

---

## 📜 License

This project is intended for research, educational, and experimental purposes.

---

<p align="center">
  <b>🤖 Dexterous Workspace Analysis & Robotic Manipulator Optimization</b>
  <br/>
  <i>Exploring the relationship between robot geometry, joint constraints, and dexterity.</i>
</p>
