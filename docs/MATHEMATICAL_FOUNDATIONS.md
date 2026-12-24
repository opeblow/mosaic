# MOSAIC Mathematical Foundations

## 1. Purpose

This document defines the mathematical methods selected for MOSAIC's initial implementation. Methods are chosen for CPU feasibility, explainability, testability, and deterministic behavior. Each subsystem includes a baseline and an upgrade path.

## 2. Notation and Frames

- State time index: $k$, timestep $\Delta t$.
- World frame: ENU, pose $(x, y, \psi)$.
- Ego control: $u_k = [a_k, \delta_k]^T$ (longitudinal acceleration, steering angle).
- Generic object state (CV): $x_k = [x, y, v_x, v_y]^T$.
- Gaussian belief: $\mathcal{N}(\hat{x}, P)$.

## 3. Simulation and Vehicle Dynamics

### 3.1 Kinematic Bicycle Model (Baseline)

For ego/vehicle agents:

$$
\dot{x} = v \cos(\psi), \quad \dot{y} = v \sin(\psi), \quad
\dot{\psi} = \frac{v}{L}\tan(\delta), \quad \dot{v} = a
$$

Discrete Euler (baseline, fixed $\Delta t$):

$$
x_{k+1}=x_k + v_k\cos(\psi_k)\Delta t,\quad
y_{k+1}=y_k + v_k\sin(\psi_k)\Delta t
$$
$$
\psi_{k+1}=\psi_k + \frac{v_k}{L}\tan(\delta_k)\Delta t,\quad
v_{k+1}=\mathrm{clip}(v_k + a_k\Delta t, 0, v_{max})
$$

**Assumptions**: low/ moderate speed, no tire slip model, planar road, rigid body.
**Why**: stable, cheap, deterministic, adequate for planning/control research prototype.

### 3.2 Agent Scripted Motion

Non-ego agents use deterministic scripts:
- lane-follow constant speed,
- IDM-like car-following,
- turning waypoint follower.

IDM (optional baseline):

$$
a = a_{max}\left[1-\left(\frac{v}{v_0}\right)^\delta_{idm} - \left(\frac{s^*(v,\Delta v)}{s}\right)^2\right]
$$

## 4. Sensor Modelling

### 4.1 Coordinate Transforms

World point $p^w$ to sensor frame $s$:

$$
p^s = R_{ws}^T (p^w - t_{ws})
$$

Camera-like bearing/range:

$$
r = \sqrt{x_s^2+y_s^2}, \quad \theta = \mathrm{atan2}(y_s, x_s)
$$

### 4.2 Measurement Noise

Baseline additive Gaussian noise:

$$
z = h(x) + \nu, \quad \nu \sim \mathcal{N}(0, R)
$$

Examples:
- Lidar range/bearing: $R = \mathrm{diag}(\sigma_r^2, \sigma_\theta^2)$
- Radar radial velocity: $v_r = \frac{v_x x + v_y y}{\sqrt{x^2+y^2}} + \nu$

### 4.3 Detection/Visibility Model

Detection probability:

$$
P_D(d, occ) = P_{base} \cdot e^{-\alpha d} \cdot (1-occ)
$$

False positives sampled as Poisson process with rate $\lambda_{fp}$ (seeded). Occlusion $occ\in[0,1]$ from ray intersection.

**Assumption**: simple parametric sensor model, not physically calibrated.

## 5. Perception

### 5.1 Lidar Clustering (Baseline)

Use Euclidean clustering on 2D points (grid/DBSCAN-lite):

- neighbor threshold $\epsilon$
- min points $m$
- cluster centroid as position measurement
- axis-aligned bounding box for size

### 5.2 Measurement Extraction

For cluster $C$:

$$
\hat{p} = \frac{1}{|C|}\sum_{p_i\in C} p_i, \quad
\hat{R}_p \approx \frac{\sigma^2}{|C|}I_2
$$

Class is passed through from sensor model in baseline (explicitly labeled as simulated perception baseline, not learned vision).

## 6. Multi-Sensor Fusion

### 6.1 Time Alignment

Measurements buffered and interpolated to fusion tick $t_f$ (nearest or linear for position/velocity). Baseline uses nearest-within-window.

### 6.2 Gated Association

Mahalanobis distance:

$$
d_M^2 = (z - H\hat{x})^T S^{-1} (z - H\hat{x}), \quad S = HPH^T + R
$$

Accept association if $d_M^2 \le \gamma$ (chi-square gate).

### 6.3 Covariance-Weighted Fusion (Independent Sensors)

For two Gaussian position estimates:

$$
P_f = (P_1^{-1}+P_2^{-1})^{-1}, \quad
\hat{x}_f = P_f(P_1^{-1}\hat{x}_1 + P_2^{-1}\hat{x}_2)
$$

Used when sensors observe same object at same tick after association.

## 7. State Estimation and Tracking

### 7.1 Constant Velocity Kalman Filter (Baseline)

State $x=[x,y,v_x,v_y]^T$:

$$
x_{k+1} = F x_k + w_k, \quad z_k = H x_k + v_k
$$

$$
F = \begin{bmatrix}
1&0&\Delta t&0\\
0&1&0&\Delta t\\
0&0&1&0\\
0&0&0&1
\end{bmatrix},\quad
H = \begin{bmatrix}1&0&0&0\\0&1&0&0\end{bmatrix}
$$

Process noise (discrete white acceleration model):

$$
Q = q \begin{bmatrix}
\frac{\Delta t^4}{4}&0&\frac{\Delta t^3}{2}&0\\
0&\frac{\Delta t^4}{4}&0&\frac{\Delta t^3}{2}\\
\frac{\Delta t^3}{2}&0&\Delta t^2&0\\
0&\frac{\Delta t^3}{2}&0&\Delta t^2
\end{bmatrix}
$$

Predict/update:

$$
\hat{x}^- = F\hat{x},\; P^- = FPF^T + Q
$$
$$
K = P^-H^T(HP^-H^T+R)^{-1},\;
\hat{x} = \hat{x}^- + K(z-H\hat{x}^-),\;
P=(I-KH)P^-
$$

### 7.2 Data Association

Baseline: global nearest neighbor using Mahalanobis cost; Hungarian algorithm for assignment when dense.

Track management:
- birth: unmatched measurement creates tentative track
- confirm: $M$ hits in $N$ frames
- delete: $K$ consecutive misses or covariance/age limits

## 8. Persistent World Model and Temporal Memory

### 8.1 World Entity State

Each entity stores:

$$
e = (\hat{x}, P, c, t_{last}, s_{obs}, s_{occ}, m)
$$

where $c$ class, $s_{obs}$ observation status, $s_{occ}$ occlusion probability, $m$ memory flag.

### 8.2 Memory Decay

For unseen object with last confidence $p_0$:

$$
p(t) = p_0 \exp\left(-\frac{t-t_{last}}{\tau}\right)
$$

Promote occlusion confidence when visibility is blocked:

$$
p_{mem}(t)=p(t)\cdot (\beta + (1-\beta) s_{occ})
$$

Prune when $p_{mem}<p_{min}$ or age exceeds TTL.

**Assumption**: short-term persistence only; no long-term map learning.

## 9. Occlusion Reasoning

### 9.1 2D Ray/Footprint Visibility

Represent objects as footprints (circles/rectangles). A target is occluded along ray $\rho$ if any blocker intersects before target:

$$
occ = \mathbb{1}[\min_{b \in B} d(\rho,b) < d(\rho,target)]
$$

Visibility probability aggregated over sampled rays:

$$
s_{vis}=1-\frac{1}{N_r}\sum_{i=1}^{N_r} occ_i
$$

Grid-based approximation used for speed.

## 10. Behaviour Prediction

### 10.1 Constant-Velocity Baseline

$$
p_{k+n}=p_k + v_k n\Delta t
$$

Covariance propagation:

$$
P_{k+n}=F^n P_k (F^n)^T + \sum_{i=0}^{n-1}F^i Q (F^i)^T
$$

### 10.2 Multi-Hypothesis Prediction

Hypotheses $h \in \{CV, decel, lane-follow\}$ with probabilities $\pi_h$:

$$
\sum_h \pi_h = 1, \quad \pi_h \propto \exp(-J_h)
$$

$J_h$ combines maneuver compatibility, acceleration realism, and lane adherence.

### 10.3 Prediction Metrics

ADE/FDE:

$$
ADE=\frac{1}{TN}\sum_{t,i}\| \hat{p}_{t,i}-p_{t,i}\|_2,\quad
FDE=\frac{1}{N}\sum_i\| \hat{p}_{T,i}-p_{T,i}\|_2
$$

## 11. Uncertainty Estimation

### 11.1 State Uncertainty

Use covariance trace / max eigenvalue:

$$
U_{state}=\mathrm{tr}(P_{pos})
$$

### 11.2 Innovation Consistency (NIS)

$$
\nu_k=z_k-H\hat{x}_k^-,\quad NIS_k=\nu_k^T S_k^{-1}\nu_k
$$

Compare to chi-square bounds for filter health.

### 11.3 Prediction Uncertainty

For hypothesis set:

$$
H_{pred} = -\sum_h \pi_h \log(\pi_h), \quad U_{spread}=\sum_h \pi_h \|\mu_h-\bar{\mu}\|^2
$$

## 12. Risk Assessment

### 12.1 Time-to-Collision (Point/Longitudinal Approx)

For relative distance $d$ and closing speed $v_c>0$:

$$
TTC = \frac{d}{v_c}
$$

If $v_c \le 0$, TTC is infinite.

### 12.2 Collision Probability Proxy

For sampled ego trajectory points and predicted object distributions:

$$
P_{coll} \approx 1-\prod_{t}(1-p_{coll,t})
$$

Baseline $p_{coll,t}$ uses Gaussian overlap / safety-radius threshold:

$$
p_{coll,t} = \Pr(\|p_{ego,t}-p_{obj,t}\| < r_{safe})
$$

In baseline implementation, use deterministic conservative approximation (Mahalanobis distance threshold) before Monte Carlo.

### 12.3 Risk Score

$$
R = w_1 \phi(TTC_{min}) + w_2 \phi(d_{min}) + w_3 P_{coll} + w_4 U_{pred}
$$

Risk levels mapped by thresholds (`LOW/MEDIUM/HIGH/CRITICAL`).

## 13. Decision-Making and Motion Planning

### 13.1 Rule-Based Maneuver Policy (Baseline)

Finite-state policy with hysteresis:
- `LANE_KEEP` if $R < r_1$
- `FOLLOW` if lead vehicle ahead and $r_1 \le R < r_2$
- `YIELD/DECEL` if $r_2 \le R < r_3$
- `STOP` if $R \ge r_3$ or safety override

Hysteresis prevents oscillation between modes.

### 13.2 Trajectory Sampling (Lattice-Lite)

Generate candidate longitudinal profiles (speed targets/stop profiles) and lateral offsets:

$$
\mathcal{T}=\{\tau_1,...,\tau_n\}
$$

Cost:

$$
J(\tau)=k_{safe}J_{safe}+k_{prog}J_{progress}+k_{comfort}J_{jerk}+k_{lane}J_{lane}
$$

Subject to constraints:
- velocity/accel/jerk bounds
- curvature/steering bounds
- collision check against predicted occupancies

Select minimum-cost feasible trajectory.

## 14. Control

### 14.1 Longitudinal PID

Speed error $e_v = v_{ref}-v$:

$$
a = K_p e_v + K_i \int e_v dt + K_d \frac{de_v}{dt}
$$

Output saturated to $[a_{min}, a_{max}]$.

### 14.2 Lateral Pure Pursuit

Lookahead point at distance $L_d$:

$$
\delta = \arctan\left(\frac{2L\sin(\alpha)}{L_d}\right)
$$

where $\alpha$ is heading error to lookahead point, $L$ wheelbase.

**Assumption**: low-speed stability; gains tuned per scenario speed range.

## 15. Safety Monitoring

### 15.1 Runtime Checks

- sensor staleness: $t_{now}-t_{last\_sensor} > \tau_{sensor}$
- track quality: NIS out-of-bounds ratio
- planner validity: constraints/collision check pass
- watchdog: module timeout

### 15.2 Fallback Policy

If any critical check fails:

$$
a_{cmd} = \max(a_{min}, a_{fallback\_decel}), \quad \delta_{cmd}=0 \text{ (or lane-hold)}
$$

until stop or recovery conditions met.

## 16. Evaluation Mathematics

- Tracking: count-based TP/FP/FN/ID switches; simplified MOTA-like score.
- Localization/estimation: RMSE.
- Prediction: ADE/FDE.
- Safety: min distance, min TTC, collision count.
- Comfort: mean/max jerk.
- Runtime: mean/P95 step time.

## 17. Numerical/Implementation Notes

- Use fixed $\Delta t$ and deterministic ordering for all loops.
- Clamp divisions by zero (e.g., TTC with non-closing speed).
- Symmetrize covariance matrices after updates: $P \leftarrow (P+P^T)/2$.
- Use seeded RNG streams per module (`sim`, `sensor_camera`, etc.).
- Log all units and frame IDs.

## 18. Explicit Limitations

- 2D planar assumption; no suspension/tire dynamics.
- Simplified sensor noise/occlusion models.
- Baselines are not SOTA perception/prediction models.
- No formal safety proof; simulation evidence only.
- Results depend on scenario distribution and parameter tuning.

## 19. Learned Model Interfaces (Day 1 Amendment)

PyTorch is optional and reserved for learned perception (`LearnedDetectionModel`) and learned prediction (`LearnedPredictor`), which implement the same contracts as the classical baselines (`DetectionSet`, `PredictionSet`). No neural network replaces a classical method where the classical method is more appropriate. Classical deterministic methods are the mandatory default path and define the comparison baseline for any learned model.
