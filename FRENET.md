# Optimal Trajectory in Frenet Frame

Code: `frenet/frenet_path.py` (Frenet frame), `frenet/frenet_optimal.py` (planner),
`scripts/frenet_node.py`, `scripts/yhom_local_planner.py`, `yhom_state_machine.py`.
Parameter values: `config/yhom_planner.yaml`, `yhom_state_machine.yaml`, `vehicle.yaml`.

```
global path ─► frenet_node ─► (s, d, Δψ, v), track widths
scan ─► obstacle_detector ─► obstacles [s_start, s_end] × [d_min, d_max]
          └─► yhom_local_planner (rate f_p) ─► yhom_state_machine ─► pure_pursuit
```

| Frenet frame | Obstacle detection | Obstacle bounds |
|---|---|---|
| ![](materials/frenet_frame.png) | ![](materials/frenet_obstacle_detection.png) | ![](materials/frenet_obstacle_bounds.png) |

| Quintic candidates | Cost and speed profile | State machine |
|---|---|---|
| ![](materials/frenet_quintic_sampling.png) | ![](materials/frenet_cost.png) | ![](materials/frenet_state_machine.png) |

## 1. Frenet frame

Closed polyline $\mathbf{p}_i = (x_i, y_i)$, $i = 0..N-1$:

$$
\ell_i = \lVert \mathbf{p}_{i+1} - \mathbf{p}_i \rVert, \qquad
\psi_i = \operatorname{atan2}(\Delta y_i, \Delta x_i), \qquad
s_i = \sum_{k<i} \ell_k, \qquad L_p = \sum_k \ell_k
$$

$$
\kappa_i = \frac{\operatorname{wrap}(\psi_i - \psi_{i-1})}{\tfrac12(\ell_i + \ell_{i-1})}, \qquad
\bar\psi_i = \psi_{i-1} + \tfrac12 \operatorname{wrap}(\psi_i - \psi_{i-1})
$$

Point at $(s, d)$, with tangent $\mathbf{t} = (\cos\psi, \sin\psi)$ and left normal $\mathbf{n} = (-\sin\psi, \cos\psi)$:

$$
\mathbf{P}(s, d) = \mathbf{r}(s) + d\,\mathbf{n}(s)
$$

**Cartesian → Frenet** (nearest segment, searched within a window around the last index):

$$
\tau_i = \operatorname{clip}\!\left(\frac{(\mathbf{q} - \mathbf{p}_i)\cdot\Delta\mathbf{p}_i}{\ell_i^2}, 0, 1\right), \qquad
\mathbf{c}_i = (\mathbf{q} - \mathbf{p}_i) - \tau_i \Delta\mathbf{p}_i
$$

$$
s = s_i + \tau_i \ell_i, \qquad
d = \operatorname{sign}\big(\Delta\mathbf{p}_i \times (\mathbf{q} - \mathbf{p}_i)\big)\,\lVert \mathbf{c}_i \rVert
$$

**Frenet → Cartesian:** $x = x_b - d\sin\psi(s)$, $y = y_b + d\cos\psi(s)$.

**Signed distance along the closed path:**

$$
\Delta s(s_2, s_1) = \big((s_2 - s_1 + \tfrac12 L_p) \bmod L_p\big) - \tfrac12 L_p
$$

**Track widths** $d_\text{left}(s)$, $d_\text{right}(s)$: ray-march along $\pm\mathbf{n}$ in the occupancy grid up to $w_{\max}$.

**Car state** (rear axle, speed $v$, heading error $\Delta\psi = \operatorname{wrap}(\psi_\text{car} - \psi(s))$):

$$
\dot s = \frac{v\cos\Delta\psi}{\max(1 - \kappa d,\ \epsilon)}, \qquad
\dot d = v\sin\Delta\psi, \qquad
d' = \frac{\mathrm{d}d}{\mathrm{d}s} = (1 - \kappa d)\tan\Delta\psi
$$

## 2. Candidate paths

Distance ahead $\sigma \in [0, H]$ with step $\Delta\sigma$, so $s = s_0 + \sigma$.

**Initial state** $(d_0, d'_0, d''_0)$: taken from the previous plan at the car's $s$ if the car is within $e_\text{replan}$ of it, else
$(d,\ (1 - \kappa d)\tan\Delta\psi,\ 0)$.

**Quintic** for target offset $d_T$ and maneuver length $L$:

$$
d(\sigma) = \sum_{k=0}^{5} a_k \sigma^k, \qquad
\begin{cases}
d(0) = d_0,\ d'(0) = d'_0,\ d''(0) = d''_0 \\
d(L) = d_T,\ d'(L) = 0,\ d''(L) = 0
\end{cases}
$$

$$
a_0 = d_0,\quad a_1 = d'_0,\quad a_2 = \tfrac12 d''_0, \qquad
\begin{bmatrix} L^3 & L^4 & L^5 \\ 3L^2 & 4L^3 & 5L^4 \\ 6L & 12L^2 & 20L^3 \end{bmatrix}
\begin{bmatrix} a_3 \\ a_4 \\ a_5 \end{bmatrix}
=
\begin{bmatrix} d_T - a_0 - a_1 L - a_2 L^2 \\ -a_1 - 2a_2 L \\ -2a_2 \end{bmatrix}
$$

For $\sigma > L$: $d = d_T$, $d' = d'' = d''' = 0$.

**Sampling.** Allowed band for the car centre (half width $\tfrac{w}{2}$, wall margin $m_w$):

$$
d_\text{up}(\sigma) = d_\text{left}(\sigma) - \tfrac{w}{2} - m_w, \qquad
d_\text{low}(\sigma) = -\big(d_\text{right}(\sigma) - \tfrac{w}{2} - m_w\big)
$$

$$
d_T \in \Big[\max_\sigma d_\text{low},\ \min_\sigma d_\text{up}\Big] \text{ with step } \Delta d,\ \cup\ \{0\}, \qquad
L \in \mathcal{L},\quad L \ge \max(v\,T_{\min},\ \min\mathcal{L})
$$

## 3. Feasibility

**Track bounds** (beyond the first $\sigma_0$ of the path): $d_\text{low}(\sigma) \le d(\sigma) \le d_\text{up}(\sigma)$.

**Obstacles.** Interval $[\sigma_a, \sigma_b] \times [d_{\min}, d_{\max}]$ grown by the overhang $l_f, l_r$ and margin $m_o$:

$$
\sigma \in [\sigma_a - l_f - m_o,\ \sigma_b + l_r + m_o], \qquad
g(\sigma) = \max\!\Big(d_{\min} - \big(d + \tfrac{w}{2}\big),\ \big(d - \tfrac{w}{2}\big) - d_{\max}\Big)
$$

$$
\text{reject if } g(\sigma) <
\begin{cases} 0 & \sigma < \sigma_0 \\ m_o & \text{otherwise} \end{cases}
$$

**Curvature** of the offset path, with $a = 1 - \kappa_r d$:

$$
\kappa = \frac{a\,(a\kappa_r + d'') + 2\kappa_r d'^2}{\left(a^2 + d'^2\right)^{3/2}}, \qquad
\text{reject if } a \le \epsilon \ \text{ or } \ |\kappa| > \kappa_{\max} = \eta\,\frac{\tan\delta_{\max}}{L_{wb}}
$$

## 4. Cost

$$
J = w_j \int_0^L (d''')^2\,\mathrm{d}\sigma
+ w_o\, d_T^2
+ \frac{w_l}{L}
+ w_c\,(d_T - d_T^\text{prev})^2
+ w_\text{cl} \sum_\text{obs} \int \max\big(0,\ c_\text{pref} - g(\sigma)\big)^2 \mathrm{d}\sigma
$$

$$
(d_T^*, L^*) = \arg\min J, \qquad w_c < w_o \ \text{(so the car returns to } d = 0\text{)}
$$

## 5. Output

$$
\theta = \operatorname{atan2}(d',\ 1 - \kappa_r d), \qquad \psi = \psi_r + \theta
$$

$$
v(\sigma) = \min\!\left(v_\text{ref}(\sigma),\ v_{\max},\ \sqrt{\frac{a_\text{lat}}{|\kappa(\sigma)|}}\right),
\qquad v \le v_\text{avoid} \ \text{ if } \max|d| > d_\epsilon
$$

No feasible candidate → empty trajectory.

## 6. State machine

Corridor blocked when an obstacle overlaps $|d| \le \tfrac{w}{2} + m_c$ within

$$
s_\text{reach} = d_\text{trig} + v\,t_\text{trig}\ \ (+\,d_\text{rel} \text{ in AVOID / BLOCKED})
$$

| State | Follows | Transition |
|---|---|---|
| GLOBAL | global path | blocked → AVOID (path) / BLOCKED (no path) |
| AVOID | local path | no path → BLOCKED; clear for $t_\text{clear}$ ∧ $\lvert d\rvert < d_\text{ret}$ ∧ $t > t_\text{avoid}$ → GLOBAL |
| BLOCKED | global path + braking | path stable for $t_\text{clear}$ → AVOID; clear ∧ $\lvert d\rvert < d_\text{ret}$ → GLOBAL |

Braking: $v = \sqrt{2\,a_b\,\Delta s_\text{stop}}$, stopping the front bumper $d_\text{stop}$ before the obstacle.

## Symbols

Parameter = name in the config file (— = derived or computed).

| Symbol | Definition | Unit | Parameter |
|---|---|---|---|
| $\mathbf{p}_i = (x_i, y_i)$ | Global path point $i$ | m | path CSV |
| $\ell_i$, $\Delta\mathbf{p}_i$ | Length and vector of segment $i \to i+1$ | m | — |
| $\psi_i$, $\bar\psi_i$ | Segment heading, point heading | rad | — |
| $s_i$, $L_p$ | Arc length of point $i$, total path length | m | — |
| $\kappa_i$, $\kappa_r$ | Reference path curvature | m⁻¹ | — |
| $\mathbf{r}(s)$, $\mathbf{t}$, $\mathbf{n}$ | Reference point, unit tangent, unit left normal | m, — | — |
| $s$, $d$ | Frenet coordinates: along the path, lateral offset (+ left) | m | — |
| $\mathbf{q}$, $\tau_i$, $\mathbf{c}_i$ | Query point, projection fraction, offset to segment | m, —, m | — |
| $x_b, y_b$ | Interpolated base point on the path | m | — |
| $d_\text{left}$, $d_\text{right}$ | Free width left / right of the path | m | — |
| $w_{\max}$ | Maximum measured track width | m | `max_width` |
| $v$ | Car speed | m s⁻¹ | — |
| $\psi_\text{car}$, $\Delta\psi$ | Car heading, heading error to the path | rad | — |
| $\dot s$, $\dot d$ | Frenet velocities | m s⁻¹ | — |
| $d'$, $d''$, $d'''$ | Derivatives of $d$ w.r.t. arc length | —, m⁻¹, m⁻² | — |
| $\epsilon$ | Small lower bound on $1 - \kappa d$ | — | — |
| $\sigma$, $\sigma_0$ | Distance ahead of the car, near zone with relaxed checks | m | — |
| $H$, $\Delta\sigma$ | Planning horizon, sample step | m | `horizon`, `step` |
| $s_0$ | Car arc length at plan time | m | — |
| $d_0, d'_0, d''_0$ | Initial lateral state | m, —, m⁻¹ | — |
| $e_\text{replan}$ | Max distance to the previous plan to reuse it | m | `replan_distance` |
| $d_T$, $d_T^\text{prev}$ | Target lateral offset (current, previous plan) | m | — |
| $\Delta d$ | Target offset sampling step | m | `d_step` |
| $L$, $\mathcal{L}$ | Maneuver length, set of candidate lengths | m | `maneuver_lengths` |
| $T_{\min}$ | Minimum maneuver time | s | `min_maneuver_time` |
| $a_k$ | Quintic coefficients | m¹⁻ᵏ | — |
| $d_\text{up}$, $d_\text{low}$ | Allowed band for the car centre | m | — |
| $w$ | Car width | m | `footprint_width` |
| $l_f$, $l_r$ | Rear axle to front bumper / rear end | m | `footprint_front`, `footprint_rear` |
| $m_w$, $m_o$ | Wall margin, obstacle margin | m | `wall_margin`, `obstacle_margin` |
| $\sigma_a, \sigma_b$ | Obstacle start / end ahead of the car | m | — |
| $d_{\min}, d_{\max}$ | Obstacle lateral extent | m | — |
| $g(\sigma)$ | Lateral gap car edge ↔ obstacle | m | — |
| $\kappa$, $\kappa_{\max}$ | Candidate path curvature, its limit | m⁻¹ | — |
| $\eta$ | Steering safety factor | — | — |
| $\delta_{\max}$, $L_{wb}$ | Max steering angle, wheelbase | rad, m | `max_steering_angle`, `wheelbase` |
| $w_j, w_o, w_l, w_c, w_\text{cl}$ | Cost weights: jerk, offset, length, consistency, clearance | — | `w_jerk`, `w_offset`, `w_length`, `w_consistency`, `w_clearance` |
| $c_\text{pref}$ | Preferred obstacle clearance | m | `clearance_preferred` |
| $\theta$, $\psi_r$ | Heading relative to the path, path heading | rad | — |
| $v_\text{ref}$, $v_{\max}$ | Path speed, vehicle max speed | m s⁻¹ | path CSV, `max_speed` |
| $a_\text{lat}$ | Max lateral acceleration | m s⁻² | `max_lateral_accel` |
| $v_\text{avoid}$, $d_\epsilon$ | Speed cap off the path, offset threshold for it | m s⁻¹, m | `avoid_speed_max`, — |
| $f_p$ | Local planner rate | Hz | `rate` |
| $m_c$ | Corridor margin | m | `corridor_margin` |
| $d_\text{trig}$, $t_\text{trig}$ | Trigger distance and time | m, s | `trigger_distance`, `trigger_time` |
| $d_\text{rel}$ | Extra reach in AVOID / BLOCKED | m | `release_distance` |
| $t_\text{clear}$, $t_\text{avoid}$ | Hold time, minimum AVOID time | s | `clear_time`, `min_avoid_time` |
| $d_\text{ret}$ | $\lvert d\rvert$ counted as back on the path | m | `return_d` |
| $a_b$, $d_\text{stop}$ | Braking deceleration, stop distance | m s⁻², m | `brake_decel`, `stop_distance` |
| $\Delta s_\text{stop}$ | Distance left to the stop point | m | — |
