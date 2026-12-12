# Kinodynamic RRT Obstacle Avoidance

Code: `rrt/obstacles.py`, `rrt/collision.py`, `rrt/kinodynamic_rrt.py`, `rrt/avoidance.py`,
`scripts/non_obstacle_detector.py`, `scripts/non_rrt_node.py`, `non_state_machine.py`.
Parameter values: `config/non_rrt.yaml`, `vehicle.yaml`.

```
scan + map ─► non_obstacle_detector ─► obstacle points
                          non_state_machine (rate f_s) ⇄ rrt/plan service ⇄ non_rrt_node
                                   └─► rrt/trajectory ─► pure_pursuit
```

The RRT is called only when the path ahead is blocked; the car then commits to the detour.

| State machine | Obstacle detection | RRT steps | Tree growth |
|---|---|---|---|
| ![](materials/rrt_state_machine.png) | ![](materials/rrt_obstacle_detection.png) | ![](materials/rrt_steps.png) | ![](materials/rrt_tree_growth.png) |

## 1. Obstacle detection

Beam $(r_i, \alpha_i)$ placed with the lidar pose at the scan time:

$$
x_i = x_l + r_i\cos(\psi_l + \alpha_i), \qquad y_i = y_l + r_i\sin(\psi_l + \alpha_i)
$$

Not a wall when, with $D$ the map distance field:

$$
D(x_i, y_i) > m_d + \gamma\,r_i
$$

Points are clustered in scan order (gap $< c_\text{gap}$). A cluster is dropped if it has fewer than $n_{\min}$ points, if it is too large ($2\max_j\lVert\mathbf{p}_j - \bar{\mathbf{p}}\rVert > s_{\max}$), or if it lies outside the track:

$$
\min_j d_j > w_L - m_t \quad\lor\quad \max_j d_j < -w_R + m_t
$$

## 2. Vehicle model

State $q = (x, y, \psi, \delta)$, integrated over arc length $s$ (rear axle, wheelbase $L$):

$$
\frac{\mathrm{d}x}{\mathrm{d}s} = \cos\psi, \qquad
\frac{\mathrm{d}y}{\mathrm{d}s} = \sin\psi, \qquad
\frac{\mathrm{d}\psi}{\mathrm{d}s} = \frac{\tan\delta}{L}, \qquad
\frac{\mathrm{d}\delta}{\mathrm{d}s} = \operatorname{clip}\!\left(\delta_\text{cmd} - \delta,\ \pm\frac{\dot\delta_{\max}}{v_p}\right)
$$

Usable limits: $\delta_{\max} = \eta_\delta\,\delta_\text{joint}$ and $\dot\delta_{\max} = \eta_{\dot\delta}\,\dot\delta_\text{servo}$.

Midpoint integration with step $\Delta s$:

$$
\begin{aligned}
\delta_{k+1} &= \delta_k + \operatorname{clip}\!\left(\delta_\text{cmd} - \delta_k,\ \pm\tfrac{\dot\delta_{\max}}{v_p}\Delta s\right) \\
\psi_{k+1} &= \psi_k + \tfrac{\tan\delta_{k+1}}{L}\Delta s, \qquad \bar\psi = \tfrac12(\psi_k + \psi_{k+1}) \\
x_{k+1} &= x_k + \cos\bar\psi\,\Delta s, \qquad y_{k+1} = y_k + \sin\bar\psi\,\Delta s
\end{aligned}
$$

## 3. Tree growth

Each iteration does the following:
1. **Sample:** the goal with probability $p_g$, otherwise a point near the path.
2. **Pick a node** to grow from.
3. **Simulate** every reachable steering primitive for one edge $\ell_e$.
4. **Keep** the collision-free edge that ends closest to the sample.
5. **Test the goal gate** at each pose of that edge.

**Sample** (path index $j$ between the car and the goal, left normal $\mathbf{n}_j$):

$$
\mathbf{p}_s = \mathbf{p}_j + u\,\mathbf{n}_j, \qquad u \sim \mathcal{U}(-w_s, w_s)
$$

**Nearest node** (forward-only, heading-aware):

$$
\beta_k = \left|\operatorname{wrap}\big(\operatorname{atan2}(y_s - y_k, x_s - x_k) - \psi_k\big)\right|, \qquad
m_k =
\begin{cases}
\infty & \beta_k > \tfrac{\pi}{2} \ \lor\ \text{fails}_k \ge n_\text{fail} \\
\lVert \mathbf{p}_s - \mathbf{p}_k \rVert + w_h\,\beta_k & \text{otherwise}
\end{cases}
$$

**Motion primitives.** Steering grid of $n_c$ commands, restricted to those reachable within one edge:

$$
\delta_\text{cmd} \in \operatorname{linspace}(-\delta_{\max}, \delta_{\max}, n_c), \qquad
|\delta_\text{cmd} - \delta| \le \Delta\delta_e = \frac{\dot\delta_{\max}}{v_p}\,\ell_e
$$

**Collision check.** The footprint is covered by $n_o$ circles along the car axis:

$$
\rho = \sqrt{\left(\tfrac{l_f + l_r}{2 n_o}\right)^2 + \left(\tfrac{w}{2}\right)^2}, \qquad
D(\mathbf{c}_k) - \rho \ge m_w, \qquad \min_j \lVert \mathbf{c}_k - \mathbf{o}_j \rVert - \rho \ge m_o
$$

**Goal gate.** A pose $(x, y, \psi)$ reaches the goal $(x_g, y_g, \psi_g)$ when:

$$
0 \le (\mathbf{p} - \mathbf{p}_g)\cdot\mathbf{t}_g \le g_d, \qquad
\left|(\mathbf{p} - \mathbf{p}_g)\cdot\mathbf{n}_g\right| < g_w, \qquad
|\operatorname{wrap}(\psi - \psi_g)| < g_\psi
$$

**Cost.** After the first solution the tree grows $n_\text{ref}$ more iterations, within the time budget $t_b$:

$$
c_n = c_\text{parent} + \ell_n + w_\delta \sum_k |\delta_k - \delta_{k-1}|
$$

## 4. Detour

**Lead-in.** Plan from where the car will be when the plan is ready:

$$
\delta_0 = \arctan\frac{L\,\dot\psi}{v}, \qquad
\ell_\text{lead} = v\,\big(t_\text{elapsed} + t_b + t_\text{lead}\big)
$$

**Goal.** A point on the global path past the obstacle, at index

$$
k = \max\big(k_\text{block} + n(d_\text{after}),\ n(d_{\min})\big)
$$

It is advanced until there is no obstacle within $d_\text{after}$ before it or $\ell_m$ after it, up to $n(d_{\max})$.

**Planning speed.** The tree is shaped for the speed $v_p$ it plans at:

$$
\delta_{\max}(v_p) = \min\!\left(\delta_{\max},\ \arctan\frac{L\,a_\text{lat}}{v_p^2}\right), \qquad
n_c(v_p) = \max\!\left(n_c,\ 2\left\lceil\frac{\delta_{\max}(v_p)}{\Delta\delta_e(v_p)}\right\rceil + 1\right)
$$

Speeds are tried in order until one finds a path:

$$
v_p \in \big\{\operatorname{clip}(v, v_{\min}, v_\text{avoid}),\ \ \lambda\,v_p^{(1)},\ \ v_{\min}\big\}
$$

If the start is in collision, the planner retries with $m_o \leftarrow m_\text{esc}$.

**Merge.** The end offset $d_\text{end}$ is blended back to the path over $\ell_m$:

$$
d(\xi) = d_\text{end}\big(1 - \xi^2(3 - 2\xi)\big), \qquad \xi \in (0, 1]
$$

**Speed profile.** With $\kappa_i = \tan\delta_i / L$:

$$
v_i \le \min\!\left(v_\text{ref},\ v_\text{avoid},\ \sqrt{\tfrac{a_\text{lat}}{|\kappa_i|}}\right), \qquad
v_{i+1}^2 \le v_i^2 + 2a\,\Delta s_i, \qquad
v_i^2 \le v_{i+1}^2 + 2a\,\Delta s_i
$$

## 5. State machine

The path is checked up to $s_\text{reach} = d_\text{check} + v\,t_\text{check}$. It is blocked where the footprint comes within $m_o$ of an obstacle point.

| State | Follows | Transition |
|---|---|---|
| GLOBAL | global path | blocked → request RRT |
| AVOID | committed detour | end reached → GLOBAL; off the detour by more than $e_\text{replan}$ or detour blocked → replan |
| BLOCKED | path + braking | detour found → AVOID; clear → GLOBAL |

Braking: $v = \min\big(v_\text{path},\ \sqrt{2\,a_b\,\Delta s_\text{stop}}\big)$, stopping the rear axle $d_\text{stop}$ before the blocked pose.

## Symbols

Parameter = name in the config file (— = derived or computed).

| Symbol | Definition | Unit | Parameter |
|---|---|---|---|
| $r_i$, $\alpha_i$ | Beam range and angle | m, rad | — |
| $x_l, y_l, \psi_l$ | Lidar pose at scan time | m, rad | — |
| $D(x, y)$ | Distance to the nearest map wall | m | — |
| $m_d$, $\gamma$ | Wall-test margin, range gain | m, m m⁻¹ | `detect_wall_margin`, `detect_range_gain` |
| $c_\text{gap}$, $n_{\min}$ | Cluster gap, minimum points per cluster | m, — | `cluster_gap`, `min_points` |
| $s_{\max}$ | Maximum cluster size | m | `max_size` |
| $\mathbf{p}_j$, $\bar{\mathbf{p}}$ | Cluster point, cluster centre | m | — |
| $d_j$ | Lateral offset of a cluster point from the path | m | — |
| $w_L$, $w_R$ | Free track width left / right | m | — |
| $m_t$ | Track margin | m | `track_margin` |
| $q = (x, y, \psi, \delta)$ | Car state: rear axle position, heading, steering | m, rad | — |
| $s$, $\Delta s$ | Arc length, integration step | m | —, `integration_step` |
| $L$ | Wheelbase | m | `wheelbase` |
| $\delta_\text{cmd}$ | Steering command | rad | — |
| $\delta_{\max}$, $\delta_\text{joint}$, $\eta_\delta$ | Usable max steering, joint limit, usable fraction | rad, rad, — | —, `max_steering_angle`, `steer_margin` |
| $\dot\delta_{\max}$, $\dot\delta_\text{servo}$, $\eta_{\dot\delta}$ | Usable steering rate, servo limit, usable fraction | rad s⁻¹, rad s⁻¹, — | —, `max_steering_speed`, `steer_rate_margin` |
| $v_p$ | Planning speed | m s⁻¹ | — |
| $p_g$ | Goal sampling probability | — | `goal_bias` |
| $\ell_e$ | Edge length | m | `edge_length` |
| $\mathbf{p}_s$, $u$, $w_s$ | Sample point, lateral offset, sampling half width | m | —, —, `sample_width` |
| $\mathbf{n}_j$ | Left normal of path point $j$ | — | — |
| $\beta_k$, $m_k$ | Bearing to the sample, nearest-node metric | rad, m | — |
| $w_h$ | Heading weight | m rad⁻¹ | `w_heading` |
| $n_\text{fail}$ | Failed extensions before a node is retired | — | `max_fails` |
| $n_c$ | Number of steering commands | — | `n_controls` |
| $\Delta\delta_e$ | Steering change reachable in one edge | rad | — |
| $n_o$, $\rho$ | Footprint circles, circle radius | —, m | — |
| $l_f$, $l_r$, $w$ | Rear axle to front / rear, car width | m | `footprint_front`, `footprint_rear`, `footprint_width` |
| $\mathbf{c}_k$, $\mathbf{o}_j$ | Footprint circle centre, obstacle point | m | — |
| $m_w$, $m_o$ | Wall margin, obstacle margin | m | `wall_margin`, `obstacle_margin` |
| $\mathbf{p}_g, \psi_g$, $\mathbf{t}_g, \mathbf{n}_g$ | Goal pose, its tangent and normal | m, rad, — | — |
| $g_d$, $g_w$, $g_\psi$ | Goal gate depth, half width, heading tolerance | m, m, rad | `goal_depth`, `goal_tolerance`, `goal_yaw_tolerance` |
| $c_n$, $\ell_n$ | Node cost, edge length | m | — |
| $w_\delta$ | Steering-change weight | m rad⁻¹ | `w_steer` |
| $n_\text{ref}$, $t_b$ | Refinement iterations, time budget | —, s | `refine_iterations`, `time_budget` |
| $\delta_0$, $\dot\psi$, $v$ | Estimated steering, yaw rate, car speed | rad, rad s⁻¹, m s⁻¹ | — |
| $\ell_\text{lead}$ | Lead-in length | m | — |
| $t_\text{elapsed}$, $t_\text{lead}$ | Time on earlier tries, data age + request latency | s | —, from `rate` |
| $k$, $k_\text{block}$, $n(\cdot)$ | Goal index, index of first blocked pose, points per distance | — | — |
| $d_\text{after}$ | Goal distance past the obstacle | m | `goal_after_obstacle` |
| $d_{\min}$, $d_{\max}$ | Min / max goal distance ahead | m | `min_goal_distance`, `max_goal_distance` |
| $\ell_m$ | Merge length | m | `merge_length` |
| $a_\text{lat}$ | Max lateral acceleration | m s⁻² | `max_lateral_accel` |
| $v_{\min}$, $v_\text{avoid}$, $\lambda$ | Min planning speed, max detour speed, slow-down factor | m s⁻¹, m s⁻¹, — | `min_plan_speed`, `avoid_speed_max`, `slow_down_factor` |
| $m_\text{esc}$ | Escape obstacle margin | m | `escape_margin` |
| $d_\text{end}$, $\xi$ | End offset from the path, merge fraction | m, — | — |
| $\kappa_i$ | Path curvature | m⁻¹ | — |
| $v_\text{ref}$, $v_\text{path}$ | Global path speed | m s⁻¹ | path CSV |
| $a$ | Max longitudinal acceleration | m s⁻² | `max_acceleration` |
| $f_s$ | State machine rate | Hz | `rate` |
| $d_\text{check}$, $t_\text{check}$ | Look-ahead distance and time | m, s | `check_distance`, `check_time` |
| $e_\text{replan}$ | Max distance from the detour | m | `replan_distance` |
| $a_b$, $d_\text{stop}$ | Braking deceleration, stop distance | m s⁻², m | `brake_decel`, `stop_distance` |
| $\Delta s_\text{stop}$ | Distance left to the stop point | m | — |
