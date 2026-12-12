# Real-Car Comparison: Optimal Trajectory in Frenet Frame vs. Kinodynamic RRT

Both planners ran on the real car in the same scenario:
- Track: `lab2_track`, reference = centreline (18.85 m).
- Same three static obstacles and the same start pose.
- Same Pure Pursuit controller, commanded speed at most 1.0 m s⁻¹.
- Two laps per run.

Plots are from [analysis/analyze_runs.py](analysis/analyze_runs.py) and the numbers are in [analysis/summary.txt](analysis/summary.txt).

## Results

| Metric | Frenet | RRT |
|---|---|---|
| Lateral error $e_{y,\mathrm{RMS}}$ / max [m] | **0.248** / **0.494** | 0.272 / 0.539 |
| Lateral error, GLOBAL mode only [m] | 0.147 | 0.144 |
| Velocity error $\mathrm{RMSE}(v_\mathrm{cmd} - v)$ [m s⁻¹] | **0.017** | 0.138 |
| Time BLOCKED [s] | **0** | 3.0 |
| Lap 1 (standing start) / Lap 2 (flying) [s] | **18.67** / **18.00** | 19.84 / 18.34 |
| Planner rate (median) | 10 Hz, continuous | on demand (52 plans) |
| Pure Pursuit rate (median) | 50 Hz | 50 Hz |

![Driven path](analysis/path.gif)
![Lateral tracking error](analysis/tracking_error.png)
![Velocity tracking](analysis/velocity_tracking.png)
![Lap times](analysis/lap_times.png)
![Update rates](analysis/planner_rate.png)
