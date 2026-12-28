# Gate-progress MPPI for the drone race

Practical work for Autonomous Robots (University of Zaragoza, 2026–27): a ROS 2 node that flies the drone race of lab 3 with MPPI. It implements F. Zhao, X. Guan and S. Li, *Beyond Reference Trajectories: A Waypoint-Based Model Predictive Path Integral Control for Agile Drone Racing* (ICRA 2026, [arXiv:2509.14726](https://arxiv.org/abs/2509.14726)). As in the paper, the same controller runs with three costs:

| `--cost` | What it rewards | What it needs | Role |
|---|---|---|---|
| `progress` | getting closer to the next gate | only the gates | the method of the paper |
| `tracking` | staying on the reference point of each instant | a trajectory computed before the race | comparison |
| `contour` | staying on the reference path and advancing along it | the path of the same trajectory | comparison |

The node reads the drone pose and velocity and sends velocity commands to Aerostack2 at 20 Hz. The paper commands the thrust of each rotor on a full quadrotor model; here the rollouts use a point mass whose velocity follows the command with a first-order lag (τ = 1.0 s, a ≤ 1.5 m/s²), identified from Gazebo logs.

## Files

**The method, `mppi_core/`.** It only knows where the gates are.

| File | Contents |
|---|---|
| `gates.py` | The gates: coordinates of the two circuits, take-off point and reading of gates files. |
| `track.py` | Class `Track`: geometry of the gates and crossing test. |
| `model.py` | Model of the drone used in the rollouts. |
| `mppi.py` | Class `MPPI`: the controller, with the gate progress cost. |
| `race.py` | Class `Race`: gate counter, times and metrics. |
| `options.py` | Command-line options shared by the node and the simulator, and the files of each race. |

**The comparison, `comparacion/`.** Two controllers that follow a trajectory computed before the race. They are the same MPPI with another cost. The method does not use anything from here: gate progress still races if the folder is deleted.

| File | Contents |
|---|---|
| `tracking.py` | Class `MPPITracking`: trajectory tracking. |
| `contour.py` | Class `MPPIContour`: contouring control. |
| `reference.py` | Class `Reference`: the trajectory that both follow. |
| `min_snap.py` | Minimum-snap polynomials, to compute that trajectory. |

`practica3/drone_race.py` is the other rival, the lab 3 node timed in E2: minimum snap with optimised segment times and a velocity controller with feed-forward. The node in `src/arob_lab_drones` is another version, which plans the same gates at a constant 0.9 m/s.

**Scripts and results**

| File | Purpose |
|---|---|
| `drone_race_mppi.py` | ROS 2 node: one race with the chosen cost. `--cost watch` controls nothing and only times another controller. |
| `sim_offline.py` | The same race without ROS or Gazebo, for quick checks. |
| `run_experiments.py` | Flies every experiment back to back and saves one `.json`, `.csv` and `.log` per race. |
| `analyze.py` | Turns the results into tables (`results/resumen.md`) and figures. |
| `identify.py` | Fits the drone model to the `.csv` of a race. |
| `entorno.sh` | Starts and stops the simulation from a terminal. |
| `resultados/` | Our results: tables, figures and the files of every race. |

Variables and options have the names of the paper (M, K, λ, Σ, U*, J, w, p_gate, Q, q_c, μ, θ); the list of symbols is at the top of `mppi_core/mppi.py`, and those of the other two costs are in their classes.

## Run it

Keep this folder inside `arob_lab/arob_ws`, which the `arob_lab` container mounts at `/root/arob_ws`. Everything runs in the container and nothing has to be compiled. On Windows, clone the repository with `git clone -c core.autocrlf=input <url>`, so that `entorno.sh` keeps its Linux line endings.

```bash
source /opt/ros/humble/setup.bash
source /root/arob_ws/install/setup.bash
cd /root/arob_ws/solucion

# quick check without Gazebo (a few seconds)
python3 sim_offline.py --gates /root/arob_ws/src/arob_lab_drones/data/gates.txt --cost progress

# simulation (add --rviz to open RViz), then one race
bash entorno.sh restart && sleep 25
python3 drone_race_mppi.py --gates /root/arob_ws/src/arob_lab_drones/data/gates.txt --cost progress --out results/test/progress

# all the experiments (45-60 min), then tables and figures
python3 run_experiments.py
python3 analyze.py results
```

`run_experiments.py --exp E1 E6` flies only some experiments, `--dry-run` lists the races without flying, and races already saved are skipped unless `--force` is given. Leave the computer idle while it runs: the MPPI has 50 ms per iteration, and `analyze.py` leaves out the races that overran the cycle in more than half of their iterations (except in E3 and the horizons of E4, where the computing time is what is measured).

## Experiments

| | What changes | Races |
|---|---|---|
| E1 | the three costs on `gates.txt` and `gates_2.txt`, 3 seeds | 18 |
| E2 | the lab 3 node, timed the same way | 4 |
| E3 | number of samples, 128 to 2048 | 15 |
| E4 | temperature λ, noise σ and horizon K, one at a time | 24 |
| E5 | both circuits with the same parameters (read from E1) | – |
| E6 | gate 2 moves 1 m in the middle of the race | 6 |
| E7 | more aggressive tracking and contouring | 8 |

Metrics, the same for every controller:

- **Lap time:** from leaving a 0.3 m sphere around the take-off point to coming back to it after the last gate.
- **Success:** every gate crossed inside its 1.5 m frame, in order.
- **Gate error:** distance from the crossing point to the gate centre.

## Results in Gazebo (17–18 December 2026)

Mean lap time and mean gate error, over the successful laps for the lap time:

| | `gates.txt` | `gates_2.txt` |
|---|---|---|
| MPPI, gate progress | 13.7 s, 0.55 m | 16.8 s, 0.37 m |
| MPPI, tracking | 19.8 s, 0.21 m | 24.0 s, 0.17 m (2 of 3 laps) |
| MPPI, contouring | 19.6 s, 0.29 m | 22.6 s, 0.16 m |
| Lab 3 node, tuned for each circuit | 13.8 s, 0.32 m | 14.9 s, 0.28 m |

When gate 2 moves 1 m during the race (E6), gate progress still crosses it in 2 of 2 races; tracking and contouring miss it in 2 of 2.

The tables of every experiment are in [`resultados/resumen.md`](resultados/resumen.md) (in Spanish), next to the figures and the files of each race. New runs are saved in `results/`, so they do not mix with these. In E6, `contour_s1` and `tracking_s2` overran the control cycle and were flown again; the files of the repeated races are still to be added.
