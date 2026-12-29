# Gate-progress MPPI for the drone race

Practical work for Autonomous Robots (University of Zaragoza, 2026–27). It implements F. Zhao, X. Guan and S. Li, *Beyond Reference Trajectories: A Waypoint-Based Model Predictive Path Integral Control for Agile Drone Racing* (ICRA 2026, [arXiv:2509.14726](https://arxiv.org/abs/2509.14726)), and flies the drone race of lab 3 with it. There are three parts:

1. **The simulations of the paper, repeated by us** (`replica/`): its drone, Eq. (2), on its circuits, to compare with its Fig. 3 and Table II.
2. **The same method on the drone of the lab**, in Gazebo with Aerostack2 (`mppi_core/`). The question there is how to go from Eq. (2), which commands the rotors, to a drone that only accepts velocities.
3. **The comparison** with the lab 3 controller (`practica3/`) and with the other costs of the paper (`comparacion/`).

## 1. The simulations of the paper

`replicate_paper.py` flies three laps of each circuit with the full quadrotor of Eq. (2) and the parameters of Table I (M = 8192, K = 20, Δt = 0.03 s, λ = 0.01). It uses the class `MPPI` of `mppi_core/` with the same gate progress cost; only the model and its input change. Mean of 10 flights [min–max]:

| Track | | Reference time (s) | Waypoint distance (m) | Total flight time (s) | Flights completed |
|---|---|---|---|---|---|
| Circle | paper | 7.29 | 0.429 | 7.47 | |
| | ours | 7.45 | 0.422 [0.373–0.501] | 7.77 [7.50–8.04] | 10 of 10 |
| Figure-8 | paper | 10.72 | 0.380 | 11.16 | |
| | ours | 10.63 | 0.416 [0.372–0.473] | 11.60 [10.86–12.66] | 10 of 10 |
| Split-S | paper | 16.52 | 0.527 | 17.16 | |
| | ours | 16.35 | 0.466 [0.433–0.511] | 20.08 [19.23–21.75] | 10 of 10 |

![Our Fig. 3](resultados/replica/fig3.png)

`replica_rviz.py` plays these flights in RViz at real speed, with the gates, the reference and the drone.

The reference time is that of the minimum-time trajectory (dashed line), CPC in the paper and `replica/time_optimal.py` here. With the same seeds the numbers still change a little from one computer to another: a rounding difference is enough for the MPPI to choose another path.

The paper leaves out some data, and this is what we used:

- **Mass:** 1 kg. It is the one that makes the reference times fit Table II (1.5 % of error on average in the three circuits; with 0.9 or 1.1 kg it is 5 %). Inertia, arm and torque constant are the defaults of the [public CPC planner](https://github.com/uzh-rpg/rpg_time_optimal).
- **Circuits:** the gates of the circle and the figure-8 are read from the axes of Fig. 3, and the Split-S is the track of that planner. The height of the first two, 1.5 m, is ours. As in the figure, a flight ends 2 m from the last point.
- **Noise:** σ = 4 N/s for each rotor, the best of the values we tried for the circle and the figure-8 together.
- **Near the gate:** instead of the weight Q_near of Eq. (7), whose value is not given and which made the drone stop in front of the gates, a rollout heads for the next gate only if it passes within 0.5 m of the centre.

The Split-S is the circuit that we reproduce worst, 17 % slower than in the paper.

## 2. From Eq. (2) to the drone of the lab

The MPPI of the paper chooses the thrust of the four rotors. In the lab the input u is a velocity command: Aerostack2 passes it on, and a controller that Gazebo runs inside the drone chooses the attitude q and the thrust T. That controller looks for the acceleration that corrects the velocity error, `m a = K_v (u - v)`, within some limits. So, in Eq. (2),

```
paper:   dv = g + R(q) T / m - R(q) D R(q)^T v
lab:     dv = a - D v,     da = (clip((u - v) / tau, -a_max, a_max) - a) / tau_a
```

The state goes from 17 numbers to 9, x = [p, v, a]. Every value is in the files of the simulated drone, nothing is fitted:

| | Value | Where it comes from |
|---|---|---|
| τ | 0.56 s | m / K_v = 1.525 kg / 2.7, mass and `velocityGain` |
| a_max | 1, 1 and 2 m/s² in x, y and z | `maximumLinearAcceleration` |
| τ_a | 0.17 s in x, 0.20 s in y | K_ω / K_R, `angularRateGain` / `attitudeGain`: the time that the drone takes to tilt |
| D | 0.14 s⁻¹ in x and y | `rotorDragCoefficient` of the four rotors |

The only number that we measured is the delay, 0.1 s from the state that the MPPI reads to the moment when its command acts. The rollouts start from the state that the drone will have by then.

**Is it right?** `check_model.py` predicts the next 1.5 s from 7192 instants of the 71 races of December, with the commands that were really sent, and compares with what the drone did in Gazebo:

| Model | Error 0.5 s ahead | 1.0 s | 1.5 s |
|---|---|---|---|
| First model, fitted to those logs (τ = 1.0 s, a ≤ 1.5 m/s²), as it flew in December | 11.6 cm | 28.0 cm | 46.4 cm |
| Eq. (2) + velocity controller, as the MPPI uses it (`mppi_core/model.py`) | 4.8 cm | 7.7 cm | 10.6 cm |
| Eq. (2) + velocity controller, whole: attitude, rotors and noise-free controller (`lab_drone.py`) | 4.6 cm | 7.2 cm | 10.2 cm |

![What each model expected in one race](resultados/modelo/predicted_paths.png)

The short model is as good as the whole one: with 1 m/s² the drone tilts less than 10 degrees, and the attitude and the rotors only matter as a small lag.

`lab_drone.py` is also the drone of the offline simulator. `check_model.py --races` flies the 71 races again there: it gives the same verdict in 69, and the lap times differ 0.7 s on average (3.9 %). Contouring is the one that differs most, because in Gazebo it needs about 40 ms per iteration and its commands arrive later.

## 3. Races in the lab

**In Gazebo, 17–18 December 2026.** Mean lap time of the successful laps and mean gate error. The MPPI had the first model (`--model fitted`) and K = 30:

| | `gates.txt` | `gates_2.txt` |
|---|---|---|
| MPPI, gate progress | 13.7 s, 0.55 m | 16.8 s, 0.37 m |
| MPPI, gate progress with K = 20 | 12.1 s, 0.41 m | – |
| MPPI, tracking | 19.8 s, 0.21 m | 24.0 s, 0.17 m (2 of 3 laps) |
| MPPI, contouring | 19.6 s, 0.29 m | 22.6 s, 0.16 m |
| Lab 3 node, tuned for each circuit | 13.8 s, 0.32 m | 14.9 s, 0.28 m |

When gate 2 moves 1 m during the race (E6), gate progress still crosses it in 2 of 2 races; tracking and contouring miss it in 2 of 2. In those races the node also took the velocity of the drone as if it were in the axes of the earth, and Aerostack2 gives it in those of the drone; it is corrected now.

**In the offline simulator, with the model of section 2 and K = 20,** the horizon of the paper. **These laps are still to be flown in Gazebo:**

| | `gates.txt` | `gates_2.txt` |
|---|---|---|
| MPPI, gate progress | 12.0 s, 0.42 m | 13.0 s, 0.32 m |
| – passing closer to the centre (`--margin 0.4`) | 12.1 s, 0.32 m | 13.1 s, 0.26 m |
| – with the first model (`--model fitted`) | 12.3 s, 0.34 m | 14.8 s, 0.32 m |
| MPPI, tracking | 19.6 s, 0.04 m | 23.7 s, 0.03 m |
| MPPI, contouring | 17.2 s, 0.29 m | 20.7 s, 0.16 m |

Every lap was complete, 5 or 6 of each. The lab 3 node needs ROS, so it is not in the table: its times are those of Gazebo, above.

The tables of every experiment are in [`resultados/resumen.md`](resultados/resumen.md) (in Spanish), next to the figures and the files of each race. New runs, also those of `replicate_paper.py`, are saved in `results/`, so they do not mix with these. In E6, `contour_s1` and `tracking_s2` overran the control cycle and were flown again; the files of the repeated races are still to be added.

## Files

**The method, `mppi_core/`.** It only knows where the gates are.

| File | Contents |
|---|---|
| `gates.py` | The gates: coordinates of the two circuits, take-off point and reading of gates files. |
| `track.py` | Class `Track`: geometry of the gates and crossing test. |
| `model.py` | Class `Model`: the drone in the rollouts, section 2. |
| `mppi.py` | Class `MPPI`: the controller, with the gate progress cost. |
| `race.py` | Class `Race`: gate counter, times and metrics. |
| `options.py` | Command-line options shared by the node and the simulator, and the files of each race. |

**The comparison, `comparacion/`.** Controllers that use a trajectory computed before the race. They are the same MPPI with another cost. The method does not use anything from here: gate progress still races if the folder is deleted.

| File | Contents |
|---|---|
| `tracking.py` | Class `MPPITracking`: trajectory tracking. |
| `contour.py` | Class `MPPIContour`: contouring control. |
| `mppi_3j.py` | Class `MPPI3J`: gate progress, tracking and contouring added up. |
| `reference.py` | Class `Reference`: the trajectory that they use. |
| `min_snap.py` | Minimum-snap polynomials, to compute that trajectory. |
| `fitted_model.py` | The first model of the drone, to compare it with the one of `mppi_core/`. |

`practica3/drone_race.py` is the other rival, the lab 3 node timed in E2: minimum snap with optimised segment times and a velocity controller with feed-forward. The node in `src/arob_lab_drones` is another version, which plans the same gates at a constant 0.9 m/s.

**The replica, `replica/`.**

| File | Contents |
|---|---|
| `quadrotor.py` | Eq. (2) for any drone, and the values of the drone of the paper. |
| `mppi_quad.py` | Class `MPPIQuad`: the MPPI of `mppi_core/` with that drone. |
| `circuits.py` | The circuits of Fig. 3. |
| `time_optimal.py` | The minimum-time reference. Its results are saved in `reference/`; to compute them again it needs `casadi`. |
| `simulate.py`, `plots.py` | One flight and its metrics, and the figures. |
| `replica.rviz` | View of RViz for `replica_rviz.py`. |

**Scripts and results**

| File | Purpose |
|---|---|
| `replicate_paper.py` | Fig. 3 and Table II with our simulations. |
| `replica_rviz.py` | Shows those flights in RViz. It needs ROS 2, but not Gazebo. |
| `lab_drone.py` | The drone of the lab, rebuilt from the files that Gazebo uses: Eq. (2), its motors and its velocity controller. |
| `check_model.py` | Compares the models of the drone, and the offline simulator, with the races of Gazebo. |
| `drone_race_mppi.py` | ROS 2 node: one race with the chosen cost. `--cost watch` controls nothing and only times another controller. |
| `drone_race_mppi_3j.py` | The same node with the MPPI that adds up the three costs. |
| `sim_offline.py` | The same race without ROS or Gazebo, with `lab_drone.py`. |
| `run_experiments.py` | Flies every experiment back to back and saves one `.json`, `.csv` and `.log` per race. |
| `analyze.py` | Turns the results into tables (`results/resumen.md`) and figures. |
| `identify.py` | Fits the first model of the drone to the `.csv` of a race. |
| `entorno.sh` | Starts and stops the simulation from a terminal. |
| `resultados/` | Our results: tables, figures and the files of every race. |

Variables and options have the names of the paper (M, K, λ, Σ, U*, J, w, p_gate, Q, q_c, μ, θ); the list of symbols is at the top of `mppi_core/mppi.py`, and those of the other two costs are in their classes.

## Run it

**Without Gazebo**, on any computer with Python 3, `numpy` and `matplotlib`:

```bash
python3 replicate_paper.py --tracks circle --seeds 1        # one flight of the paper's circle; without options, all of them
python3 check_model.py                                      # the models against the races of Gazebo (some minutes)
python3 sim_offline.py --gates gates.txt                    # one race of the lab
```

**In RViz**, the flights of the replica. It needs ROS 2, so run it in the container (see below), but the simulation does not have to be running:

```bash
python3 replica_rviz.py circle                              # or figure8, or split_s
python3 replica_rviz.py split_s --speed 0.3                 # slow motion
```

**In Gazebo.** Keep this folder inside `arob_lab/arob_ws`, which the `arob_lab` container mounts at `/root/arob_ws`; [`arob_lab/README.md`](../../README.md) explains how to start the container. Everything runs in it and nothing has to be compiled. On Windows, clone the repository with `git clone -c core.autocrlf=input <url>`, so that `entorno.sh` keeps its Linux line endings.

```bash
source /opt/ros/humble/setup.bash
cd /root/arob_ws/solucion

# simulation (add --rviz to open RViz), then one race
bash entorno.sh restart && sleep 25
python3 drone_race_mppi.py --gates /root/arob_ws/src/arob_lab_drones/data/gates.txt --out results/test/progress

# all the experiments (about an hour), then tables and figures
python3 run_experiments.py
python3 analyze.py results
```

`run_experiments.py --exp E1 E6` flies only some experiments, `--dry-run` lists the races without flying, `--offline` flies them in the offline simulator, and races already saved are skipped unless `--force` is given. Leave the computer idle while it runs: the MPPI has 50 ms per iteration, and `analyze.py` leaves out the races that overran the cycle in more than half of their iterations (except in E3 and the horizons of E4, where the computing time is what is measured).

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
| E8 | the three costs added up: both circuits, 3 seeds, and gate 2 moving 1 m | 8 |
| E9 | gate progress with the first model of the drone, to compare it with E1 | 6 |

Metrics, the same for every controller:

- **Lap time:** from leaving a 0.3 m sphere around the take-off point to coming back to it after the last gate.
- **Success:** every gate crossed inside its 1.5 m frame, in order.
- **Gate error:** distance from the crossing point to the gate centre.

## The three costs added up

`drone_race_mppi_3j.py` flies a second MPPI, next to that of the paper, which minimises `J = alpha_gate J_gate + alpha_track J_track + alpha_contour J_contour`. The paper does not do this: it is a test of our own. The weights are the three numbers of `--alpha` (1, 0.0001 and 0.003 by default). It uses 512 samples to stay inside the 50 ms cycle, because it computes the three costs in every iteration:

```bash
python3 drone_race_mppi_3j.py --gates /root/arob_ws/src/arob_lab_drones/data/gates.txt
```

Mean lap time and mean gate error of 5 races in the offline simulator, still to be flown in Gazebo (E8):

| | `gates.txt` | `gates_2.txt` |
|---|---|---|
| Gate progress | 12.0 s, 0.42 m | 13.0 s, 0.32 m |
| Gate progress, `--margin 0.4` | 12.1 s, 0.32 m | 13.1 s, 0.26 m |
| Added up, weights 1 1 1 | 19.7 s, 0.06 m | 23.9 s, 0.07 m |
| Added up, default weights | 12.1 s, 0.38 m | 13.6 s, 0.27 m |

With weights 1 1 1 the tracking cost sets the pace: the drone is as slow as with tracking alone, and it misses gate 2 when it moves (5 of 5), as tracking does. With the default ones it is almost as fast as gate progress, passes closer to the centre and still crosses the gate that moves (5 of 5). But gate progress does the same without any trajectory if the rollouts have to pass closer to the centre (`--margin 0.4`), so the sum is not worth its cost.
