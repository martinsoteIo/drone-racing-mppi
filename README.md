# Drone racing with MPPI, without a reference trajectory

Practical work of Autonomous Robots (University of Zaragoza, 2026–27). It implements the controller of F. Zhao, X. Guan and S. Li, *Beyond Reference Trajectories: A Waypoint-Based Model Predictive Path Integral Control for Agile Drone Racing* (ICRA 2026, [arXiv:2509.14726](https://arxiv.org/abs/2509.14726)), and flies the drone race of lab 3 with it, in Gazebo with Aerostack2.

The controller is an MPPI. Twenty times per second it takes a thousand random sequences of commands, simulates each one with a model of the drone, gives it a cost, and flies the weighted average of all of them. The idea of the paper is that cost, **gate progress**: how much closer the drone gets to the next gate. There is no trajectory to plan before the race.

![One race of each cost on the two circuits](arob_lab/arob_ws/solucion/resultados/E1_paths.png)

1. [The simulations of the paper](#1-the-simulations-of-the-paper), repeated by us: its drone, on its circuits.
2. [From the drone of the paper to the drone of the lab](#2-from-the-drone-of-the-paper-to-the-drone-of-the-lab), which does not obey the same commands.
3. [The races in Gazebo](#3-the-races-in-gazebo) against lab 3 and the other two costs of the paper: experiments E1 to E9.
4. [How to run it](#4-how-to-run-it).
5. [The code](#5-the-code).

## 1. The simulations of the paper

`replicate_paper.py` flies three laps of each circuit of the paper with its drone, the whole quadrotor of Eq. 2, and the parameters of its Table I. Mean of ten flights [shortest–longest]:

| Track | | Reference time (s) | Waypoint distance (m) | Total flight time (s) | Flights completed |
|---|---|---|---|---|---|
| Circle | paper | 7.29 | 0.429 | 7.47 | |
| | ours | 7.45 | 0.411 [0.282–0.495] | 7.81 [7.50–8.73] | 10 of 10 |
| Figure-8 | paper | 10.72 | 0.380 | 11.16 | |
| | ours | 10.63 | 0.436 [0.409–0.470] | 11.39 [10.89–12.06] | 10 of 10 |
| Split-S | paper | 16.52 | 0.527 | 17.16 | |
| | ours | 16.35 | 0.471 [0.406–0.509] | 19.56 [18.63–20.46] | 10 of 10 |

![Our Fig. 3](arob_lab/arob_ws/solucion/resultados/replica/fig3.png)

The circle takes 5 % more than in the paper, and the figure-8, 2 % more. The Split-S is the circuit that we reproduce worst, 14 % slower. The reference time is that of the fastest trajectory possible, the dashed line; the controller does not know it.

The paper does not give everything. This is what we had to choose:

- **The mass of the drone,** 1 kg. With it, the reference times are those of Table II with an error of 3 % at most. The inertia and the arms are those of the [public planner](https://github.com/uzh-rpg/rpg_time_optimal) of the reference.
- **The circuits.** The gates of the circle and the figure-8 are read from the axes of Fig. 3, and the Split-S is a track of that planner. The figure does not show the height of the first two: we use 1.5 m.
- **The noise,** 4 N/s for each rotor: the best of the values that we tried.
- **What happens near a gate.** The paper adds a weight, Q_near, without its value. With it, our drone stopped in front of the gates. Here a rollout heads for the next gate only if it passes within 0.5 m of the centre.

## 2. From the drone of the paper to the drone of the lab

The paper chooses the thrust of the four rotors. The drone of the lab only accepts velocities: Aerostack2 passes them on, and a controller that Gazebo runs inside the drone chooses the attitude q and the thrust T. That controller looks for the acceleration that corrects the velocity error, within some limits. When it is written inside Eq. 2, the attitude and the rotors disappear, and this is what is left:

```
paper:   dv = g + R(q) T / m - R(q) D R(q)^T v                                       x = [p, v, q, omega, T], 17 numbers
lab:     dv = a - D v,    da = (clip((u - v) / tau, -a_max, a_max) - a) / tau_a      x = [p, v, a], 9 numbers
```

Nothing is fitted. All the values are in the files of the simulated drone, `quadrotor_base` in Aerostack2 1.1.3:

| | Value | Where it comes from |
|---|---|---|
| tau | 0.56 s | mass / `velocityGain` = 1.525 / 2.7 |
| a_max | 1, 1 and 2 m/s² in x, y and z | `maximumLinearAcceleration` |
| tau_a | 0.17 s in x, 0.20 s in y | `angularRateGain` / `attitudeGain`: the time that the drone takes to tilt |
| D | 0.14 1/s in x and y | `rotorDragCoefficient` of the four rotors |

Only one number is measured: a command takes 0.1 s to act. The rollouts start from the state that the drone will have by then (`lab/delay.py`).

**Is it right?** From 2425 instants of 82 races in Gazebo, `check_model.py` predicts where the drone will be, with the commands that were really sent, and compares it with what the drone did:

| Model | Error 0.5 s ahead | 1.0 s | 1.5 s |
|---|---|---|---|
| Our first model, fitted to the logs of Gazebo (`comparacion/fitted_model.py`) | 9.4 cm | 23.7 cm | 39.0 cm |
| Eq. 2 as the MPPI uses it, x = [p, v, a] (`lab/lab_model.py`) | 3.0 cm | 4.7 cm | 6.4 cm |
| The whole of Eq. 2 with the velocity controller (`modelo/lab_drone.py`) | 3.3 cm | 5.8 cm | 8.6 cm |

![What two of the models expected in one race](arob_lab/arob_ws/solucion/resultados/model/one_race.png)

The short model is as good as the whole equation, so nothing important is lost. The drone of the lab accelerates little: with 1 m/s² it tilts less than 10 degrees. The controller, in `mppi_core/`, is the same for both drones. Only the model changes: `replica/paper_model.py` or `lab/lab_model.py`.

## 3. The races in Gazebo

One lap: from the take-off point, through all the gates in order, and back. Mean lap time, and mean distance from the drone to the centre of the gates when it crosses them:

| | `gates.txt` | `gates_2.txt` |
|---|---|---|
| **MPPI, gate progress** (the method of the paper) | **12.5 s**, 0.33 m | **14.9 s**, 0.27 m |
| MPPI, contouring | 16.4 s, 0.25 m | 20.1 s, 0.16 m |
| MPPI, tracking | 19.7 s, 0.04 m | 23.8 s, 0.03 m |
| Lab 3, tuned for each circuit | 13.9 s, 0.27 m | 15.0 s, 0.27 m |
| Lab 3, simple version at 0.9 m/s | 23.4 s, 0.30 m | misses gate 5 |

- **Lab 3 (E2).** Gate progress is 1.4 s faster on `gates.txt` and as fast on `gates_2.txt`. The lab 3 controller was tuned by hand for each circuit. The MPPI flies both with the same parameters (E5), and nobody plans anything before the race.
- **Its weak point** is the last gate of `gates_2.txt`, which the drone reaches from the wrong side. A trajectory planned before the race goes around it. Gate progress only looks 1 s ahead, so it turns back late, and there it loses its advantage.
- **A gate that moves (E6).** Gate 2 moves 1 m to the side after 1 s of race. Gate progress crosses it in 2 of 2 races, contouring in 1 of 2 and tracking in none.
- **Samples (E3).** From 128 to 2048, the lap time does not change: 12.2 to 12.7 s.
- **Parameters (E4).** The noise σ matters little. The drone is much slower with a high temperature (27 s with λ = 2), with a horizon that is too short (17 s with K = 10) or too long (28 s with K = 60, which is also late in a quarter of the iterations).
- **Faster rivals (E7).** Tracking takes 14.3 s if the reference is more aggressive, but it passes up to 0.73 m from the centre, almost touching the frame.
- **The three costs added up (E8),** a test of our own: 12.3 s and 15.6 s. It is not better than gate progress alone, and it needs a reference.
- **The model of the drone (E9).** With our first model, gate progress takes 13.2 s and 16.5 s.

**When does a gate count?** When the drone crosses it through the opening, in order, and from the right side: the whole drone (0.32 m) has to be behind the gate first. We added this last condition because the MPPI had found a trick. In the last gate of `gates_2.txt` it came from the wrong side, touched the plane of the gate and went back, and the gate counted. The gates are only drawn in the simulation, so hitting a frame has no effect, but the rollouts keep 0.4 m away from the frame of the gate that they cross.

| | What it answers | Races |
|---|---|---|
| E1 | Which of the three costs of the paper is better? | 18 |
| E2 | Is the MPPI better than the controller of lab 3? | 8 |
| E3 | How many samples does it need? | 12 |
| E4 | How sensitive is it to the temperature λ, the noise σ and the horizon K? | 24 |
| E5 | Do the same parameters work on both circuits? | those of E1 |
| E6 | What happens if a gate moves during the race, and nobody plans again? | 6 |
| E7 | How fast can tracking and contouring go? | 8 |
| E8 | And the three costs added up? | 8 |
| E9 | How much does the model of the drone matter? | 6 |

All the tables are in [`tables.md`](arob_lab/arob_ws/solucion/resultados/tables.md), next to the figures and the files of every race. They were flown with Aerostack2 1.1.3 and without the window of Gazebo (`--headless`).

## 4. How to run it

### Start the container

Everything runs in the container of the course, with ROS 2 Humble, Gazebo and Aerostack2. The first time, `docker compose up -d` builds it, which takes some minutes.

```bash
git clone https://github.com/martinsoteIo/drone-racing-mppi.git
cd drone-racing-mppi/arob_lab
xhost +                          # Linux: lets the container open windows
docker compose up -d
docker exec -it arob_lab bash
```

On Windows, the windows need an X server such as [VcXsrv](https://sourceforge.net/projects/vcxsrv/) (display 0, with "Disable access control"). In `docker-compose.yml`, use the two lines for Windows instead of `DISPLAY: $DISPLAY`.

Then, inside the container, always from this folder. Nothing has to be compiled:

```bash
cd /root/arob_ws/solucion
```

### The simulations of the paper

They do not need Gazebo:

```bash
python3 replica_rviz.py circle                         # shows a flight in RViz: circle, figure8 or split_s
python3 replica_rviz.py split_s --speed 0.3            # in slow motion
python3 replicate_paper.py --tracks circle --seeds 1   # flies again; without options, ten flights of each circuit
```

### A race in Gazebo

```bash
bash entorno.sh restart --rviz                     # starts the simulation, with RViz
python3 drone_race_mppi.py                         # the method of the paper, on gates.txt
python3 drone_race_mppi.py --gates gates_2.txt     # on the other circuit
python3 drone_race_mppi.py --cost tracking         # one of its rivals: tracking or contour
python3 drone_race_mppi_3j.py                      # the three costs added up
python3 drone_race_lab3.py                         # our solution of lab 3; the simple one, with --version simple
```

In RViz, the gates are green, what the MPPI wants to do is blue, and the reference of the rivals is grey. `--help` shows the options.

### The experiments

```bash
python3 run_experiments.py                         # E1 to E9, about 40 minutes
python3 run_experiments.py --exp E1 E2             # only some
python3 analyze.py                                 # tables and figures
python3 check_model.py results                     # the model of the drone, with those races
```

They are saved in `results/`, which git ignores; ours are in `resultados/`. The races that are already there are not repeated, so if something fails, start the simulation again and run the same command.

Each iteration of the MPPI has 50 ms. If a race says that it is late, close RViz, start the simulation without the window of Gazebo (`bash entorno.sh restart --headless`), or use fewer samples (`--M 512`).

## 5. The code

It is in `arob_lab/arob_ws/solucion`. There is one class in each file, and the names are those of the paper: M, K, λ, U*, J, w, p_gate…

| Folder | What it has |
|---|---|
| `mppi_core/` | **The method:** the MPPI (Algorithm 1), the gate progress cost (Eq. 6) and the gates |
| `replica/` | The simulations of the paper: its drone (Eq. 2), its circuits, the figures and the view for RViz |
| `lab/` | The drone of the lab: its model, its delay, the referee of the race and the ROS 2 nodes |
| `comparacion/` | The rivals: tracking (Eq. 8), contouring (Eq. 9) and their reference trajectory. Also our first model of the drone |
| `practica3/` | Our solution of lab 3, tuned for each circuit |
| `modelo/` | The whole of Eq. 2 for the drone of the lab, to check the short model |
| `experimentos/` | What each experiment flies, its tables and its figures |
| `resultados/` | Our results |

To read it, start with `mppi_core/mppi.py` and `mppi_core/gate_progress.py`: the whole method is there.

In `arob_lab/arob_ws/src/arob_lab_drones` there is only what we use of the package of lab 3: the gates, the configuration of the simulation, the trajectory generator and the simple version of the race.
