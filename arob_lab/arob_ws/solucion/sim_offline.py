#!/usr/bin/env python3
"""Offline simulator, without ROS or Gazebo: the same MPPI and race logic as the ROS node, with one of these drones:

  --plant gazebo   the drone of the lab with its velocity controller, rebuilt from the files that Gazebo uses (lab_drone.py)
  --plant simple   the first simulator: a point mass fitted to the logs (comparacion/fitted_model.py)

Same options as drone_race_mppi.py, plus those of the plant. It writes the same .json/.csv:

  python3 sim_offline.py --gates gates_2.txt --cost contour --out results_offline/test
"""
import argparse, os, sys, time
from collections import deque
import numpy as np
from lab_drone import LabDrone
from mppi_core.gates import START, load_gates
from mppi_core.model import acceleration, rotation
from mppi_core.options import add_args, build, run_info, write_outputs

PLANT_DELAY = {'gazebo': 0.1, 'simple': 0.075}       # s, from the control iteration to the drone


class SimpleDrone:
    """Point mass with a first-order lag, identified on 11/12/2026, and a random acceleration as disturbance."""
    h = 0.01

    def __init__(self, p, tau, a_max, noise, seed):
        from comparacion.fitted_model import step_model
        self.f = step_model
        self.p, self.v, self.q = np.array([p], float), np.zeros((1, 3)), np.array([[1.0], [0], [0], [0]])
        self.tau, self.a_max, self.noise, self.rng = tau, a_max, noise, np.random.default_rng(seed)

    def step(self, u):
        self.p, self.v = self.f(self.p, self.v, u, self.h, self.tau, self.a_max)
        self.v = self.v + self.rng.normal(0.0, self.noise, 3) * self.h


def main(argv=None):
    ap = argparse.ArgumentParser(description='Offline drone race with MPPI (no ROS)')
    add_args(ap)
    ap.add_argument('--plant', default='gazebo', choices=list(PLANT_DELAY), help='drone that flies the race')
    ap.add_argument('--plant-delay', type=float, default=None, help='time until a command acts (s): 0.1, or 0.075 in simple')
    ap.add_argument('--plant-tau', type=float, default=1.0, help='simple: velocity time constant (s)')
    ap.add_argument('--plant-amax', type=float, default=1.5, help='simple: acceleration limit (m/s^2)')
    ap.add_argument('--plant-noise', type=float, default=0.3, help='simple: random acceleration disturbance (m/s^2)')
    ap.add_argument('--body-velocity', action='store_true',
                    help='velocity in the axes of the drone, as the node read it in the races of 17-18 December')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args(argv)
    if args.cost == 'watch':
        sys.exit('watch mode needs ROS (it times another controller)')
    try:
        gates = load_gates(args.gates)
    except FileNotFoundError as e:
        sys.exit(str(e))
    track, ref, mppi, race = build(args, gates)

    seed = None if args.seed is None else args.seed + 1000
    if args.plant == 'gazebo':
        drone = LabDrone(START, seed)
    else:
        drone = SimpleDrone(START, args.plant_tau, args.plant_amax, args.plant_noise, seed)
    delay = PLANT_DELAY[args.plant] if args.plant_delay is None else args.plant_delay
    on_their_way = deque([np.zeros(3)] * (int(round(delay / drone.h)) + 1))       # commands that have not acted yet
    u, ms, t, t_next = np.zeros(3), [], 0.0, 0.0
    while not race.done:
        p, v, q = drone.p[0], drone.v[0], drone.q[:, 0]
        if t >= t_next - 1e-6:                                                    # control loop, at args.rate Hz
            t_next += 1.0 / args.rate
            if args.body_velocity:
                v = rotation(q).T @ v
            tic = time.perf_counter()
            u = mppi.control(p, v, race.gate, t, acceleration(q))
            ms.append(1e3 * (time.perf_counter() - tic))
            race.record(t, p, v, u, ms[-1])
        on_their_way.append(u)
        drone.step(on_their_way.popleft()[None])
        race.step(t + drone.h, p, drone.p[0])
        t += drone.h

    plant = dict(name=args.plant, delay=delay)
    if args.plant == 'simple':
        plant.update(tau=args.plant_tau, amax=args.plant_amax, noise=args.plant_noise)
    summary = race.summary(ms, period_ms=1000.0 / args.rate, **run_info(args, gates), simulator='offline', plant=plant,
                           ref_duration=round(ref.duration, 3) if ref is not None else None)
    write_outputs(args.out, summary, race.log)
    if not args.quiet:
        print(f"{args.cost:8s} {os.path.basename(args.gates):11s} M={args.M:<5d} "
              f"{'OK ' if summary['ok'] else 'FAIL'} lap {summary['lap_time_exit']} s "
              f"(race {summary['lap_time']} s), gates {summary['gates_ok']}/{summary['n_gates']}, "
              f"misses {summary['misses']}, gate err {summary['gate_err_mean']}/{summary['gate_err_max']} m, "
              f"vmax {summary['v_max']}, {summary['compute_ms_median']} ms/it"
              + (f", reference of {ref.duration:.1f} s, dev {summary['dev_mean']} m" if ref is not None else ', no reference'))
    return summary


if __name__ == '__main__':
    main()
