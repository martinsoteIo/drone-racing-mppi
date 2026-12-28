#!/usr/bin/env python3
"""Offline simulator, without ROS or Gazebo: the same MPPI and race logic as the ROS node, on a
point-mass plant that mimics the Aerostack2 speed controller in Gazebo (identified on 11/12/2026:
velocity time constant ~1.0 s, acceleration limit ~1.5 m/s^2, 50-100 ms of delay).

Same options as drone_race_mppi.py, plus the plant parameters. It writes the same .json/.csv:

  python3 sim_offline.py --gates gates_2.txt --cost contour --out results_offline/test
"""
import argparse, os, sys, time
from collections import deque
import numpy as np
from mppi_core.gates import START, load_gates
from mppi_core.model import step_model
from mppi_core.options import add_args, build, run_info, write_outputs


def main(argv=None):
    ap = argparse.ArgumentParser(description='Offline drone race with MPPI (no ROS)')
    add_args(ap)
    ap.add_argument('--plant-tau', type=float, default=1.0, help='plant velocity time constant (s)')
    ap.add_argument('--plant-amax', type=float, default=1.5, help='plant acceleration limit (m/s^2)')
    ap.add_argument('--plant-delay', type=float, default=0.075, help='plant command delay (s)')
    ap.add_argument('--plant-noise', type=float, default=0.3, help='random acceleration disturbance (m/s^2)')
    ap.add_argument('--quiet', action='store_true')
    args = ap.parse_args(argv)
    if args.cost == 'watch':
        sys.exit('watch mode needs ROS (it times another controller)')
    try:
        gates = load_gates(args.gates)
    except FileNotFoundError as e:
        sys.exit(str(e))
    track, ref, mppi, race = build(args, gates)

    hs = 0.01                                            # plant step: 100 Hz
    sub = max(1, int(round(1.0 / (args.rate * hs))))     # plant steps per control step
    p, v = np.array(START, float), np.zeros(3)
    buf = deque([np.zeros(3)] * (int(round(args.plant_delay / hs)) + 1))
    rng = np.random.default_rng(None if args.seed is None else args.seed + 1000)
    u, ms, t, step = np.zeros(3), [], 0.0, 0
    while not race.done:
        if step % sub == 0:
            tic = time.perf_counter()
            u = mppi.control(p, v, race.gate, t)
            ms.append(1e3 * (time.perf_counter() - tic))
            race.record(t, p, v, u, ms[-1])
        buf.append(u)
        p1, v1 = step_model(p, v, buf.popleft(), hs, args.plant_tau, args.plant_amax)
        v1 = v1 + rng.normal(0.0, args.plant_noise, 3) * hs
        race.step(t + hs, p, p1)
        p, v, t, step = p1, v1, t + hs, step + 1

    summary = race.summary(ms, period_ms=1000.0 / args.rate, **run_info(args, gates), simulator='offline',
                           plant=dict(tau=args.plant_tau, amax=args.plant_amax, delay=args.plant_delay,
                                      noise=args.plant_noise),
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
