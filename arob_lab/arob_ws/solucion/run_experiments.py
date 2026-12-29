#!/usr/bin/env python3
"""Runs the experiments of the practical work one race after another and saves, for every race,
<results>/<experiment>/<run>.json (summary), .csv (log at the control rate) and .log (node output).

With the simulation running (Gazebo + Aerostack2, as in lab 3):
  python3 run_experiments.py                 # every experiment, 3 seeds
  python3 run_experiments.py --exp E1 E6     # only some
  python3 run_experiments.py --dry-run       # list the races without flying
Without ROS (offline simulator, minutes instead of an hour):
  python3 run_experiments.py --offline

Races already saved are skipped, so after a crash restart the simulation and run the same command
again. --force repeats them.
"""
import argparse, json, os, re, shlex, signal, subprocess, sys, tempfile, time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from mppi_core.gates import DATA_DIR as DATA   # noqa: E402  (~/arob_ws/src/arob_lab_drones/data or $AROB_WS/...)
from mppi_core.options import COSTS            # noqa: E402
LISTS = ('gates.txt', 'gates_2.txt')
P3_FILE = os.path.join(HERE, 'practica3', 'drone_race.py')   # the lab 3 node that E2 flies


def experiments(n_seeds, p3_mode='velocity'):
    S = list(range(1, n_seeds + 1))
    S2 = S[:2]
    E = {}
    E['E1'] = ('Los tres costes en el mismo MPPI (y E5: las dos listas con los mismos parámetros)',
               [dict(name=f'{c}_{g[:-4]}_s{s}', cost=c, gates=g, seed=s) for g in LISTS for c in COSTS for s in S])
    E['E2'] = ('Frente a la solución de la práctica 3 (cronometrada en modo watch)',
               [dict(name=f"{'p3v' if p3_mode == 'velocity' else 'p3'}_{g[:-4]}_r{s}", p3=True, gates=g)
                for g in LISTS for s in S2])
    E['E3'] = ('Número de muestras M (progreso de puerta, gates.txt)',
               [dict(name=f'M{m}_s{s}', cost='progress', gates='gates.txt', M=m, seed=s)
                for m in (128, 256, 512, 1024, 2048) for s in S])
    E['E4'] = ('Parámetros del MPPI, uno cada vez (progreso de puerta, gates.txt)',
               [dict(name=f'lam{v}_s{s}', cost='progress', gates='gates.txt', lambda_=v, seed=s)
                for v in (0.1, 0.25, 1.0, 2.0) for s in S2] +
               [dict(name=f'sigma{v}_s{s}', cost='progress', gates='gates.txt', sigma=v, seed=s)
                for v in (0.6, 0.9, 1.6, 2.4) for s in S2] +
               [dict(name=f'K{v}_s{s}', cost='progress', gates='gates.txt', K=v, seed=s)
                for v in (10, 30, 40, 60) for s in S2])
    E['E6'] = ('Puerta 2 desplazada 1 m en y en t = 1 s, sin replanificar (gates.txt)',
               [dict(name=f'{c}_s{s}', cost=c, gates='gates.txt', seed=s, move_gate=2,
                     move_offset=(0.0, 1.0, 0.0), move_at=1.0) for c in COSTS for s in S2])
    E['E7'] = ('Agresividad de los métodos con referencia (gates.txt)',
               [dict(name=f'tracking_ref_amax{a}_s{s}', cost='tracking', gates='gates.txt', ref_amax=a, seed=s)
                for a in (2.0, 3.0) for s in S2] +
               [dict(name=f'contour_wprog{mu}_s{s}', cost='contour', gates='gates.txt', mu=mu, seed=s)
                for mu in (32, 128) for s in S2])
    E['E8'] = ('Los tres costes sumados en un MPPI, también con la puerta 2 desplazada (M = 512)',
               [dict(name=f'3j_{g[:-4]}_s{s}', cost='3j', gates=g, M=512, seed=s) for g in LISTS for s in S] +
               [dict(name=f'3j_moved_s{s}', cost='3j', gates='gates.txt', M=512, seed=s, move_gate=2,
                     move_offset=(0.0, 1.0, 0.0), move_at=1.0) for s in S2])
    E['E9'] = ('El modelo del dron en el MPPI: el primero, ajustado a los registros (el de la ecuación 2 es el de E1)',
               [dict(name=f'fitted_{g[:-4]}_s{s}', cost='progress', gates=g, model='fitted', seed=s) for g in LISTS for s in S])
    return E


OPT = dict(M='--M', K='--K', lambda_='--lambda', sigma='--sigma', mu='--mu', ref_amax='--ref-amax', model='--model',
           move_gate='--move-gate', move_at='--move-at')


def race_cmd(script, run, gates_path, prefix, tag, extra):
    cmd = [sys.executable, script, '--gates', gates_path, '--cost', run.get('cost', 'progress'),
           '--out', prefix, '--tag', tag]
    if run.get('seed') is not None:
        cmd += ['--seed', str(run['seed'])]
    for k, flag in OPT.items():
        if k in run:
            cmd += [flag, str(run[k])]
    if 'move_offset' in run:
        cmd += ['--move-offset'] + [str(x) for x in run['move_offset']]
    return cmd + extra


def gates_path(data, name, offline):
    path = os.path.join(data, name)
    return path if (os.path.exists(path) or not offline) else name   # offline: built-in lists


def invalid(js):
    """A race that did not really run: almost no log (e.g. the clock of the simulation was not
    received yet when it started: race times of 1000-2000 s in the first run on the PC)."""
    if js.get('cost') == 'watch':
        return False
    rows = js.get('log_rows')
    return (rows is not None and rows < 5) or js.get('v_max') is None or (js.get('lap_time') or 0) > 300


def summary_line(js):
    if invalid(js):
        return 'NO VÁLIDA (la carrera no llegó a correr: repítela con --redo-invalid)'
    state = 'OK' if js['ok'] else 'FALLO'
    line = (f"{state} vuelta {js['lap_time_exit']} s, puertas {js['gates_ok']}/{js['n_gates']}, "
            f"fuera {js['misses']}, error {js['gate_err_mean']}/{js['gate_err_max']} m")
    if js.get('cost') != 'watch':
        line += f", {js['compute_ms_median']} ms"
    if (js.get('overrun_frac') or 0) > 0.05:
        line += f" (¡ciclo de 50 ms superado en el {100 * js['overrun_frac']:.0f} %!)"
    return line


def p3_script(args, gates):
    """Copy of the lab 3 node with its gates file set to `gates`: the node has the path written in
    main() (path = '.../gates_2.txt') and no option to change it. The installed copy is not touched."""
    with open(args.p3_file) as f:
        src = f.read()
    target = os.path.join(args.data, gates)
    new, n = re.subn(r"^([ \t]*)path[ \t]*=[ \t]*(['\"])[^'\"\n]*\.txt\2",
                     lambda m: f'{m.group(1)}path = {target!r}', src, flags=re.M)
    if n != 1:
        sys.exit(f"{args.p3_file}: tiene {n} líneas «path = '....txt'» sin comentar y debe tener una")
    out = os.path.join(tempfile.gettempdir(), f'p3_{gates[:-4]}.py')
    with open(out, 'w') as f:
        f.write(new)
    return out


def p3_command(args, gates):
    if args.p3_cmd:
        return shlex.split(args.p3_cmd.format(gates=gates))
    return [sys.executable, p3_script(args, gates)] + (['--vel-control'] if args.p3_mode == 'velocity' else [])


def stop(proc, steps=((signal.SIGINT, 10), (signal.SIGKILL, 5)), group=False):
    for sig, wait in steps:
        if proc.poll() is None:
            try:
                if group:
                    os.killpg(proc.pid, sig)
                else:
                    proc.send_signal(sig)
                proc.wait(timeout=wait)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                pass


def run_p3(args, run, prefix, tag, log):
    """Lab 3 node flying one lap while this package's node times it in watch mode. Before, the drone
    is taken to (0, 0, 1) in position mode, as before every MPPI race."""
    node = os.path.join(HERE, 'drone_race_mppi.py')
    gates = os.path.join(args.data, run['gates'])
    cmd = p3_command(args, run['gates'])
    log.write(f'# E2: lab 3 in {args.p3_mode} mode on {run["gates"]}: {" ".join(cmd)}\n'); log.flush()
    try:
        subprocess.run([sys.executable, node, '--only-start', '--gates', gates], stdout=log,
                       stderr=subprocess.STDOUT, timeout=90)
    except subprocess.TimeoutExpired:
        log.write('# the drone did not reach (0, 0, 1) in 90 s\n'); log.flush()
    watch = subprocess.Popen([sys.executable, node, '--cost', 'watch', '--gates', gates, '--out', prefix,
                              '--tag', tag, '--timeout', '90'], stdout=log, stderr=subprocess.STDOUT)
    time.sleep(3.0)
    env = dict(os.environ)   # fallback if the workspace is not sourced: the package from its sources
    env['PYTHONPATH'] = os.pathsep.join(x for x in (env.get('PYTHONPATH'), os.path.dirname(args.data)) if x)
    p3 = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True, env=env)
    t0, p3_end = time.time(), None
    while watch.poll() is None:
        time.sleep(0.5)
        if p3_end is None and p3.poll() is not None:
            p3_end = time.time()
            log.write(f'# the lab 3 node exited with code {p3.returncode}\n'); log.flush()
        if (p3_end is not None and time.time() - p3_end > 15) or time.time() - t0 > args.run_timeout:
            print('la práctica 3 se cerró antes de acabar; ' if p3_end else 'se pasó de tiempo; ', end='')
            stop(watch, ((signal.SIGINT, 5), (signal.SIGKILL, 5)))
            break
    stop(p3, group=True)


def main():
    ap = argparse.ArgumentParser(description='Experiments of the MPPI drone race')
    ap.add_argument('--exp', nargs='+', default=None, help='E1 E2 E3 E4 E6 E7 E8 E9 (default: all)')
    ap.add_argument('--seeds', type=int, default=3, help='repetitions of every configuration (E2, E4, E6, E7 use 2)')
    ap.add_argument('--offline', action='store_true', help='offline simulator instead of Gazebo (E2 is skipped)')
    ap.add_argument('--results', default=None, help='output folder (default results/ or results_offline/)')
    ap.add_argument('--data', default=DATA, help='folder with gates.txt and gates_2.txt')
    ap.add_argument('--force', action='store_true', help='repeat races already saved')
    ap.add_argument('--redo-invalid', action='store_true',
                    help='repeat saved races that did not really run (almost empty log)')
    ap.add_argument('--dry-run', action='store_true', help='only list the races')
    ap.add_argument('--pause', type=float, default=3.0, help='seconds between races')
    ap.add_argument('--run-timeout', type=float, default=300.0, help='wall-clock limit per race (s)')
    ap.add_argument('--p3-mode', choices=('velocity', 'position'), default='velocity',
                    help='E2: control mode of the lab 3 node (velocity = --vel-control)')
    ap.add_argument('--p3-file', default=P3_FILE, help='E2: lab 3 node (practica3/drone_race.py of this folder)')
    ap.add_argument('--p3-cmd', default=None,
                    help='E2: launch the lab 3 node with this command instead; {gates} = file name')
    ap.add_argument('--extra', default='', help='extra options for every race, e.g. "--margin 0.3"')
    args = ap.parse_args()

    E = experiments(args.seeds, args.p3_mode)
    if 'E2' in [e.upper() for e in (args.exp or ['E2'])] and not args.offline and not args.p3_cmd \
            and not os.path.exists(args.p3_file):
        sys.exit(f'No encuentro el nodo de la práctica 3 en {args.p3_file} (cámbialo con --p3-file)')
    names = [e.upper() for e in args.exp] if args.exp else list(E)
    if args.offline:
        names = [n for n in names if n != 'E2']
    unknown = [n for n in names if n not in E]
    if unknown:
        sys.exit(f'Unknown experiments: {unknown}. Available: {list(E)}')
    results = args.results or os.path.join(HERE, 'results_offline' if args.offline else 'results')
    script = os.path.join(HERE, 'sim_offline.py' if args.offline else 'drone_race_mppi.py')
    extra = shlex.split(args.extra) + (['--quiet'] if args.offline else [])

    todo = []
    for n in names:
        for run in E[n][1]:
            prefix = os.path.join(results, n, run['name'])
            redo = args.force or not os.path.exists(prefix + '.json')
            if not redo and args.redo_invalid:
                with open(prefix + '.json') as f:
                    redo = invalid(json.load(f))
            if redo:
                todo.append((n, run, prefix))
    total = sum(len(E[n][1]) for n in names)
    print(f'{len(todo)} carreras por hacer de {total} ({", ".join(names)}), resultados en {results}')
    if args.dry_run:
        for n, run, prefix in todo:
            if run.get('p3'):
                print(f'{n} {run["name"]}: a (0, 0, 1), watch + {" ".join(p3_command(args, run["gates"]))}')
            else:
                cmd = race_cmd(script, run, gates_path(args.data, run['gates'], args.offline), prefix,
                               f'{n}/{run["name"]}', extra)
                print(f'{n} {run["name"]}: ' + ' '.join(shlex.quote(c) for c in cmd[1:]))
        return

    failures_in_a_row, t_start = 0, time.time()
    for i, (n, run, prefix) in enumerate(todo, 1):
        os.makedirs(os.path.dirname(prefix), exist_ok=True)
        tag = f'{n}/{run["name"]}'
        print(f'[{i}/{len(todo)}] {tag} ... ', end='', flush=True)
        with open(prefix + '.log', 'w') as log:
            if run.get('p3'):
                run_p3(args, run, prefix, tag, log)
            else:
                cmd = race_cmd(script, run, gates_path(args.data, run['gates'], args.offline), prefix, tag, extra)
                try:
                    subprocess.run(cmd, stdout=log, stderr=subprocess.STDOUT, timeout=args.run_timeout)
                except subprocess.TimeoutExpired:
                    print('se pasó de tiempo; ', end='')
        if os.path.exists(prefix + '.json'):
            with open(prefix + '.json') as f:
                print(summary_line(json.load(f)))
            failures_in_a_row = 0
        else:
            print(f'sin resultado (mira {prefix}.log)')
            failures_in_a_row += 1
            if failures_in_a_row >= 3 and not args.offline:
                sys.exit('\nTres carreras seguidas sin resultado: ¿se ha caído la simulación? Reiníciala y '
                         'vuelve a lanzar el mismo comando; las carreras guardadas no se repiten.')
        if not args.offline:
            time.sleep(args.pause)
    print(f'Hecho en {(time.time() - t_start) / 60:.1f} min. Ahora: python3 analyze.py {results}')


if __name__ == '__main__':
    main()
