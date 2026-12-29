#!/usr/bin/env python3
"""Tables and figures of the experiments, from the .json/.csv of run_experiments.py.

  python3 analyze.py results            # or results_offline
Writes, inside that folder:
  resumen.md               one table per experiment (to copy into the report / slides)
  todas_las_carreras.csv   one row per race
  fig_*.png                figures (if matplotlib is installed: pip3 install matplotlib)
"""
import csv, glob, json, os, re, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mppi_core.gates import GATES           # noqa: E402
from comparacion.reference import Reference # noqa: E402
from mppi_core.track import Track           # noqa: E402

NAMES = {'progress': 'Progreso de puerta', 'tracking': 'Seguimiento', 'contour': 'Contorno', '3j': 'Los tres sumados',
         'watch': 'Práctica 3'}
# categorical slots in fixed order: the colour follows the method in every figure
COLORS = {'progress': '#257de0', 'tracking': '#f47230', 'contour': '#00b894', 'watch': '#f2a600'}
INK, INK2, GRID, AXIS = '#191919', '#666666', '#e7e7e7', '#c2c2c2'
TITLES = {
    'E1': 'E1 · Los tres costes en el mismo MPPI (E5: las dos listas con los mismos parámetros)',
    'E2': 'E2 · Frente a la solución de la práctica 3',
    'E3': 'E3 · Número de muestras (progreso de puerta, gates.txt)',
    'E4': 'E4 · Parámetros del MPPI, uno cada vez (progreso de puerta, gates.txt)',
    'E6': 'E6 · Puerta 2 desplazada 1 m durante el vuelo, sin replanificar (gates.txt)',
    'E7': 'E7 · Agresividad de los métodos con referencia (gates.txt)',
    'E8': 'E8 · Los tres costes sumados en un MPPI (M = 512)',
    'E9': 'E9 · El modelo del dron en el MPPI (progreso de puerta)',
}


# ----------------------------------------------------------------------------- loading
MAX_OVERRUN = 0.5      # runs whose MPPI missed the control cycle in more than half of the iterations, so
                       # the loop did not run at its rate (except where the computation is the variable of
                       # the experiment: E3, K in E4). Contour sits near the cycle on a slow PC (10-30 %):
                       # that is the cost of the method and stays in, with its percentage in the table.


def overrun_of(js):
    """Fraction of MPPI iterations longer than the control cycle (from the summary, or from the
    'ms' column of the log for runs saved before that field existed)."""
    if js.get('cost') == 'watch':
        return 0.0
    if js.get('overrun_frac') is not None:
        return js['overrun_frac']
    period = 1000.0 / (js.get('rate') or 20.0)
    if os.path.exists(js['csv']):
        d = np.genfromtxt(js['csv'], delimiter=',', names=True)
        if d.size > 1:
            return float(np.mean(d['ms'] > period))
    return 0.0


def why_excluded(js):
    if js.get('cost') != 'watch':
        rows = js.get('log_rows')
        if (rows is not None and rows < 5) or js.get('v_max') is None or (js.get('lap_time') or 0) > 300:
            return 'no llegó a correr (reloj de la simulación aún sin recibir): repetir con --redo-invalid'
    # In E3 (samples) and in the horizon runs of E4 the computation is what is being varied, so
    # missing the cycle there is a result, not a reason to drop the race.
    studied = js['exp'] == 'E3' or (js['exp'] == 'E4' and js['config'].startswith('K'))
    if js['overrun'] > MAX_OVERRUN and not studied:
        return (f"el MPPI superó el ciclo de {1000.0 / (js.get('rate') or 20.0):.0f} ms en el "
                f"{100 * js['overrun']:.0f} % de las iteraciones: el control no fue a {js.get('rate') or 20:g} Hz")
    return None


def load(folder):
    """Valid runs and excluded runs (with the reason) of the experiment folders E1...E7."""
    runs, excluded = [], []
    for path in sorted(glob.glob(os.path.join(folder, '*', '*.json'))):
        exp = os.path.basename(os.path.dirname(path))
        if exp not in TITLES:              # e.g. results/prueba
            continue
        with open(path) as f:
            js = json.load(f)
        js['exp'] = exp
        js['run'] = os.path.splitext(os.path.basename(path))[0]
        js['config'] = re.sub(r'_(s|r)\d+$', '', js['run'])
        js['csv'] = path[:-5] + '.csv'
        js['overrun'] = overrun_of(js)
        if js.get('dev_mean') is None:
            js['dev_mean'] = deviation(js)
        reason = why_excluded(js)
        if reason:
            js['reason'] = reason
            excluded.append(js)
        else:
            runs.append(js)
    return runs, excluded


def gates_of(js):
    if js.get('gates'):
        return js['gates']
    return GATES.get(js.get('gates_file'), None)


def log_of(js):
    if not os.path.exists(js['csv']):
        return None
    d = np.genfromtxt(js['csv'], delimiter=',', names=True)
    return d if d.size > 1 else None


REFERENCES = {}        # computed once per circuit and limits


def deviation(js):
    """Mean distance from the path flown to the minimum-snap reference of the same circuit. Tracking and
    contour save it during the race. Gate progress and lab 3 fly without that reference, so it is
    computed here, from the log."""
    gates, d = gates_of(js), log_of(js)
    if not gates or d is None:
        return None
    key = (tuple(tuple(g) for g in gates), js.get('ref_vmax') or 3.0, js.get('ref_amax') or 1.5)
    if key not in REFERENCES:
        REFERENCES[key] = Reference(Track(gates), v_max=key[1], a_max=key[2])
    ref, i_theta, dist = REFERENCES[key], 0, []
    for p in np.column_stack([d['x'], d['y'], d['z']]):
        i_theta, e = ref.project(p, i_theta, back=40, ahead=120)
        dist.append(e)
    return round(float(np.mean(dist)), 3)


def lap(js):
    return js['lap_time_exit'] if js['ok'] else None


def stats(values):
    v = np.array([x for x in values if x is not None], float)
    v = v[np.isfinite(v)] if len(v) else v
    if not len(v):
        return None
    return v.mean(), v.min(), v.max()


def num(values, fn=np.mean):
    v = [x for x in values if x is not None]
    return float(fn(v)) if v else None


def fmt_range(s, nd=2):
    if s is None:
        return '—'
    m, lo, hi = s
    return f'{m:.{nd}f}' if abs(hi - lo) < 10 ** -nd else f'{m:.{nd}f} [{lo:.{nd}f}–{hi:.{nd}f}]'


def config_label(js):
    exp, cfg, cost = js['exp'], js['config'], js.get('cost')
    lists = js.get('gates_file', '')
    if exp == 'E1':
        return f"{NAMES[cost]} · {lists}"
    if exp == 'E2':
        mode = 'velocidad' if cfg.startswith('p3v') else 'posición'
        return f"{NAMES['watch']}, modo {mode} · {lists}"
    if exp == 'E3':
        return f"M = {js['samples']}"
    if exp == 'E4':
        if cfg == 'default':
            src = 'E3 con M = 1024' if js.get('src_exp') == 'E3' else 'E1'
            return f"λ = {js['lam']}, σ = {js['sigma']}, K = {js['horizon']} (por defecto: las carreras de {src})"
        m = re.match(r'(lam|sigma|K)(.*)', cfg)
        sym = {'lam': 'λ', 'sigma': 'σ', 'K': 'K'}[m.group(1)]
        return f'{sym} = {m.group(2)}'
    if exp == 'E6':
        return NAMES[cost]
    if exp == 'E7':
        if cost == 'tracking':
            return f"Seguimiento, a_ref = {js['ref_amax']} m/s²"
        return f"Contorno, μ = {cfg.split('wprog')[1]}"
    if exp == 'E8':
        return f"{NAMES[cost]} · {lists}" + (f", puerta {js['move_gate']} desplazada" if js.get('move_gate') else '')
    if exp == 'E9':
        return ('Ecuación 2 con su controlador (las carreras de E1)' if cfg.startswith('controller') else
                'El primero, ajustado a los registros') + f' · {lists}'
    return cfg


# ----------------------------------------------------------------------------- tables
def sort_key(row):
    exp, cfg = row['exp'], row['config']
    num = re.findall(r'[0-9.]+', cfg.split('_')[0] if exp != 'E7' else cfg)
    val = float(num[-1].rstrip('.')) if num else 0.0
    cost = next((i for i, c in enumerate(NAMES) if cfg.startswith(c)), 9)
    if exp in ('E1', 'E8', 'E9'):
        return (row['label'].split('·')[-1], cost, cfg)
    if exp == 'E4':
        group = next((i for i, p in enumerate(('default', 'lam', 'sigma', 'K')) if cfg.startswith(p)), 9)
        return (group, val)
    if exp in ('E6', 'E7'):
        return (cost, val)
    return (val,)


def table(runs):
    rows = []
    groups = {}
    for js in runs:
        groups.setdefault((js['exp'], js['config']), []).append(js)
    for (exp, cfg), rs in groups.items():
        ok = [r for r in rs if r['ok']]
        rows.append(dict(
            exp=exp, config=cfg, label=config_label(rs[0]), n=len(rs), ok=len(ok),
            lap=stats([lap(r) for r in rs]), race=stats([r['lap_time'] if r['ok'] else None for r in rs]),
            gerr=stats([r['gate_err_mean'] for r in rs]), gmax=num([r['gate_err_max'] for r in rs], np.max),
            misses=sum(r['misses'] or 0 for r in rs), ms=stats([r['compute_ms_median'] for r in rs]),
            p95=num([r['compute_ms_p95'] for r in rs], np.max) if rs[0]['cost'] != 'watch' else None,
            over=num([r['overrun'] for r in rs], np.max) if rs[0]['cost'] != 'watch' else None,
            dev=stats([r['dev_mean'] for r in rs]), vmax=stats([r['v_max'] for r in rs])))
    return rows


def default_runs(runs):
    """Runs with the default MPPI (progress, gates.txt, M=1024, lambda 0.5, sigma 1.2, and K=20, or 30 in the races of
    December): those of E3 with M=1024, or else those of E1."""
    e3 = [r for r in runs if r['exp'] == 'E3' and r.get('samples') == 1024]
    if e3:
        return e3
    return [r for r in runs if r['exp'] == 'E1' and r['cost'] == 'progress' and r.get('gates_file') == 'gates.txt']


def write_tables(runs, folder, excluded=()):
    # races of other experiments that are repeated in the tables of E4 and E9, to compare with them
    base = []
    if any(js['exp'] == 'E4' for js in runs):
        base += [dict(js, exp='E4', config='default', src_exp=js['exp']) for js in default_runs(runs)]
    if any(js['exp'] == 'E9' for js in runs):
        base += [dict(js, exp='E9', config='controller_' + js['gates_file'][:-4]) for js in runs
                 if js['exp'] == 'E1' and js['cost'] == 'progress']
    rows = table(runs + base)
    order = {e: i for i, e in enumerate(TITLES)}
    rows.sort(key=lambda r: (order.get(r['exp'], 99), sort_key(r)))
    lines = ['# Resultados de los experimentos', '',
             'Vuelta: desde que el dron sale de la esfera de 0,3 m del punto de despegue hasta que vuelve '
             'a ella tras la última puerta; media de las carreras con éxito y [mín–máx]. Éxito: todas las '
             'puertas por dentro del hueco, en orden, y llegada. Error en puertas: distancia del punto de '
             'cruce al centro (media de las medias / máximo). Desviación: distancia media a la referencia '
             'de mínimo snap. Cálculo: ms por iteración del MPPI (mediana / p95 máximo). Ciclo superado: '
             'el peor porcentaje de iteraciones más largas que el ciclo de control.', '']
    for exp in [e for e in TITLES if any(r['exp'] == e for r in rows)]:
        lines += [f'## {TITLES[exp]}', '',
                  '| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | '
                  'Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |',
                  '|---|---|---|---|---|---|---|---|---|']
        for r in [r for r in rows if r['exp'] == exp]:
            calc = '—' if r['p95'] is None or r['ms'] is None else f"{r['ms'][0]:.1f} / {r['p95']:.1f}"
            gerr = '—' if r['gerr'] is None else f"{r['gerr'][0]:.2f} / {r['gmax']:.2f}"
            over = '—' if r['over'] is None else f"{100 * r['over']:.0f} %"
            lines.append(f"| {r['label']} | {r['ok']}/{r['n']} | {fmt_range(r['lap'])} | {gerr} | "
                         f"{r['misses']} | {fmt_range(r['dev'])} | {fmt_range(r['vmax'])} | {calc} | {over} |")
        lines.append('')
    if excluded:
        lines += ['## Carreras que no cuentan', '',
                  f'No entran en las tablas ni en las figuras. Ciclo superado: iteraciones del MPPI más largas '
                  f'que el ciclo de control; por encima del {100 * MAX_OVERRUN:.0f} % la carrera no prueba el '
                  f'método tal como está diseñado.', '',
                  '| Carrera | Motivo |', '|---|---|']
        lines += [f"| {js['exp']}/{js['run']} | {js['reason']} |" for js in excluded]
        lines.append('')
    with open(os.path.join(folder, 'resumen.md'), 'w') as f:
        f.write('\n'.join(lines))
    keys = ['exp', 'run', 'config', 'cost', 'gates_file', 'seed', 'samples', 'horizon', 'lam', 'sigma',
            'ref_amax', 'move_gate', 'ok', 'arrived', 'lap_time_exit', 'lap_time', 'gates_ok', 'n_gates',
            'misses', 'gate_err_mean', 'gate_err_max', 'v_max', 'v_mean', 'dev_mean', 'terr_mean',
            'compute_ms_median', 'compute_ms_p95', 'overrun', 'simulator', 'reason']
    with open(os.path.join(folder, 'todas_las_carreras.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(keys)
        for js in list(runs) + list(excluded):
            w.writerow([js.get(k) for k in keys])
    return rows


# ----------------------------------------------------------------------------- figures
def setup_mpl():
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return None
    plt.rcParams.update({
        'font.size': 9, 'axes.titlesize': 10, 'axes.labelsize': 9, 'axes.edgecolor': AXIS,
        'axes.labelcolor': INK2, 'axes.titlecolor': INK, 'xtick.color': INK2, 'ytick.color': INK2,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8, 'axes.axisbelow': True,
        'axes.spines.top': False, 'axes.spines.right': False, 'legend.frameon': False,
        'legend.labelcolor': INK, 'figure.dpi': 150, 'savefig.dpi': 200, 'savefig.bbox': 'tight',
        'lines.solid_capstyle': 'round', 'lines.solid_joinstyle': 'round'})
    return plt


def draw_gates(ax, gates, moved=None):
    """Gates seen from above: the 1.5 m opening as a thick bar, numbered at its upper end. Gates
    that share x-y (one above the other) get one label. With moved=(i, offset): gate i in grey
    where it was and in black where it is now, each labelled at the end away from the other."""
    track = Track(gates)
    labels = {}

    def ends(p_gate, lateral):
        return p_gate - track.half * lateral, p_gate + track.half * lateral

    def upper(a, b):
        return max((a, b), key=lambda q: (round(q[1], 3), q[0]))

    p_new = None if moved is None else track.p_gate[moved[0]] + np.array(moved[1])
    for i, (p_gate, lateral) in enumerate(zip(track.p_gate, track.lateral)):
        a, b = ends(p_gate, lateral)
        is_old = moved is not None and i == moved[0]
        ax.plot([a[0], b[0]], [a[1], b[1]], color=AXIS if is_old else INK, lw=3.2, solid_capstyle='butt', zorder=4)
        if is_old:
            far = max((a, b), key=lambda q: np.linalg.norm(q[:2] - p_new[:2]))
            labels[('old',)] = [far, [f'{i + 1} (antes)'], (5, -10)]
            continue
        key = (round(float(p_gate[0]), 1), round(float(p_gate[1]), 1))
        labels.setdefault(key, [upper(a, b), [], (5, 3)])[1].append(str(i + 1))
    if moved is not None:
        i = moved[0]
        a, b = ends(p_new, track.lateral[i])
        ax.plot([a[0], b[0]], [a[1], b[1]], color=INK, lw=3.2, solid_capstyle='butt', zorder=4)
        far = max((a, b), key=lambda q: np.linalg.norm(q[:2] - track.p_gate[i][:2]))
        labels[('new',)] = [far, [f'{i + 1} (nueva)'], (5, 3)]
    for b, names, off in labels.values():
        ax.annotate(', '.join(names), b[:2], xytext=off, textcoords='offset points', color=INK, fontsize=8, zorder=5)
    ax.plot([0], [0], marker='o', ms=6, color=INK, mec='white', mew=1.5, zorder=6)
    ax.annotate('salida y llegada', (0, 0), xytext=(-7, -3), textcoords='offset points', ha='right', va='top',
                color=INK2, fontsize=7.5)


def describe_offset(off):
    axes = [f"{abs(v):g} m en {'xyz'[k]}" for k, v in enumerate(off) if abs(v) > 1e-9]
    return ' y '.join(axes) if axes else '0 m'


def top_view(ax, runs, gates, title, moved=None, ref_params=(3.0, 1.5)):
    ref = Reference(Track(gates), v_max=ref_params[0], a_max=ref_params[1])
    ax.plot(ref.P_arc[:, 0], ref.P_arc[:, 1], color=INK2, lw=1.2, ls=(0, (6, 4)), label='Referencia (mínimo snap)', zorder=2)
    for js in runs:
        d = log_of(js)
        if d is None:
            continue
        cost = js['cost']
        lbl = NAMES[cost] + ('' if js['ok'] else ' (falla)')
        ax.plot(d['x'], d['y'], color=COLORS[cost], lw=1.6, label=lbl, zorder=3)
        for kind, g, t, err in js['events']:
            if kind == 'miss':
                k = int(np.argmin(np.abs(d['t'] - t)))
                ax.plot(d['x'][k], d['y'][k], marker='X', ms=9, color=COLORS[cost], mec='white', mew=1.2, zorder=6)
    draw_gates(ax, gates, moved)
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_xlabel('x (m)'); ax.set_ylabel('y (m)')
    ax.set_title(title, loc='left')


def first_seed(runs):
    out = {}
    for js in sorted(runs, key=lambda r: r['run']):
        out.setdefault((js['cost'], js['gates_file'], js['config']), js)
    return list(out.values())


def fig_e1(plt, runs, folder):
    e1 = [r for r in runs if r['exp'] == 'E1']
    if not e1:
        return []
    files = []
    lists = sorted({r['gates_file'] for r in e1})
    fig, axes = plt.subplots(1, len(lists), figsize=(5.2 * len(lists), 4.8))
    axes = np.atleast_1d(axes)
    for ax, g in zip(axes, lists):
        sel = [r for r in first_seed(e1) if r['gates_file'] == g]
        sel.sort(key=lambda r: list(NAMES).index(r['cost']))
        top_view(ax, sel, gates_of(sel[0]), f'{g}: una carrera de cada coste, vista desde arriba',
                 ref_params=(sel[0].get('ref_vmax', 3.0), sel[0].get('ref_amax', 1.5)))
    axes[0].legend(loc='upper left', bbox_to_anchor=(0, -0.13), ncol=4, fontsize=8)
    fig.savefig(os.path.join(folder, 'fig_E1_trayectorias.png')); plt.close(fig)
    files.append('fig_E1_trayectorias.png')

    # lap times: grouped columns, mean with min-max whiskers
    costs = [c for c in NAMES if c != 'watch' and any(r['cost'] == c for r in e1)]
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    width = 0.24
    for j, c in enumerate(costs):
        xs, ys, lo, hi = [], [], [], []
        for i, g in enumerate(lists):
            s = stats([lap(r) for r in e1 if r['cost'] == c and r['gates_file'] == g])
            if s:
                xs.append(i + (j - (len(costs) - 1) / 2) * (width + 0.02)); ys.append(s[0])
                lo.append(s[0] - s[1]); hi.append(s[2] - s[0])
        ax.bar(xs, ys, width=width, color=COLORS[c], label=NAMES[c], zorder=2)
        ax.errorbar(xs, ys, yerr=[lo, hi], fmt='none', ecolor=INK2, elinewidth=1, capsize=3, zorder=3)
        for x, y, h in zip(xs, ys, hi):
            ax.annotate(f'{y:.1f}', (x, y + h), xytext=(0, 3), textcoords='offset points', ha='center',
                        color=INK, fontsize=8)
    ax.set_xticks(range(len(lists))); ax.set_xticklabels(lists)
    ax.set_ylabel('Tiempo de vuelta (s)')
    ax.grid(axis='x', visible=False)
    ax.set_title('Tiempo de vuelta (media y rango de las semillas, solo carreras con éxito)', loc='left')
    ax.legend(loc='upper left', ncol=3, fontsize=8)
    ax.set_ylim(0, ax.get_ylim()[1] * 1.15)
    fig.savefig(os.path.join(folder, 'fig_E1_tiempos.png')); plt.close(fig)
    files.append('fig_E1_tiempos.png')

    # speed profile of one race per cost
    g = lists[0]
    sel = [r for r in first_seed(e1) if r['gates_file'] == g]
    sel.sort(key=lambda r: list(NAMES).index(r['cost']))
    fig, ax = plt.subplots(figsize=(6.4, 3.0))
    for js in sel:
        d = log_of(js)
        if d is None:
            continue
        sp = np.sqrt(d['vx'] ** 2 + d['vy'] ** 2 + d['vz'] ** 2)
        ax.plot(d['t'], sp, color=COLORS[js['cost']], lw=1.6, label=NAMES[js['cost']])
        gt = [e[2] for e in js['events'] if e[0] == 'gate']
        ax.plot(gt, np.interp(gt, d['t'], sp), 'o', ms=5, color=COLORS[js['cost']], mec='white', mew=1.2)
    ax.set_xlabel('Tiempo de carrera (s)'); ax.set_ylabel('Velocidad (m/s)')
    ax.set_title(f'{g}: velocidad de una carrera de cada coste (puntos: cruce de cada puerta)', loc='left')
    ax.legend(loc='upper left', bbox_to_anchor=(0, -0.2), ncol=3, fontsize=8)
    fig.savefig(os.path.join(folder, 'fig_E1_velocidad.png')); plt.close(fig)
    files.append('fig_E1_velocidad.png')
    return files


def fig_e2(plt, runs, folder):
    """Lab 3 node (velocity mode, and position mode if it was run) against the MPPI."""
    e2 = [r for r in runs if r['exp'] == 'E2']
    if not e2:
        return []
    e1 = [r for r in runs if r['exp'] == 'E1' and r['cost'] == 'progress']
    groups = [(label, color, [r for r in e2 if r['config'].split('_')[0] == key])
              for key, label, color in (('p3v', 'Práctica 3, modo velocidad', COLORS['watch']),
                                        ('p3', 'Práctica 3, modo posición', '#f7d48a'))]
    groups = [g for g in groups if g[2]] + [('MPPI, progreso de puerta', COLORS['progress'], e1)]
    lists = sorted({r['gates_file'] for r in e2})
    fig, ax = plt.subplots(figsize=(5.6, 3.2))
    width = 0.8 / len(groups)
    for j, (label, color, src) in enumerate(groups):
        off = (j - (len(groups) - 1) / 2) * width
        xs, ys, lo, hi = [], [], [], []
        for i, g in enumerate(lists):
            s = stats([lap(r) for r in src if r['gates_file'] == g])
            if s:
                xs.append(i + off); ys.append(s[0]); lo.append(s[0] - s[1]); hi.append(s[2] - s[0])
            else:
                n = sum(1 for r in src if r['gates_file'] == g)
                if n:
                    ax.text(i + off, 0.4, f'sin éxito\n(0/{n})', ha='center', va='bottom', color=INK2, fontsize=7)
        ax.bar(xs, ys, width=width * 0.92, color=color, label=label, zorder=2)
        ax.errorbar(xs, ys, yerr=[lo, hi], fmt='none', ecolor=INK2, elinewidth=1, capsize=3, zorder=3)
        for x, y, h in zip(xs, ys, hi):
            ax.annotate(f'{y:.1f}', (x, y + h), xytext=(0, 3), textcoords='offset points', ha='center', color=INK, fontsize=8)
    ax.set_xticks(range(len(lists))); ax.set_xticklabels(lists)
    ax.set_ylabel('Tiempo de vuelta (s)'); ax.grid(axis='x', visible=False)
    ax.set_title('Práctica 3 frente a MPPI sin referencia', loc='left')
    ax.legend(loc='upper left', fontsize=7); ax.set_ylim(0, ax.get_ylim()[1] * 1.3)
    fig.savefig(os.path.join(folder, 'fig_E2_practica3.png')); plt.close(fig)
    return ['fig_E2_practica3.png']


def fig_e3(plt, runs, folder):
    e3 = [r for r in runs if r['exp'] == 'E3']
    if not e3:
        return []
    Ms = sorted({r['samples'] for r in e3})
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(9.0, 3.2))
    c = COLORS['progress']
    lt = [stats([lap(r) for r in e3 if r['samples'] == m]) for m in Ms]
    xs = [m for m, s in zip(Ms, lt) if s]
    a1.errorbar(xs, [s[0] for s in lt if s], yerr=[[s[0] - s[1] for s in lt if s], [s[2] - s[0] for s in lt if s]],
                color=c, lw=1.6, marker='o', ms=5, mec='white', mew=1.2, ecolor=INK2, elinewidth=1, capsize=3)
    ok = [f"{sum(r['ok'] for r in e3 if r['samples'] == m)}/{sum(1 for r in e3 if r['samples'] == m)}" for m in Ms]
    for m, s, o in zip(Ms, lt, ok):
        if s and o.split('/')[0] != o.split('/')[1]:
            a1.annotate(f'éxito {o}', (m, s[2]), xytext=(0, 5), textcoords='offset points', ha='center', color=INK2, fontsize=7.5)
    a1.set_xscale('log', base=2); a1.set_xticks(Ms); a1.set_xticklabels([str(m) for m in Ms])
    a1.set_xlabel('Muestras M'); a1.set_ylabel('Tiempo de vuelta (s)')
    a1.set_ylim(0, max(s[2] for s in lt if s) * 1.15)       # from 0: differences of half a second are noise
    a1.set_title('Tiempo de vuelta', loc='left')
    med = [num([r['compute_ms_median'] for r in e3 if r['samples'] == m]) for m in Ms]
    p95 = [num([r['compute_ms_p95'] for r in e3 if r['samples'] == m], np.max) for m in Ms]
    keep = [i for i in range(len(Ms)) if med[i] is not None and p95[i] is not None]
    Ms, med, p95 = [Ms[i] for i in keep], [med[i] for i in keep], [p95[i] for i in keep]
    a2.vlines(Ms, med, p95, color=c, lw=1.6)
    a2.plot(Ms, med, color=c, lw=1.6, marker='o', ms=5, mec='white', mew=1.2)
    a2.plot(Ms, p95, ls='none', marker='_', ms=10, mew=1.6, color=c)
    budget = 1000.0 / (e3[0].get('rate') or 20.0)
    a2.axhline(budget, color=INK2, lw=1.2, ls=(0, (6, 4)))
    a2.annotate(f'ciclo de {budget:.0f} ms', (Ms[0], budget), xytext=(2, 4), textcoords='offset points', color=INK2, fontsize=8)
    a2.set_xscale('log', base=2); a2.set_xticks(Ms); a2.set_xticklabels([str(m) for m in Ms])
    a2.set_xlabel('Muestras M'); a2.set_ylabel('ms por iteración')
    a2.set_title('Cálculo por iteración (punto: mediana; raya: p95)', loc='left')
    a2.set_ylim(0, max(budget, max(p95)) * 1.15)
    fig.savefig(os.path.join(folder, 'fig_E3_muestras.png')); plt.close(fig)
    return ['fig_E3_muestras.png']


def fig_e4(plt, runs, folder):
    e4 = [r for r in runs if r['exp'] == 'E4']
    if not e4:
        return []
    base = default_runs(runs)
    fig, axes = plt.subplots(1, 3, figsize=(10.0, 3.0), sharey=True)
    for ax, (key, sym, default) in zip(axes, (('lam', 'λ (temperatura)', 0.5), ('sigma', 'σ (m/s)', 1.2),
                                              ('horizon', 'K (pasos de 0,05 s)', base[0]['horizon'] if base else 20))):
        group = {}
        for r in e4:
            if r['config'].startswith({'lam': 'lam', 'sigma': 'sigma', 'horizon': 'K'}[key]):
                group.setdefault(r[key], []).append(r)
        if base:
            group.setdefault(default, []).extend(base)
        xs = sorted(group)
        st = [stats([lap(r) for r in group[x]]) for x in xs]
        px = [x for x, s in zip(xs, st) if s]
        ax.errorbar(px, [s[0] for s in st if s], yerr=[[s[0] - s[1] for s in st if s], [s[2] - s[0] for s in st if s]],
                    color=COLORS['progress'], lw=1.6, marker='o', ms=5, mec='white', mew=1.2, ecolor=INK2,
                    elinewidth=1, capsize=3)
        tr = ax.get_xaxis_transform()
        for x in xs:
            n_ok, n = sum(r['ok'] for r in group[x]), len(group[x])
            if n_ok < n:
                ax.text(x, 0.03, f'éxito {n_ok}/{n}', transform=tr, ha='center', color=INK2, fontsize=7.5)
        ax.axvline(default, color=INK2, lw=1.2, ls=(0, (6, 4)))
        ax.text(default, 0.97, ' por defecto', transform=tr, va='top', color=INK2, fontsize=7.5)
        ax.set_xlabel(sym)
    axes[0].set_ylabel('Tiempo de vuelta (s)')
    axes[0].set_title('Tiempo de vuelta al cambiar un parámetro (éxitos si no son todas)', loc='left')
    fig.savefig(os.path.join(folder, 'fig_E4_parametros.png')); plt.close(fig)
    return ['fig_E4_parametros.png']


def fig_e6(plt, runs, folder):
    e6 = [r for r in runs if r['exp'] == 'E6']
    if not e6:
        return []
    sel = first_seed(e6)
    sel.sort(key=lambda r: list(NAMES).index(r['cost']))
    js = sel[0]
    fig, ax = plt.subplots(figsize=(5.6, 5.0))
    top_view(ax, sel, gates_of(js), f"Puerta {js['move_gate']} desplazada {describe_offset(js['move_offset'])} en t = {js['move_at']:g} s",
             moved=(js['move_gate'] - 1, js['move_offset']), ref_params=(js.get('ref_vmax', 3.0), js.get('ref_amax', 1.5)))
    ax.legend(loc='upper left', bbox_to_anchor=(0, -0.12), ncol=2, fontsize=8)
    fig.savefig(os.path.join(folder, 'fig_E6_puerta_movida.png')); plt.close(fig)
    return ['fig_E6_puerta_movida.png']


def fig_e7(plt, runs, folder):
    e7 = [r for r in runs if r['exp'] == 'E7']
    if not e7:
        return []
    base = [r for r in runs if r['exp'] == 'E1' and r['gates_file'] == 'gates.txt' and r['cost'] in ('tracking', 'contour')]
    fig, ax = plt.subplots(figsize=(6.0, 3.6))
    for cost, key, fmt in (('tracking', 'ref_amax', 'a_ref {:g}'), ('contour', 'mu', 'μ {:g}')):
        group = {}
        for r in e7 + base:
            if r['cost'] != cost:
                continue
            k = r['ref_amax'] if cost == 'tracking' else (float(r['config'].split('wprog')[1]) if 'wprog' in r['config'] else 64.0)
            group.setdefault(k, []).append(r)
        xs = sorted(group)
        pts = []
        for k in xs:
            lt = stats([lap(r) for r in group[k]])
            ge = stats([r['gate_err_max'] for r in group[k]])
            if lt and ge:
                pts.append((lt[0], ge[2], k, sum(r['ok'] for r in group[k]), len(group[k])))
        if not pts:
            continue
        ax.plot([p[0] for p in pts], [p[1] for p in pts], color=COLORS[cost], lw=1.6, marker='o', ms=6,
                mec='white', mew=1.2, label=NAMES[cost])
        for p in pts:
            ax.annotate(fmt.format(p[2]) + ('' if p[3] == p[4] else f' ({p[3]}/{p[4]})'), (p[0], p[1]),
                        xytext=(5, 4), textcoords='offset points', color=INK, fontsize=7.5)
    ax.axhline(0.75, color=INK2, lw=1.2, ls=(0, (6, 4)))
    ax.annotate('borde del hueco, 0,75 m', (ax.get_xlim()[0], 0.75), xytext=(3, 4), textcoords='offset points', color=INK2, fontsize=8)
    ax.set_xlabel('Tiempo de vuelta (s)'); ax.set_ylabel('Peor error en una puerta (m)')
    ax.set_title('Más rápido a cambio de pasar más lejos del centro', loc='left')
    ax.legend(loc='lower left', fontsize=8)
    fig.savefig(os.path.join(folder, 'fig_E7_agresividad.png')); plt.close(fig)
    return ['fig_E7_agresividad.png']


def main():
    folder = sys.argv[1] if len(sys.argv) > 1 else 'results'
    runs, excluded = load(folder)
    if not runs:
        sys.exit(f'No results in {folder}/<experiment>/*.json')
    rows = write_tables(runs, folder, excluded)
    print(f'{len(runs)} carreras válidas, {len(rows)} configuraciones -> {folder}/resumen.md y todas_las_carreras.csv')
    if excluded:
        print(f'{len(excluded)} carreras no cuentan (lista al final de resumen.md):')
        for js in excluded:
            print(f"  {js['exp']}/{js['run']}: {js['reason']}")
    plt = setup_mpl()
    if plt is None:
        print('matplotlib no está instalado: sin figuras (pip3 install matplotlib)')
        return
    files = []
    for f in (fig_e1, fig_e2, fig_e3, fig_e4, fig_e6, fig_e7):
        try:
            files += f(plt, runs, folder)
        except Exception as e:          # one bad figure must not stop the rest
            print(f'{f.__name__}: {e}')
    print('Figuras: ' + ', '.join(files))


if __name__ == '__main__':
    main()
