"""Writes the table of each experiment."""
import numpy as np

from .experiments import EXPERIMENTS
from .results import values

INTRODUCTION = """# Results of the experiments

- **Complete:** laps with all the gates crossed inside the frame, in order, and back at the take-off point.
- **Lap time:** from leaving the take-off point to coming back to it. Mean of the complete laps [shortest–longest].
- **Distance to the centre:** from the point where the drone crosses each gate to its centre: mean / worst. The frame is at
  0.75 m.
- **Computing time:** of one iteration of the MPPI: median / 95 % of them are shorter. One cycle of the control has 50 ms.
"""


def mean_and_range(numbers):
    if not numbers:
        return '–'
    return f'{np.mean(numbers):.2f} [{min(numbers):.2f}–{max(numbers):.2f}]'


def row(config, races):
    complete = sum(race['complete'] for race in races)
    computing = '–'
    if values(races, 'ms_median') and max(values(races, 'ms_median')) > 0:                  # not in the races of lab 3
        computing = f"{np.mean(values(races, 'ms_median')):.0f} / {max(values(races, 'ms_p95')):.0f}"
    cells = [config['label'],
             f'{complete} of {len(races)}',
             mean_and_range(values(races, 'lap_time')),
             f"{np.mean(values(races, 'error_mean')):.2f} / {max(values(races, 'error_max')):.2f}",
             str(sum(race['missed'] for race in races)),
             f"{np.mean(values(races, 'speed_max')):.1f}",
             computing]
    return '| ' + ' | '.join(cells) + ' |'


def write_tables(flown, path):
    """One table per experiment, in Markdown."""
    lines = [INTRODUCTION]
    for experiment, rows in flown.items():
        title, _ = EXPERIMENTS[experiment]
        lines += [f'## {experiment}. {title}', '',
                  '| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |',
                  '|---|---|---|---|---|---|---|']
        lines += [row(config, races) for config, races in rows]
        lines.append('')
    with open(path, 'w') as file:
        file.write('\n'.join(lines))
