"""The gates of the race: the circuits of the lab, the take-off point and how to read a gates file.

A gate is (x, y, z, yaw): the position of its centre, in metres, and the direction in which the
drone crosses it, in radians."""
import os

# The two circuits of the lab, as in src/arob_lab_drones/data. The ROS node always reads those files;
# these copies let the offline simulator run without the lab workspace.
GATES = {
    'gates.txt': [
        (0.0, 2.0, 2.0, 1.5708),
        (4.0, 3.0, 4.0, 0.0),
        (4.0, -2.0, 2.0, -1.10),
        (1.0, -4.0, 4.0, 2.5),
    ],
    'gates_2.txt': [
        (0.0, 1.0, 2.0, 1.5708),
        (4.0, 2.0, 4.0, 0.0),
        (4.0, 2.0, 2.0, 3.14),
        (4.0, -2.0, 2.0, -1.10),
        (1.0, -3.0, 4.0, 1.0),
    ],
}

START = (0.0, 0.0, 1.0)          # take-off point: start and finish of the race

# Lab workspace: /root/arob_ws inside the docker (HOME=/root), ~/arob_ws on a native Linux
# install; AROB_WS overrides both.
WS = os.environ.get('AROB_WS', os.path.expanduser('~/arob_ws'))
DATA_DIR = os.path.join(WS, 'src', 'arob_lab_drones', 'data')


def read_gates(path):
    """Gates of a text file: x y z yaw per line."""
    gates = []
    with open(path) as f:
        for line in f:
            parts = line.split('#', 1)[0].replace(',', ' ').split()
            if len(parts) >= 4:
                gates.append(tuple(map(float, parts[:4])))
    return gates


def load_gates(path):
    """Gates of the file or, if it does not exist, of the circuit above with the same name."""
    if os.path.exists(path):
        return read_gates(path)
    name = os.path.basename(path)
    if name in GATES:
        return GATES[name]
    raise FileNotFoundError(f'gates file not found: {path}')
