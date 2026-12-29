"""The gates of the lab. A gates file has one gate per line: x y z yaw, the centre of the gate (m) and the direction in
which the drone has to cross it (rad)."""
import os

START = (0.0, 0.0, 1.0)             # take-off point, where the race starts and ends
HALF = 0.75                         # half the side of the opening of a gate (m)
DRONE = 0.32                        # half the width of the drone with its propellers (m)
FOLDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src', 'arob_lab_drones', 'data')


def find(name):
    """Path of a gates file: gates.txt and gates_2.txt are in the folder of lab 3; any other, where its path says."""
    if os.path.exists(name):
        return os.path.abspath(name)
    return os.path.abspath(os.path.join(FOLDER, name))


def read_gates(name):
    """List of gates, each one [x, y, z, yaw]."""
    gates = []
    with open(find(name)) as file:
        for line in file:
            numbers = line.split()
            if len(numbers) >= 4:
                gates.append([float(number) for number in numbers[:4]])
    return gates
