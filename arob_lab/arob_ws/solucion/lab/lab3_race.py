"""class Lab3Race: a race of the lab 3 node in Gazebo, with the same start, gates and stopwatch as those of the MPPI. This
class does not control the drone during the race: it only watches it."""
import os
import signal
import subprocess
import sys
import rclpy

from mppi_core.track import Track
from . import markers
from .aerostack_drone import AerostackDrone
from .gates import DRONE, FOLDER, HALF, START, find, read_gates
from .race import Race, result


class Lab3Race(AerostackDrone):
    def __init__(self, options):
        super().__init__('drone_race_lab3')
        self.options = options
        self.track = Track(read_gates(options.gates), START, HALF, drone=DRONE)
        self.race = Race(self.track, options.time_limit, skip_missed=True)
        self.t_0 = None

    def on_pose(self, message):
        """Every new position goes to the referee, and to the log 20 times per second."""
        super().on_pose(message)
        if self.t_0 is None:
            return
        t = self.now() - self.t_0
        self.race.update(t, self.p)
        if not self.race.rows or t - self.race.rows[-1][0] >= 0.05:
            self.race.record(t, self.p, self.v, self.q, [0.0, 0.0, 0.0], 0.0)

    def fly(self):
        """Take-off if needed, the race of the lab 3 node, and back to the take-off point."""
        self.get_ready()
        self.gate_publisher.publish(markers.gates(self.track))
        gates = find(self.options.gates)
        package = os.path.abspath(os.path.join(FOLDER, '..'))       # the node also works if the workspace is not compiled
        environment = {**os.environ, 'PYTHONPATH': os.environ.get('PYTHONPATH', '') + os.pathsep + package}
        node = subprocess.Popen([sys.executable, self.options.node, '--vel-control', '--gates', gates], env=environment)
        self.t_0 = self.now()
        while rclpy.ok() and not self.race.finished and node.poll() is None:
            rclpy.spin_once(self, timeout_sec=0.05)
        node.send_signal(signal.SIGINT)
        try:
            node.wait(timeout=10)
        except subprocess.TimeoutExpired:
            node.kill()
        self.go_to_start()

        summary = self.race.summary()
        print('Result:', result(summary), flush=True)
        if self.options.out:
            self.race.save(self.options.out, self.options)
