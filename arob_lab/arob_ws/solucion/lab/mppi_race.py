"""class MPPIRace: one race of the MPPI in Gazebo."""
import time
import rclpy

from mppi_core.track import Track
from . import markers
from .aerostack_drone import SPEED, AerostackDrone
from .controller import LabController
from .gates import DRONE, HALF, START, read_gates
from .race import Race, result


class MPPIRace(AerostackDrone):
    def __init__(self, options):
        super().__init__('drone_race_mppi')
        self.options = options
        gates = read_gates(options.gates)
        self.track = Track(gates, START, HALF, options.margin, DRONE)
        self.controller = LabController(options, gates, self.track)
        move = (options.move_gate, options.move_by, options.move_at) if options.move_gate else None
        self.race = Race(self.track, options.time_limit, skip_missed=options.cost != 'progress', move=move)
        self.t_0 = None                                             # time when the race starts

    def on_pose(self, message):
        """Every new position goes to the referee."""
        super().on_pose(message)
        if self.t_0 is not None:
            self.race.update(self.now() - self.t_0, self.p)

    def control_step(self):
        """20 times per second: one iteration of the MPPI, and its first input is the command for the drone."""
        t = self.now() - self.t_0
        start = time.perf_counter()
        u_0 = self.controller.control(self.p, self.v, self.q, self.race.i_gate, self.race.ready, t)
        ms = 1000 * (time.perf_counter() - start)
        self.send_velocity(u_0)
        self.race.record(t, self.p, self.v, self.q, u_0, ms)
        self.draw()

    def draw(self):
        """In RViz: the gates in green, what the MPPI wants to do in blue, and the reference, if there is one, in grey."""
        if len(self.race.rows) % 4 == 1:
            self.gate_publisher.publish(markers.gates(self.track))
            path = self.controller.mppi.predicted_path(self.controller.x_0)
            self.path_publisher.publish(markers.path('mppi_prediction', path, markers.BLUE))
            if self.controller.reference is not None:
                self.path_publisher.publish(markers.path('mppi_reference', self.controller.reference.path[::4], markers.GREY))

    def fly(self):
        """Take-off if needed, the race, and back to the take-off point."""
        self.get_ready()
        self.set_mode(SPEED)
        print(f'Race: {self.track.N} gates, cost {self.options.cost}', flush=True)
        self.t_0 = self.now()
        timer = self.create_timer(self.controller.DELTA_T, self.control_step)
        while rclpy.ok() and not self.race.finished:
            rclpy.spin_once(self, timeout_sec=0.05)
        timer.cancel()
        self.go_to_start()

        summary = self.race.summary()
        print('Result:', result(summary), flush=True)
        if self.options.out:
            self.race.save(self.options.out, self.options)
