"""class Delay: a command takes some time to act on the drone (one iteration of the MPPI, the two 50 Hz loops of Aerostack2
and the messages between them). We measured 0.1 s in Gazebo."""
import numpy as np


class Delay:
    """Remembers the commands that are on their way, to know the state that the drone will have when the next one acts. The
    rollouts start from that state, not from the one that the drone has now."""

    def __init__(self, seconds, model, track, Delta_t):
        self.model = model
        self.track = track
        self.Delta_t = Delta_t
        self.on_their_way = [np.zeros(model.n_u)] * round(seconds / Delta_t)

    def predict(self, x_0, i_gate, ready):
        """State of the drone after obeying the commands that are on their way, the gate that it will be heading for, and if it
        will be ready to cross it."""
        for u in self.on_their_way:
            x_1 = self.model.step(x_0, u, self.Delta_t)
            passed, _, _, ready = self.track.cross(i_gate, ready, x_0[0:3], x_1[0:3], self.track.half)
            if passed:
                i_gate = i_gate + 1
            x_0 = x_1
        return x_0, i_gate, ready

    def sent(self, u):
        """A new command is on its way, and the oldest one has already acted."""
        self.on_their_way = (self.on_their_way + [u])[1:]
