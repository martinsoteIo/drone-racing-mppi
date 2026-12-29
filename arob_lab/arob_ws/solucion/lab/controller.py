"""class LabController: the MPPI for the drone of the lab. It joins the method (mppi_core/) with the model and the delay of the
drone, and chooses the cost: gate progress, the one of the paper, or one of its rivals (comparacion/)."""
import numpy as np

from comparacion.contour import Contour
from comparacion.fitted_model import FittedModel
from comparacion.reference import Reference
from comparacion.tracking import Tracking
from mppi_core.gate_progress import GateProgress
from mppi_core.mppi import MPPI
from .delay import Delay
from .lab_model import LabModel, acceleration


class LabController:
    DELTA_T = 0.05                              # s, one step of the horizon and one iteration of the control
    BETA, R_DELTA_U = 0.8, 0.05                 # to get smooth commands: see mppi_core/mppi.py

    def __init__(self, options, gates, track):
        if options.model == 'fitted':           # our first model, only for E9: it does not know the delay
            model, self.delay = FittedModel(), 0.0
        else:
            model, self.delay = LabModel(), 0.1
        self.commands = Delay(self.delay, model, track, self.DELTA_T)
        self.reference = None                   # gate progress does not have a reference trajectory
        self.mppi = MPPI(model, self.costs(options, gates, track), M=options.M, K=options.K, Delta_t=self.DELTA_T,
                         lambda_=options.lambda_, sigma=options.sigma, beta=self.BETA, R_Delta_u=self.R_DELTA_U,
                         seed=options.seed)

    def costs(self, options, gates, track):
        """What the MPPI minimises: a list of pairs (weight, cost)."""
        gate = GateProgress(track)
        if options.cost == 'progress':
            return [(1.0, gate)]
        self.reference = Reference(gates, a_max=options.ref_amax)
        tracking = Tracking(self.reference)
        contour = Contour(self.reference, mu=options.mu)
        if options.cost == 'tracking':
            return [(1.0, tracking)]
        if options.cost == 'contour':
            return [(1.0, contour)]
        alpha_gate, alpha_track, alpha_contour = options.alpha          # 3j: the three costs added up
        return [(alpha_gate, gate), (alpha_track, tracking), (alpha_contour, contour)]

    def control(self, p, v, q, i_gate, ready, t):
        """Velocity command for the drone at the time t of the race. It is in p, with the velocity v and the attitude q, heading
        for the gate i_gate, and ready to cross it or not."""
        x_0 = np.concatenate([p, v, acceleration(q)])
        x_0, i_gate, ready = self.commands.predict(x_0, i_gate, ready)      # how it will be when this command acts
        self.x_0 = x_0
        u_0 = self.mppi.control(x_0, i_gate, ready, t + self.delay)
        self.commands.sent(u_0)
        return u_0
