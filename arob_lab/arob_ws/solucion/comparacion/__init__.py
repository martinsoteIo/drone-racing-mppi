"""The controllers that the method is compared with. They are the same MPPI with another cost, and all of
them need a reference trajectory, computed before the race. Gate progress (mppi_core/) does not use anything
from this folder.

  tracking.py    class MPPITracking: follow the reference, point by point in time (Eq. 8 of the paper)
  contour.py     class MPPIContour: stay close to the path of the reference and advance along it (Eq. 9)
  mppi_3j.py     class MPPI3J: gate progress, tracking and contour added up (ours, not in the paper)
  reference.py   class Reference: the reference trajectory through the gates
  min_snap.py    minimum-snap polynomials, used to compute that reference

fitted_model.py is not a controller: it is the first model of the drone (--model fitted), to compare it with the one of
mppi_core/model.py.
"""
