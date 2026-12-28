"""The controllers that the method is compared with. They are the same MPPI with another cost, and both
need a reference trajectory, computed before the race. Gate progress (mppi_core/) does not use anything
from this folder.

  tracking.py    class MPPITracking: follow the reference, point by point in time (Eq. 8 of the paper)
  contour.py     class MPPIContour: stay close to the path of the reference and advance along it (Eq. 9)
  reference.py   class Reference: the reference trajectory through the gates
  min_snap.py    minimum-snap polynomials, used to compute that reference
"""
