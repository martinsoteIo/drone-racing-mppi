"""What the method is compared with. Nothing of this is used by gate progress.

  tracking.py       class Tracking: cost J_track, follow a reference trajectory point by point (Eq. 8 of the paper)
  contour.py        class Contour: cost J_contour, stay close to the reference path and advance along it (Eq. 9)
  reference.py      class Reference: that trajectory, the minimum snap of lab 3 through the same gates
  fitted_model.py   class FittedModel: our first model of the drone, before the one of lab/lab_model.py
"""
