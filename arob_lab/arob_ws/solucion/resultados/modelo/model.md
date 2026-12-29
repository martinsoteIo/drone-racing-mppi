# Error of the predicted position (rms)

71 races of the MPPI in Gazebo, 7192 predictions with the commands that were sent.

| Model | 0.5 s ahead | 1.0 s | 1.5 s |
|---|---|---|---|
| Velocity = command | 101.5 cm | 186.3 cm | 254.7 cm |
| First model, fitted to the logs | 11.6 cm | 28.0 cm | 46.4 cm |
| Eq. (2) + velocity controller, as the MPPI uses it | 4.8 cm | 7.7 cm | 10.6 cm |
| Eq. (2) + velocity controller, whole | 4.6 cm | 7.2 cm | 10.2 cm |
