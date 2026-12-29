# Results of the experiments

- **Complete:** laps with all the gates crossed inside the frame, in order, and back at the take-off point.
- **Lap time:** from leaving the take-off point to coming back to it. Mean of the complete laps [shortest–longest].
- **Distance to the centre:** from the point where the drone crosses each gate to its centre: mean / worst. The frame is at
  0.75 m.
- **Computing time:** of one iteration of the MPPI: median / 95 % of them are shorter. One cycle of the control has 50 ms.

## E1. The three costs of the paper in the same MPPI

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Gate progress, gates.txt | 3 of 3 | 12.46 [12.36–12.54] | 0.33 / 0.44 | 0 | 2.2 | 19 / 33 |
| Tracking, gates.txt | 3 of 3 | 19.67 [19.67–19.67] | 0.04 / 0.08 | 0 | 2.1 | 11 / 18 |
| Contouring, gates.txt | 3 of 3 | 16.38 [16.22–16.46] | 0.25 / 0.47 | 0 | 2.5 | 26 / 35 |
| Gate progress, gates_2.txt | 3 of 3 | 14.93 [14.74–15.04] | 0.27 / 0.35 | 0 | 2.1 | 19 / 28 |
| Tracking, gates_2.txt | 3 of 3 | 23.76 [23.74–23.80] | 0.03 / 0.05 | 0 | 2.0 | 10 / 15 |
| Contouring, gates_2.txt | 3 of 3 | 20.08 [19.86–20.36] | 0.16 / 0.33 | 0 | 2.4 | 26 / 38 |

## E2. The MPPI against the controller of lab 3

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| MPPI, gate progress, gates.txt | 3 of 3 | 12.46 [12.36–12.54] | 0.33 / 0.44 | 0 | 2.2 | 19 / 33 |
| Lab 3, tuned for each circuit, gates.txt | 2 of 2 | 13.87 [13.86–13.87] | 0.27 / 0.45 | 0 | 2.3 | – |
| Lab 3, constant speed of 0.9 m/s, gates.txt | 2 of 2 | 23.40 [23.28–23.52] | 0.30 / 0.39 | 0 | 1.8 | – |
| MPPI, gate progress, gates_2.txt | 3 of 3 | 14.93 [14.74–15.04] | 0.27 / 0.35 | 0 | 2.1 | 19 / 28 |
| Lab 3, tuned for each circuit, gates_2.txt | 2 of 2 | 14.98 [14.97–14.99] | 0.27 / 0.46 | 0 | 2.2 | – |
| Lab 3, constant speed of 0.9 m/s, gates_2.txt | 0 of 2 | – | 0.20 / 0.40 | 2 | 1.8 | – |

## E3. Number of samples M (gate progress, gates.txt)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| M = 128 | 3 of 3 | 12.67 [12.55–12.84] | 0.32 / 0.40 | 0 | 2.2 | 7 / 15 |
| M = 256 | 3 of 3 | 12.51 [12.40–12.68] | 0.33 / 0.47 | 0 | 2.2 | 9 / 14 |
| M = 512 | 3 of 3 | 12.22 [12.08–12.38] | 0.34 / 0.49 | 0 | 2.3 | 13 / 20 |
| M = 1024 (default) | 3 of 3 | 12.46 [12.36–12.54] | 0.33 / 0.44 | 0 | 2.2 | 19 / 33 |
| M = 2048 | 3 of 3 | 12.51 [12.30–12.80] | 0.32 / 0.42 | 0 | 2.2 | 31 / 46 |

## E4. Temperature, noise and horizon, one at a time (gate progress, gates.txt)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Default: lambda = 0.5, sigma = 1.2, K = 20 | 3 of 3 | 12.46 [12.36–12.54] | 0.33 / 0.44 | 0 | 2.2 | 19 / 33 |
| lambda = 0.1 | 2 of 2 | 12.61 [12.52–12.70] | 0.37 / 0.47 | 0 | 2.4 | 18 / 26 |
| lambda = 0.25 | 2 of 2 | 12.67 [12.45–12.90] | 0.33 / 0.39 | 0 | 2.3 | 18 / 26 |
| lambda = 1.0 | 2 of 2 | 14.54 [14.27–14.81] | 0.25 / 0.34 | 0 | 1.9 | 19 / 27 |
| lambda = 2.0 | 2 of 2 | 27.39 [24.45–30.33] | 0.22 / 0.28 | 0 | 1.8 | 21 / 35 |
| sigma = 0.6 | 2 of 2 | 13.01 [12.90–13.12] | 0.27 / 0.35 | 0 | 2.2 | 22 / 42 |
| sigma = 0.9 | 2 of 2 | 12.05 [12.05–12.05] | 0.33 / 0.42 | 0 | 2.3 | 23 / 32 |
| sigma = 1.6 | 2 of 2 | 12.84 [12.72–12.97] | 0.32 / 0.40 | 0 | 2.1 | 23 / 33 |
| sigma = 2.4 | 2 of 2 | 13.65 [13.60–13.69] | 0.32 / 0.41 | 0 | 2.0 | 22 / 37 |
| K = 10 | 2 of 2 | 17.42 [16.82–18.02] | 0.13 / 0.21 | 0 | 2.0 | 11 / 16 |
| K = 30 | 2 of 2 | 12.52 [12.35–12.70] | 0.38 / 0.46 | 0 | 2.4 | 27 / 46 |
| K = 40 | 2 of 2 | 13.71 [13.57–13.85] | 0.29 / 0.41 | 0 | 2.3 | 32 / 51 |
| K = 60 | 2 of 2 | 27.59 [22.02–33.15] | 0.35 / 0.41 | 0 | 2.4 | 45 / 66 |

## E5. Two circuits with the same parameters (the races of E1)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Gate progress, gates.txt | 3 of 3 | 12.46 [12.36–12.54] | 0.33 / 0.44 | 0 | 2.2 | 19 / 33 |
| Tracking, gates.txt | 3 of 3 | 19.67 [19.67–19.67] | 0.04 / 0.08 | 0 | 2.1 | 11 / 18 |
| Contouring, gates.txt | 3 of 3 | 16.38 [16.22–16.46] | 0.25 / 0.47 | 0 | 2.5 | 26 / 35 |
| Gate progress, gates_2.txt | 3 of 3 | 14.93 [14.74–15.04] | 0.27 / 0.35 | 0 | 2.1 | 19 / 28 |
| Tracking, gates_2.txt | 3 of 3 | 23.76 [23.74–23.80] | 0.03 / 0.05 | 0 | 2.0 | 10 / 15 |
| Contouring, gates_2.txt | 3 of 3 | 20.08 [19.86–20.36] | 0.16 / 0.33 | 0 | 2.4 | 26 / 38 |

## E6. Gate 2 moves 1 m during the race, and nobody plans again (gates.txt)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Gate progress | 2 of 2 | 13.17 [13.05–13.30] | 0.32 / 0.46 | 0 | 2.2 | 19 / 29 |
| Tracking | 0 of 2 | – | 0.06 / 0.09 | 2 | 2.0 | 11 / 17 |
| Contouring | 1 of 2 | 16.34 [16.34–16.34] | 0.27 / 0.51 | 1 | 2.5 | 27 / 38 |

## E7. How fast can tracking and contouring go? (gates.txt)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Tracking, reference with a_max = 1.5 m/s2 (default) | 3 of 3 | 19.67 [19.67–19.67] | 0.04 / 0.08 | 0 | 2.1 | 11 / 18 |
| Tracking, reference with a_max = 2.0 m/s2 | 2 of 2 | 17.07 [17.07–17.08] | 0.09 / 0.30 | 0 | 2.3 | 11 / 17 |
| Tracking, reference with a_max = 3.0 m/s2 | 2 of 2 | 14.27 [14.09–14.45] | 0.33 / 0.73 | 0 | 2.5 | 11 / 18 |
| Contouring, mu = 32 | 2 of 2 | 17.13 [16.97–17.28] | 0.09 / 0.17 | 0 | 2.4 | 25 / 37 |
| Contouring, mu = 64 (default) | 3 of 3 | 16.38 [16.22–16.46] | 0.25 / 0.47 | 0 | 2.5 | 26 / 35 |
| Contouring, mu = 128 | 2 of 2 | 15.98 [15.80–16.17] | 0.38 / 0.48 | 0 | 2.7 | 24 / 31 |

## E8. The three costs added up in one MPPI (M = 512)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Added up, gates.txt | 3 of 3 | 12.30 [12.20–12.46] | 0.31 / 0.42 | 0 | 2.2 | 24 / 35 |
| Added up, gates_2.txt | 3 of 3 | 15.57 [15.05–15.90] | 0.26 / 0.43 | 0 | 2.2 | 24 / 37 |
| Added up, gates.txt with gate 2 moving | 2 of 2 | 13.30 [13.19–13.42] | 0.30 / 0.39 | 0 | 2.2 | 23 / 34 |

## E9. The model of the drone in the rollouts (gate progress)

| | Complete | Lap time (s) | Distance to the centre (m) | Missed gates | Top speed (m/s) | Computing time (ms) |
|---|---|---|---|---|---|---|
| Eq. 2 with the velocity controller, gates.txt | 3 of 3 | 12.46 [12.36–12.54] | 0.33 / 0.44 | 0 | 2.2 | 19 / 33 |
| First model, fitted to the logs, gates.txt | 3 of 3 | 13.17 [12.82–13.55] | 0.30 / 0.46 | 0 | 2.1 | 18 / 26 |
| Eq. 2 with the velocity controller, gates_2.txt | 3 of 3 | 14.93 [14.74–15.04] | 0.27 / 0.35 | 0 | 2.1 | 19 / 28 |
| First model, fitted to the logs, gates_2.txt | 3 of 3 | 16.48 [16.20–16.75] | 0.24 / 0.37 | 0 | 2.2 | 17 / 26 |
