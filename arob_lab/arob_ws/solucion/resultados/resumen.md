# Resultados de los experimentos

Vuelta: desde que el dron sale de la esfera de 0,3 m del punto de despegue hasta que vuelve a ella tras la última puerta; media de las carreras con éxito y [mín–máx]. Éxito: todas las puertas por dentro del hueco, en orden, y llegada. Error en puertas: distancia del punto de cruce al centro (media de las medias / máximo). Desviación: distancia media a la referencia de mínimo snap. Cálculo: ms por iteración del MPPI (mediana / p95 máximo). Ciclo superado: el peor porcentaje de iteraciones más largas que el ciclo de control.

## E1 · Los tres costes en el mismo MPPI (E5: las dos listas con los mismos parámetros)

| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |
|---|---|---|---|---|---|---|---|---|
| Progreso de puerta · gates.txt | 3/3 | 13.73 [13.55–13.90] | 0.55 / 0.78 | 0 | 0.61 [0.60–0.62] | 2.31 [2.29–2.32] | 24.4 / 35.7 | 0 % |
| Seguimiento · gates.txt | 3/3 | 19.78 [19.56–19.98] | 0.21 / 0.44 | 0 | 0.29 [0.26–0.34] | 2.32 [2.31–2.34] | 15.8 / 22.9 | 0 % |
| Contorno · gates.txt | 3/3 | 19.62 [18.55–20.34] | 0.29 / 0.54 | 0 | 0.29 [0.24–0.32] | 2.25 [2.17–2.31] | 41.0 / 65.1 | 26 % |
| Progreso de puerta · gates_2.txt | 3/3 | 16.81 [16.58–17.19] | 0.37 / 0.59 | 0 | 0.49 [0.48–0.50] | 2.04 [1.97–2.07] | 26.2 / 42.4 | 2 % |
| Seguimiento · gates_2.txt | 2/3 | 23.99 [23.92–24.07] | 0.17 / 0.70 | 1 | 0.30 [0.23–0.40] | 2.30 [2.21–2.36] | 16.5 / 39.2 | 1 % |
| Contorno · gates_2.txt | 3/3 | 22.65 [21.33–23.61] | 0.16 / 0.28 | 0 | 0.23 [0.18–0.26] | 2.15 [2.12–2.18] | 40.5 / 74.6 | 28 % |

## E2 · Frente a la solución de la práctica 3

| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |
|---|---|---|---|---|---|---|---|---|
| Práctica 3, modo posición · gates_2.txt | 0/2 | — | 0.45 / 0.48 | 4 | 0.19 | 1.46 [1.45–1.47] | — | — |
| Práctica 3, modo posición · gates.txt | 2/2 | 14.73 [14.63–14.83] | 0.08 / 0.12 | 0 | 0.54 | 1.98 | — | — |
| Práctica 3, modo velocidad · gates_2.txt | 2/2 | 14.94 [14.92–14.95] | 0.28 / 0.45 | 0 | 0.63 | 2.21 [2.21–2.22] | — | — |
| Práctica 3, modo velocidad · gates.txt | 2/2 | 13.84 [13.82–13.86] | 0.32 / 0.65 | 0 | 0.60 | 2.35 [2.33–2.37] | — | — |

## E3 · Número de muestras (progreso de puerta, gates.txt)

| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |
|---|---|---|---|---|---|---|---|---|
| M = 128 | 3/3 | 13.66 [13.21–14.06] | 0.53 / 0.80 | 0 | 0.63 [0.61–0.65] | 2.24 [2.19–2.28] | 7.6 / 14.5 | 0 % |
| M = 256 | 3/3 | 13.47 [13.19–13.62] | 0.56 / 0.76 | 0 | 0.66 [0.64–0.70] | 2.27 [2.23–2.31] | 11.8 / 20.9 | 0 % |
| M = 512 | 3/3 | 13.05 [12.65–13.56] | 0.55 / 0.80 | 0 | 0.65 [0.64–0.67] | 2.33 [2.33–2.34] | 16.2 / 27.6 | 0 % |
| M = 1024 | 3/3 | 13.62 [13.19–13.91] | 0.55 / 0.78 | 0 | 0.61 [0.60–0.63] | 2.31 [2.30–2.32] | 24.1 / 35.7 | 0 % |
| M = 2048 | 3/3 | 13.63 [13.21–13.96] | 0.52 / 0.77 | 0 | 0.63 [0.61–0.65] | 2.32 [2.31–2.34] | 44.3 / 66.3 | 30 % |

## E4 · Parámetros del MPPI, uno cada vez (progreso de puerta, gates.txt)

| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |
|---|---|---|---|---|---|---|---|---|
| λ = 0.5, σ = 1.2, K = 30 (por defecto: las carreras de E3 con M = 1024) | 3/3 | 13.62 [13.19–13.91] | 0.55 / 0.78 | 0 | 0.61 [0.60–0.63] | 2.31 [2.30–2.32] | 24.1 / 35.7 | 0 % |
| λ = 0.1 | 2/2 | 12.90 [12.88–12.92] | 0.52 / 0.72 | 0 | 0.66 [0.61–0.72] | 2.33 [2.27–2.38] | 22.9 / 30.2 | 0 % |
| λ = 0.25 | 2/2 | 13.25 [12.93–13.57] | 0.55 / 0.77 | 0 | 0.61 [0.60–0.63] | 2.43 [2.42–2.45] | 21.6 / 28.8 | 0 % |
| λ = 1.0 | 2/2 | 14.25 [14.15–14.34] | 0.50 / 0.63 | 0 | 0.70 [0.70–0.71] | 2.09 [2.08–2.10] | 21.8 / 28.3 | 0 % |
| λ = 2.0 | 2/2 | 17.05 [16.70–17.40] | 0.35 / 0.42 | 0 | 0.57 [0.56–0.59] | 1.81 [1.80–1.82] | 22.3 / 29.6 | 0 % |
| σ = 0.6 | 2/2 | 13.87 [13.75–13.99] | 0.51 / 0.65 | 0 | 0.57 [0.56–0.58] | 2.46 [2.45–2.47] | 21.4 / 27.7 | 0 % |
| σ = 0.9 | 2/2 | 13.94 [13.88–13.99] | 0.55 / 0.79 | 0 | 0.57 [0.56–0.58] | 2.38 [2.37–2.38] | 22.7 / 29.0 | 0 % |
| σ = 1.6 | 2/2 | 13.97 [13.96–13.98] | 0.52 / 0.67 | 0 | 0.66 [0.65–0.68] | 2.26 | 25.5 / 41.9 | 2 % |
| σ = 2.4 | 2/2 | 14.04 [13.79–14.30] | 0.52 / 0.71 | 0 | 0.70 | 2.14 [2.08–2.20] | 24.8 / 34.2 | 0 % |
| K = 10 | 2/2 | 13.33 [13.15–13.50] | 0.07 / 0.16 | 0 | 0.46 [0.44–0.49] | 2.18 | 7.6 / 12.8 | 0 % |
| K = 20 | 2/2 | 12.08 [12.00–12.16] | 0.41 / 0.60 | 0 | 0.64 [0.63–0.64] | 2.18 [2.18–2.19] | 16.1 / 22.7 | 0 % |
| K = 40 | 2/2 | 14.13 [14.06–14.20] | 0.46 / 0.70 | 0 | 0.72 | 2.29 [2.28–2.31] | 31.6 / 39.4 | 0 % |
| K = 60 | 2/2 | 22.14 [21.50–22.78] | 0.57 / 0.84 | 1 | 0.59 | 2.27 [2.25–2.29] | 46.8 / 56.2 | 29 % |

## E6 · Puerta 2 desplazada 1 m durante el vuelo, sin replanificar (gates.txt)

| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |
|---|---|---|---|---|---|---|---|---|
| Progreso de puerta | 2/2 | 14.99 [14.94–15.03] | 0.55 / 0.70 | 0 | 0.62 | 2.35 [2.33–2.36] | 23.8 / 32.2 | 0 % |
| Seguimiento | 0/1 | — | 0.17 / 0.41 | 1 | 0.26 | 2.36 | 14.1 / 19.0 | 0 % |
| Contorno | 0/1 | — | 0.28 / 0.47 | 1 | 0.26 | 2.25 | 42.5 / 53.9 | 12 % |

## E7 · Agresividad de los métodos con referencia (gates.txt)

| Configuración | Éxito | Vuelta (s) | Error en puertas (m) | Cruces por fuera | Desviación (m) | v máx (m/s) | Cálculo (ms) | Ciclo superado |
|---|---|---|---|---|---|---|---|---|
| Seguimiento, a_ref = 2.0 m/s² | 2/2 | 17.20 [17.19–17.21] | 0.16 / 0.42 | 0 | 0.41 [0.38–0.44] | 2.40 [2.37–2.43] | 16.7 / 23.8 | 0 % |
| Seguimiento, a_ref = 3.0 m/s² | 2/2 | 14.65 [14.60–14.70] | 0.34 / 0.63 | 0 | 0.52 [0.50–0.53] | 2.55 | 17.9 / 27.1 | 0 % |
| Contorno, w_prog = 32 | 2/2 | 22.64 [21.84–23.44] | 0.17 / 0.26 | 0 | 0.23 [0.22–0.24] | 2.18 [2.15–2.21] | 41.7 / 63.3 | 16 % |
| Contorno, w_prog = 128 | 2/2 | 15.58 [15.11–16.06] | 0.27 / 0.59 | 0 | 0.28 [0.27–0.29] | 2.41 [2.39–2.42] | 40.9 / 86.2 | 26 % |

## Carreras que no cuentan

No entran en las tablas ni en las figuras. Ciclo superado: iteraciones del MPPI más largas que el ciclo de control; por encima del 50 % la carrera no prueba el método tal como está diseñado.

| Carrera | Motivo |
|---|---|
| E6/contour_s1 | el MPPI superó el ciclo de 50 ms en el 77 % de las iteraciones: el control no fue a 20 Hz |
| E6/tracking_s2 | el MPPI superó el ciclo de 50 ms en el 91 % de las iteraciones: el control no fue a 20 Hz |

Las dos se repitieron el 18/12 por la noche con el entorno limpio, y volvieron a acabar con una puerta cruzada por fuera: seguimiento, 19,97 s y 3 de 4 puertas (14,5 ms por iteración); contorno, 17,15 s y 3 de 4 puertas (34,0 ms). Con ellas, E6 queda en 0 de 2 para los dos. Sus ficheros están en el PC de los experimentos y todavía no se han añadido a esta carpeta.
