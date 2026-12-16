# Handling analysis of a front-wheel-drive car

## Problem

The response of a car to steering changes with speed and with the road surface. Driving force matters as well: on a
front-wheel-drive car the front tyres provide both the driving force and the cornering force, so the force needed to hold a
high speed reduces the front cornering stiffness. On a low-friction road this effect becomes significant.

This project studies the steady-state handling, stability and transient response of a front-wheel-drive passenger car with a linear
bicycle model that includes this effect.

## Model

The lateral dynamics are described by the sideslip angle $\beta$ and yaw rate $r$ for a front steer angle $\delta$:

```math
\begin{bmatrix} \dot\beta \\ \dot r \end{bmatrix} =
\begin{bmatrix} -\dfrac{C_1 + C_2}{mV} & -1 - \dfrac{aC_1 - bC_2}{mV^2} \\ \dfrac{bC_2 - aC_1}{J_z} & -\dfrac{a^2C_1 + b^2C_2}{J_z V} \end{bmatrix}
\begin{bmatrix} \beta \\ r \end{bmatrix} +
\begin{bmatrix} \dfrac{C_1}{mV} \\ \dfrac{aC_1}{J_z} \end{bmatrix} \delta
```

At each speed the axle loads are computed from the static weight, aerodynamic lift and pitching moment. The driving force balances
drag and rolling resistance, and the friction ellipse gives the remaining front cornering stiffness:

```math
C_1 = C_{1,0} \sqrt{1 - \left( \frac{F_x}{\mu F_{z1}} \right)^2}
```

## Analysis

- Steady state: curvature, sideslip, yaw rate and lateral acceleration gains, and static margin, from 5 to 180 km/h for
  $\mu = 1.0$ and $\mu = 0.3$.
- Stability: eigenvalues of the bicycle model from 5 to 400 km/h.
- Transient: response to a 1° step steer and frequency response up to 4 Hz, at 70 and 120 km/h.

## Implementation

| File | Purpose |
|---|---|
| `handling_analysis.m` | Runs the complete analysis and plots |
| `bicycle_model.m` | State-space model at a given speed and friction coefficient |
| `axle_stiffness.m` | Axle loads, driving force and effective cornering stiffness |
| `vehicle_params.m` | Vehicle parameters |

## Running the code

Requires MATLAB with Control System Toolbox. Run `handling_analysis`.

## Results

| | 70 km/h | 120 km/h |
|---|---|---|
| Yaw rate gain, μ = 1.0 | 7.0 1/s | 10.9 1/s |
| Yaw rate gain, μ = 0.3 | 7.0 1/s | 9.8 1/s |
| Natural frequency, μ = 1.0 | 1.98 Hz | 1.21 Hz |
| Damping ratio, μ = 1.0 | 0.98 | 0.93 |

<img src="results/yaw_rate_gain.png" width="420" alt="Yaw rate gain against speed on dry and icy road">

The car understeers at all speeds and remains stable up to 400 km/h in the linear model. On the low-friction road the yaw rate gain
peaks near 125 km/h and then falls, because the driving force uses up a large part of the front tyre grip.

The model is linear. It applies to small slip angles and does not show tyre saturation in the lateral direction, load transfer or roll.

## Credits

Based on coursework in Vehicle Safety and Stability Systems (AuE 8500), Clemson University.
