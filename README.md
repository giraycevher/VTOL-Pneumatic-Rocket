# VTVL Pneumatic Rocket Landing Control

Landing control for our TEKNOFEST pneumatic rocket project (Propulse Aviyonik). The rocket falls from a fixed height and has to land slower than 0.2 m/s (the limit used to be 2.0 m/s). It has one on/off main valve for braking and cold-gas RCS thrusters for pitch and roll.

This repo has the controllers I tried in MATLAB, an MPC approach, the rocket geometry and the SolidWorks design.

## Controllers

I tried several controllers one after another. The files in `control/` are roughly in that order:

- `rcs_attitude_lqr_demo.m`: first attitude prototype. LQR on each axis with 4 RCS thrusters, and a suicide-burn trigger for the main engine. It is more of a visualization panel.
- `hybrid_altitude_lqr.m`: first altitude controller. The suicide burn starts at a computed height, then an LQR law takes over for the last part.
- `ladrc_option1_late_brake.m`: LADRC on z, pitch and roll, with PWM on the valve. The rocket falls freely until 2 m and then brakes hard.
- `ladrc_option3_velocity_profile.m`: same LADRC, but instead of a hard brake the velocity reference changes smoothly with altitude (from -2.0 m/s to -0.2 m/s). Pitch and roll also get LQR feedback.
- `landing_controller_v6.m`: the latest version. The valve has a 350 ms opening delay in the model, so the trigger fires early enough to make up for it. There is also a PD hover phase at low altitude.
- `rocket_monte_carlo.m`: runs the LADRC controller 20 times with random mass (±10%), inertia (±15%) and wind to see how often it meets the limit.

`utils/pwm_quantize.m` turns a 0–1 throttle command into an on/off valve pattern. The controllers above use it.

## MPC

In `mpc/` I tried nonlinear MPC (`nlmpc`) as another approach:

- `mpc_single_shot.m`: computes the whole landing trajectory at once with a 7-state planar model.
- `mpc_offline_tracking.m`: MPC computes the trajectory offline, then a simple PD controller follows it. This way the optimization does not have to run on the rocket.
- `rocket_rcs_dynamics.m`: the dynamics model used by MPC.

## Results

| | First controller | `landing_controller_v6.m` |
|---|---|---|
| Touchdown speed | – | ~0.15 m/s (limit 0.2 m/s) |
| Fuel left at touchdown | ~5.7% | ~59% |

There is a video of a simulated landing in [`visual/Landing.mp4`](visual/Landing.mp4).

![Simulink Model](visual/Simulink.png)

## Other folders

- `geometry/`: rocket body made with CST profiles (`rocket_parameters.m`, `Rocket.m`) and the exported `Rocket.stl`
- `simulink/`: a simple Simulink model of the rocket
- `Design/`: SolidWorks parts and assemblies (avionics box, manifolds, nozzles, suspension)

## How to run

You need MATLAB with the Control System Toolbox. The `mpc/` scripts also need the Model Predictive Control Toolbox.

```matlab
cd VTOL-Pneumatic-Rocket
run control/landing_controller_v6.m
run control/rocket_monte_carlo.m
```

`landing_controller_v6.m` is the one I use now. MPC is still being tested, it is not the main controller yet.
