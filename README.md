# Rocket landing simulator

**[Open it in your browser](https://emmett-smith.github.io/rocket-sim/)**. Nothing to install.

A Falcon 9 class booster falls from 66 km and lands itself, on a pad or on a moving drone ship, in the browser.

**Open it:** on a Mac, double-click `start.command`. Anywhere with Node 20.19 or newer, run `npm install && npm run dev` and go to http://localhost:5190.

![Landing burn, seen from the ground](screenshots/landing-burn.png)

![Down on the drone ship](screenshots/drone-ship.png)

## Results in simulation

| Condition | Landed |
| --- | ---: |
| Nothing, on land | 197 of 200 |
| Nothing, drone ship | 191 of 200 |
| Engine out at 4 km | 40 of 40 |
| Engine out at 1.5 km | 32 of 40 |
| Thrust down to 75% at 4 km | 20 of 40 |
| Gimbal stuck at 4 km | 40 of 40 |
| Fins frozen at 12 km | 35 of 40 |
| GPS lost at 20 km | 36 of 40 |
| Radar lost at 4 km | 39 of 40 |
| IMU fault at 8 km | 40 of 40 |
| Wind shear at 1.5 km | 38 of 40 |

The 40-flight rows are small samples, so read them as rough. Success rates describe this model, not a real rocket.

![Monte Carlo page](screenshots/landing-odds.png)

## What's in it

| Part | Where |
| --- | --- |
| 6-DOF dynamics, variable mass, engines, aero, legs | `src/core/dynamics.ts`, `vehicle.ts` |
| Atmosphere, wind, turbulence, drone-ship motion | `src/core/environment.ts` |
| Noisy IMU, GPS and radar altimeter with dropouts | `src/core/sensors.ts` |
| 19-state error-state Kalman filter | `src/core/ekf.ts` |
| Second-order cone solver (interior point) | `src/core/socp.ts` |
| Fuel-optimal powered descent | `src/core/descent.ts` |
| Flight phases, landing-point prediction, burn tracking | `src/core/guidance.ts` |
| Attitude control and actuator sharing | `src/core/control.ts` |
| Everything wired together, failures, outcomes | `src/core/flight.ts` |
| Monte Carlo | `src/core/montecarlo.ts`, `scripts/montecarlo.ts` |
| 3D view, charts, pages | `src/view`, `src/ui`, `src/main.ts` |

No simulation, filter, solver or control libraries are used; three.js draws the picture.

## Commands

```
npm test                                   # dynamics, filter consistency, solver, guidance, whole flights
npm run mc -- --n 100 --site pad           # Monte Carlo, one low-priority worker
npm run mc -- --n 100 --site ship --failure engineOut --failAlt 4000
```

Handy links: `?site=ship`, `?seed=12`, `?light=night`, `?fail=engineOut@4000`.

The "How it works" page in the app lists the methods, the sources and what isn't modelled. Vehicle numbers are published figures where they exist and estimates otherwise, so this is a learning project, not a model of any real flight system. It uses only published textbooks and papers. Not affiliated with SpaceX. Built with AI assistance.
