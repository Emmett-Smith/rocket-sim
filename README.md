# Rocket landing simulator

A Falcon 9 class booster falls from 66 km and lands itself, on a pad or on a moving drone ship, in the browser.

**Open it:** double-click `start.command`, or run `npm install && npm run dev` and go to http://localhost:5190.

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

The "How it works" page in the app lists the methods, the sources and what isn't modelled. Vehicle numbers are published figures where they exist and estimates otherwise, so success rates describe this model, not a real rocket.
