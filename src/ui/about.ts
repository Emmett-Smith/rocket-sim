export const ABOUT = `<article>
<h1>How it works</h1>
<p>A Falcon 9 class first stage falls from 66 km (70 km for the drone ship) and has to land itself. The simulator keeps two separate worlds: what is really happening, and what the flight computer believes from its sensors. Guidance and control only ever see the second one.</p>
<h2>The booster and the air</h2>
<ul>
<li>Six degrees of freedom, integrated with fourth-order Runge-Kutta at 100 Hz, and at 500 Hz while the feet are near the ground.</li>
<li>Mass, balance point and inertia change as propellant drains from each tank. Earth curves and rotates underneath, so Coriolis is in there too.</li>
<li>Engine thrust and efficiency vary with air pressure. An engine can't run below 40%, which is still more thrust than the empty booster weighs, so it can't hover. It has to reach zero speed exactly at the ground.</li>
<li>Standard 1976 atmosphere, steady wind with a jet stream, and turbulence built from the Dryden length scales and strengths.</li>
<li>Four legs are springs and dampers with friction. Whether it stands, slides, tips or breaks a leg comes out of the physics.</li>
</ul>
<h2>Knowing where it is</h2>
<p>A 19-state error-state Kalman filter blends a 100 Hz inertial unit, 5 Hz GPS and a 20 Hz radar altimeter. It estimates position, velocity, attitude, the inertial unit's own drift, GPS wander and the error in the reported surface height. It rejects readings that don't fit. The tests check that its real errors match the uncertainty it claims.</p>
<h2>Deciding what to do</h2>
<ul>
<li>High up, it repeatedly simulates its own fall to predict where it will land, then leans the entry burn and the body's lift to move that point onto the target.</li>
<li>For the landing burn it solves a fuel-optimal trajectory about once a second. The method is lossless convexification, published by Açıkmeşe, Blackmore and others, and the solver is a second-order cone interior-point method written for this project.</li>
<li>At high speed, leaning the body makes lift that pushes the opposite way to the thrust, and it wins until roughly the last 500 metres. The planner models that, so it steers "backwards" early in the burn and normally after.</li>
<li>If the landing engine dies, it switches to the outer pair and waits, because two engines stop it much faster. If one engine is too weak, it lights all three and drops back to one when it can.</li>
<li>Attitude control shares torque between engine gimbals, grid fins and cold-gas jets, and learns steady disturbances such as an off-centre engine.</li>
</ul>
<h2>What isn't modelled</h2>
<ul>
<li>Propellant sloshing, bending of the airframe, heating damage and engine plume effects on steering.</li>
<li>Aerodynamic coefficients, inertias and actuator limits are estimates of the right size, not real vehicle data. Length, thrust and engine efficiency are published figures.</li>
<li>The flight computer has no spare inertial unit, so an IMU fault is much harsher here than on a real rocket.</li>
<li>Success rates describe this model with these random spreads. They say nothing about any real rocket.</li>
</ul>
<h2>Sources</h2>
<p>U.S. Standard Atmosphere (1976). MIL-F-8785C turbulence scales. Açıkmeşe and Ploen, "Convex programming approach to powered descent guidance" (2007). Blackmore, Açıkmeşe and Scharf, "Minimum-landing-error powered-descent guidance" (2010). Solà, "Quaternion kinematics for the error-state Kalman filter" (2017). Vandenberghe, "The CVXOPT linear and quadratic cone program solvers" (2010).</p>
</article>`;
