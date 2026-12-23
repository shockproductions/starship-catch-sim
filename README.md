# CATCH//SIM — Starship tower-catch simulator

**▶ Play it in your browser: https://shockproductions.github.io/starship-catch-sim/** (desktop and phone)

A live simulation of a Starship upper stage returning to the launch site. It glides belly-first out over the Gulf, turns back toward the coast, comes in nose-first from the sea, relights its Raptors, flips toward the tower, flies a hoverslam into the tower and is caught by the chopsticks. Everything runs in real time in the browser, so you can change any parameter in the middle of a run and watch the flight computer react. Nothing is precomputed.

## What's simulated

- **6-DOF rigid-body physics** at 500 Hz: quaternion attitude, Euler's equations, propellant burn-off.
- **Basic aerodynamics:** crossflow drag model for the body. Each of the four flaps is a flat plate, with drag and moments that depend on how far it's deployed. The centre of mass sits behind the centre of pressure, so the ship is unstable in pitch and the flaps actively stabilise it.
- **Raptor engines:** stochastic spin-up time, start-failure probability, per-engine thrust dispersion, deep throttling, a gimbal with rate limits, and in-flight failures.
- **Environment:** wind profile with altitude and directional veer, Gauss-Markov turbulence, discrete gusts, and an imperfect wind forecast that the controller has to rely on.
- **Sensors and navigation:** IMU propagation with bias random-walk, GNSS at 10 Hz, radar altimeter, and attitude-knowledge error. The controller only ever sees these estimates, never the true state.
- **Tower:** chopstick arms with closing dynamics, contact forces between the arms and the hull, and catch pins that load the rails, measured by load cells.

## The flight computer (GNC)

| Phase | Guidance / control |
|---|---|
| Belly-flop · outbound | The ship glides belly-first, nose leading, out past the coast over the Gulf, holding its outbound track. |
| Belly-flop · turn-back | A constant-bank turn (25° by default) reverses the ship over the water. Catch poll 1 runs here: a NO-GO means a late-reentry splash in the Gulf, with no turn toward land. |
| Belly-flop · final | Westbound glide from the sea, along the rails, nose toward the tower. E-guidance flies it to a flip point offshore; the lead covers the flip's push toward the tower and leans upwind using the forecast. |
| Ignition / flip | 3 engines relight. The flaps pitch the nose up, then gimbal and flaps swing the tail down and the nose up through vertical. Because the ship arrives nose-first, the flip thrust pushes it **toward** the tower, and it leans back to brake. |
| Landing burn | Continuous suicide burn (**hoverslam**): vertical constant-deceleration E-guidance with no hovering. It aims just offshore of the tower until the divert gate. |
| Tower divert | On GO, the target moves into the arms. **3 → 2 engines** as soon as two can carry the braking. Lateral and vertical channels share one time-to-go, with lateral gains bounded so the ~1 s attitude lag can't set up an oscillation. |
| Catch | Single engine, arms closing, slow sink onto the rails. Commit point 6 m above the rails; engines cut on pin contact. |

**Attitude control** uses a rate-limited PD controller whose gain scales with available thrust. Torque is split between the engine gimbal, a regularised least-squares allocation across the four flaps, and RCS for whatever is left. The thrust direction is steered, not just the body axis, so steady gimbal trim doesn't push the ship sideways.

**Fail-safes:**

- **Pre-relight catch poll:** checks weather, navigation, tower status and propellant.
- **Adaptive relight altitude:** raises the relight gate when the one you set is too low.
- **Engine checks:** a relight count check, recovery from an engine-out, and an emergency relight of a standby engine.
- **Divert gate:** one GO/NO-GO decision covering engines, navigation, winds, tower, divert time and propellant.
- **Tower protection:** a predictive keep-out monitor and lateral-overshoot monitor, plus a tower repulsion field. Abort paths climb over the tower only when it's in the way.
- **Bingo and commit logic:** a propellant bingo, an immediate abort on GNSS loss or a tower fault, and a commit point.

Every abort ends in a hoverslam into the water offshore.

Vehicle numbers follow the V3 ship (Raptor 3, ~2.75 MN sea-level thrust, 130 t dry, 16 t landing propellant).

## How it compares with real catches

Flight 15 (Ship 42, November 2026) was the first ship caught by the tower. The approach the sim flies is based on it: out over the Gulf north of South Padre Island, a turn back, then in from the sea. The landing burn on the public timeline:

| | Flight 15 (approx.) | This sim (40-seed Monte-Carlo, from relight command) | Before this update |
|---|---|---|---|
| 3 engines | ~5 s | 6.3 s | 5.3 s |
| 2 engines | ~6 s | 5.0 s | 2.3 s |
| 1 engine | ~1 s | 9.0 s | 14.4 s |
| Whole burn | ~12 s | ~20 s | ~22 s |

The sim's final single-engine phase is still much longer than the real one: it includes the slow sink onto the rails and the last few metres of lateral alignment. Flight 16 (December 2026) caught both the booster and the ship. The ship came in belly-first and flipped upright for the catch, the same sequence the sim flies.

Sources: Wikipedia's *Starship flight 15* article (landing-burn timeline), Scientific American's Flight 16 coverage, teslanorth.com's Flight 15 trajectory preview, and r/SpaceXLounge discussion of the 3-to-2 engine landing burn.

## Things to try

- **Monte-Carlo:** enable *Auto-run next seed* and set the speed to 16–32×. Success rates and landing points build up in the run history and on the map.
- **Engine start timing:** raise *Spin-up time σ*. The flip-end point scatters, the divert gate starts saying NO-GO, and diverts go offshore.
- **Relight altitude:** drop it to 300 m. The adaptive fail-safe saves you; switch it off and you lose the vehicle.
- **Faults:** inject a Raptor failure, a jammed flap, GPS loss or an arm fault mid-approach.
- **Weather:** set the wind above the catch limit and watch poll 1 at the turn-back send the ship into the Gulf.
- **Approach geometry:** change *Gulf turn-back bank*, *Start course* and *Start crossrange* to reshape the turn.

Keyboard: `Space` pause, `R` restart seed, `N` next seed, `+`/`-` speed, `1`–`5` cameras.
URL options: `?seed=7&ff=120&cam=pad` (`ff` = fast-forward seconds).

## Run locally

Open `index.html` in a browser, or on Windows double-click `run_starship_catch_sim.bat`. three.js loads from a CDN, so you need an internet connection the first time.

`sim_core.js` has no DOM dependencies and also runs headless in Node (`require('./sim_core.js')`), which is useful for batch Monte-Carlo runs.

## Disclaimer

This is an independent fan/educational simulation. Vehicle and site parameters are plausible estimates, not SpaceX data, and it is not affiliated with SpaceX.

MIT licensed.
