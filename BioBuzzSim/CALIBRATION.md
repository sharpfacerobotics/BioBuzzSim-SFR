# BioBuzzSim measurements and assumptions

The [Level 3 handoff](LEVEL3.md) describes the active physics bridge, scoring, light placement and turn calibration. The original pickup zones, synthetic vision and display-only arcs described below apply to SCRIPTED mode.

This is a logic simulator for team 30450. The timing models drive the devices seen by the robot. None of the measurements here write back to the robot's configuration. The [run guide](README.md) lists overrides.

## Driver practice

The source is `cad/3_tip.MOV`, 155.155 s at about 29.97 fps. The five shot-spacing measurements below use this practice run. The impact checks use two separate playoff recordings.

### How fast did four pieces leave?

I tracked rising yellow objects in the 4,653 decoded frames and checked the bursts visually. The event is the first visible frame of each rising track at the shooter. Each timestamp is uncertain by at least a frame (about 33 ms). Occlusion and differences in exit speed can add more error. These are five clear groups of four, excluding isolated shots and obscured groups.

| Burst | First visible frames in clip seconds | Gaps in seconds | First to fourth |
|---|---|---|---|
| 1 | 5.668, 5.802, 6.268, 6.368 | 0.13, 0.47, 0.10 | 0.70 s |
| 2 | 35.178, 35.278, 35.680, 35.880 | 0.10, 0.40, 0.20 | 0.70 s |
| **3** | **61.388, 61.555, 61.955, 62.255** | **0.17, 0.40, 0.30** | **0.87 s** |
| 4 | 100.302, 100.602, 100.735, 101.302 | 0.30, 0.13, 0.57 | 1.00 s |
| 5 | 115.707, 116.208, 116.508, 116.808 | 0.50, 0.30, 0.30 | 1.10 s |

Burst 3 has the median span. [FeedTiming](src/biobuzz/FeedTiming.java) uses its three gaps by default. The camera cannot show when the trigger was commanded or when a piece cleared the planned exit beam. The initial delay uses the team's estimate of 0.7 s divided by four. Continuous feed already at 2,380 ticks/s therefore produces simulated exits at roughly 0.175, 0.342, 0.742 and 1.042 s. The roller response adds about 35 ms from rest. Picking up a new piece or emptying the queue starts a new sequence.

Practice gaps can include pauses for aiming or speed recovery. A controller that also pauses the trigger can increase the elapsed time again. Compare with `-Dbiobuzz.feedSeconds=0.7` for evenly spaced continuous feeds. Measure trigger command, actual velocity and exit beam together to isolate mechanical transport time.

### What else can be inferred?

- **Turret motion.** At approximately 31.31, 31.50, 31.70 and 31.90 s, the blue U-shaped housing rotates relative to the silver chassis plate. I estimated the change by expressing the two housing edges in the axes of the plate, scaling by its approximate 215 by 268 mm dimensions. The two edge estimates give about 90–117° over the first 0.38 s and 120–142° over the full 0.58 s. The faster segment suggests about **270°/s** in motion. A loaded cap of 310°/s allows some headroom. Motion blur, perspective, differing heights and unknown commanded power limit accuracy. These are estimates of changes in angle, with no absolute zero inferred from the clip.
- **Flight.** In burst 2 the four tracks reached their highest positions in the image near 35.68, 35.78, 36.18 and 36.38 s, roughly 0.50 s after first visibility. That is time to an image peak. It does not establish the time to the hive, launch speed or angle. Level 2 leaves the team's shooting table and `shotTime` intact.
- **Flywheel audio.** Short overlapping spectra of the practice audio show harmonics with a spacing near 47–48 Hz before bursts 2, 3 and 4 (around 34.9, 60.9 and 99.9 s). If this is one cycle per motor revolution, it corresponds to about 1,310–1,345 encoder ticks/s at 28 ticks/rev, consistent with the low end of the team's table. Other motors were active. The signal does not isolate a reliable spin-up interval, per-shot RPM drop or recovery time. No audio-derived motor constant is applied.
- **Intake and ramp.** The view often hides the mouth behind the chassis, field structures or foreground objects. I could not identify four consecutive funnel crossings or a clean start and finish of the revised ramp stroke. Intake uses the requested 1.5 s for four. The team's 0.7 s software wait remains unchanged. The simulator uses provisional travel times of 1.05 s down and 0.95 s up to test slower deployment.

## Level 2 tuning assumptions

The [editable inputs](tuning.properties) set physical behavior independently of competition gains. These are starting values for logic tests. The practice clip and the descriptions of competition behavior leave the actual delays, electrical resistance and transfer efficiency uncertain.

- **Turret.** Average the two servo commands, delay changes by 35 ms and remove a 0.018 deadband. Scale the remaining range to 0–1 and multiply by 860°/s. Cap the requested speed at 310°/s. Velocity closes 63% of the gap to the request in 90 ms. The axis coasts as power falls, reverses gradually and stops at the physical limits. This response lets the real feedback loop overshoot or oscillate. There is no programmed oscillation. A 90° closed-loop move includes corrections and deceleration, so dividing 90 by the cap understates its duration.
- **Wrong aim.** The optional one-time encoder shift is measured from cumulative shaft travel. It lasts until the simulator resets the axis. Re-zeroing in the controller can compensate for the shift. Actual shots use physical yaw throughout. The fault tests one hypothesis. A wrong target or bad field pose can also cause a miss. The `readyButOff` check compares to the controller's active target using the team's shooting tolerance.
- **Drivetrain.** The independent FTCodeSim settings use a 12 V reference. The earlier 13 V reference reduced attainable speed at the former fixed supply of 12 V. Speed, acceleration and turn settings are simulator estimates. Brake coefficients and natural deceleration come from the team's Pedro configuration. A faster simulated drivetrain can expose overshoot when the controller's expected speeds differ.
- **Ramp and rollers.** The linked arms accelerate and brake through each stroke. A reversal first slows the arm before it moves in the new direction. Pickup at a flower requires both down commands and full extension. The 35 ms roller response affects beam timing, including brief continued transport after a stop. Velocity requests are capped by available voltage.
- **Battery.** Each motor contributes a load estimate from power and speed relative to free speed. Add 1 A base load and estimated servo effort. The voltage approaches rested voltage minus current times resistance, with 45 ms sag and 220 ms recovery time constants and an 8 V model floor. Drive and motor speed use this same voltage. Servos use a regulated supply approximation. Voltage over a full match, motor heat, battery chemistry and hub resets are outside this approximation.
- **Flywheel.** Six solid discs contribute about 0.000675 kg·m². The wheel and rotor add an estimated 0.000070 kg·m². The response time scales with total inertia. At 1,400 ticks/s (3,000 RPM), the reference shot removes the energy equivalent of a 40 RPM dip. Doubling the transfer factor would quadruple the energy removed at the same wheel speed. The model bounds the loss by the available wheel energy. Effective compression is a tunable coupling factor, independent of actual tubing geometry.

## CAD landmarks

The assembly files are `cad/SFRBIOBUZZmain_lazy.glb` and `cad/SFRBIOBUZZ-main_lazy_step.step`. The STEP export is AP242 in millimeters. The numbers below use GLB vertices after applying assembly transforms and converting to millimeters. Node numbers refer to this export. Reference pollen and loose components were excluded from the floor, opening and pivot measurements. The team's top view sets forward along −Y, left along +X and up along +Z. The exported shooter is turned sideways relative to the chassis. Hall zero follows the team's forward reference.

| Landmark | Measurement | Level 2 use |
|---|---|---|
| Inner faces of intake plates, nodes 192 and 242 | X from −131.0 to 123.66 mm, about **10.03 in** apart | Half-width plus a 1.4 in ball radius for lateral overlap. Compression and the revised funnel are unknown. |
| Center of the 145-tooth gear, node 1042 | X −3.61, Y 110.18 mm. Wheel-center midpoint near X −3.67, Y 59.3 mm | About **2.0 in aft** for the logged turret pose and animated pivot. The team's 2.5 in shooter offset uses a Pedro reference and may include a different point. |
| Tire contact, node 512 | Z about −21.86 mm | Approximate ground datum |
| 72 mm flywheel, node 1044 | Center Z 277.05 mm, **11.77 in above ground** | Approximate release height for the visual trajectory |
| Compression guide, node 1003 | Top Z 263.06 mm, **11.22 in above ground** | Lip height. The actual center of the departing pollen still needs measurement. |

A tangent perpendicular to the line from the wheel center (X −55.27, Z 277.05 mm) to the inner guide shoulder (X 18.51, Z 258.96 mm) suggests about **76° above horizontal**. Compression, contact location and slip can change that angle. Level 2 makes no scoring prediction. The camera pitch and the new beam positions remain unverified.

## Shooting and collision checks, 22 December

- **Real shooting.** In `3_tip.MOV`, bursts near 35.6–36.5 s and 61.9–63.0 s show balls passing well above the lip, with variation. The oblique shot gives a visual target. It does not establish a precise release speed or success rate.
- **Launch comparison.** From the 08:32:49 SingleController_BASIC log, 72 launches were roughly aligned with a raised cell. The same launch positions, pitch, speed samples and aim were tested in isolation against an initially empty cell, reflecting the approach to a common side. The comparison excludes movement inherited from the robot and previously scored pieces. Changing the wheel speed fraction from 0.460 to 0.488 moved the median ball center at the opening plane from 43.5 to 168.1 mm above its sloped floor. Half the peak height is 177.8 mm. The number below 36 mm dropped from 30 to 9. Four were above 320 mm. These are geometric crossing checks, independent of actual scores. Keep `compression=1` for this baseline.
- **Near wall.** In the supplied 1.10.52 PM recording of playoff 6, the rail near the hit shifted about 8 image pixels between 4.05 and 4.22 s while the far rail stayed nearly fixed. It first returned near baseline by 4.38 s. Another excursion peaked near 8.71–8.76 s. One spring mode per side moves its center panel and pivots its two neighbors. At 2 m/s the simulated center hit peaks at about 40 mm after 0.08 s and first returns close to rest about 0.20 s after contact. Effective moving mass 20 kg, 6000 N/m per seam and chassis restitution 0.44 are estimates. The reference view includes a second pushing robot, perspective and occlusions. The simulator runs one robot.
- **Hive.** The 1.12.30 PM recording shows contact near the support and additional balls entering the raised blue cell. Its lower rim starts a sustained descent at about 5.5 s and arrives around 8.0 s. The later portion is quicker. The nominal eight-pollen fixture takes about 2.5 s from placement. A 1 m/s frame hit releases a held eight-pollen fixture and completes its tip in about 2.1 s. The exact load, impulse and proportion due to new balls are unknown. The simulated arm uses an estimated 0.38 kg m² inertia. Each bearing rotates on the shared support. Compliance at the end stop can produce a small rebound.
- **Shared support and flower mounts.** In `20261031-1814-54.1070181.mp4` the white robot contacts one leg from the side around 1.3 s. The support moves, independently of the tipping arms. Around 2.9–3.4 s the left flower gives with the wall. We model a centered support with yaw compliance and a pivoting bracket on each wall. The support spring of 8500 N m/rad and flower spring of 950 N m/rad are estimates. The single view does not establish exact travel, inertia or stiffness. In isolated 2 m/s approaches to each empty flower, the simulation produced about 42 mm of panel travel and 4° of peak lean. The brackets settled after the robot stopped pushing.
- **Driver Station.** The team reported a roughly 0.4 s display interval and values such as 1480, 1500 and 1520. The TeleOp labels those values in ticks/s. With 28 ticks/rev, a step of 20 ticks/s corresponds to about 43 RPM. The encoder uses nearest-step rounding, an approximation of the observed resolution. The display takes the latest complete telemetry frame. The interval does not apply to the velocity controller.
- **Bounce and lighting.** Balls rolling and rebounding in the clips provide a qualitative check. A single oblique view with simultaneous contacts does not give an independent coefficient of restitution for each material. The floor and roll settings remain estimates. The bright patches around the lenses and on the tiles in practice motivated the simulated lens cores, halos and colored spill. The stock viewer renders those as geometry.

## Frame contact and lighting, 23 December

- In the 9.38.33 AM recording of NorCal San Jose Playoff 6, 30450 reaches the near left foot around 7.7 s. The red assembly moves slowly at first, then rolls over near 10–11 s. In the 9.39.31 AM recording, a robot comes alongside the far support around 3–4 s and the blue cell descends around 5–7.5 s. Additional shots and other robots are visible. The four or five pollen example is the driver's observation. The clips do not isolate the load or impact force.
- The FTC V1 frame mesh puts the end of each foot 494.7 mm from field center along X. The previous box extended to 514.75 mm. Each leg is 25.4 mm square and leans inward to the top block. The new colliders include the folded lip, end brackets, top bar and two signs. The chassis is still a 406.4 mm square box, so protrusions and individual wheels remain approximations.
- The response uses the component of momentum lost along actual frame contact normals, after subtracting the drive contribution. The estimated coupling increases smoothly between 1.02 and 1.55 m/s. A lateral jolt rocks the arm away from its stop. The far bearing gets 55% of the shock. The model caps the nominal impulse at 0.212 N m s before applying `hiveImpactScale`. No particular load triggers a scripted tip.
- Only an end stop can hold a miscalibrated arm. Inside the swing, physics sleep is disabled and sliding friction fades near zero speed. After 180 ms almost stationary between stops, a small resolving torque follows the net gravity moment, including settled pieces in both cells. An exact balance favors the last stop. This is a simulator correction for a numerical stall.
- In the 9.40.31 AM Australia recording the frame casts several overlapping shadows, especially at 0, 12.5 and 62.5 s. The software cameras use three white lights at 4 m matching the desktop FTC lighting positions, with inverse-square falloff, diffuse fill and filtered shadow maps. The model estimates illumination and omits colored venue lighting. It shades panels at their centers and the floor by position. AdvantageScope uses its own Cinematic renderer. The generated robot assets reserve the final mesh slot where needed because the installed desktop renderer excludes it from shadow casting.

## Playoff 6 landing and flower contact, 23 December

In the 1.21.07 PM recording, the red nectar is still grouped at 4.95 s. At about 5.12 s it reaches the tiles, rises by 5.28 s and returns near the floor by 5.62 s. The yellow pollen follows distinctly different paths. The robot is near the drop, so the camera angle and possible contact make an exact rebound measurement uncertain. The clip establishes the order of motion and spread. The following values are simulator estimates.

- `floorBounce=0.55` gives slightly more lift than 0.50. For oblique impacts faster than 1 m/s downward, the solver first resolves tile friction, spin and normal restitution. A seeded rotation of the outgoing velocity then varies the direction. It cannot increase speed or loft. The default maximum deflection is about 21° for pollen and 10° for nectar. A clean vertical drop without spin stays vertical. `floorScatter=0` disables this approximation.
- In a three-nectar, three-pollen red hive discharge, the lateral span 0.85 s after the first piece came within 75 mm of the floor was 0.64–0.81 m across seeds 1, 7, 23 and 41. The earlier smooth-sphere run stayed at 0.415 m. These are simulation results.
- The side-impact fixture drives at 2 m/s along a wall with the chassis center 148 mm inboard of the flower center. Insufficient constraint iterations between the bracket and panel produced a 2.57 m/s backward speed. Ten inner solver passes near a flower, a 0.14 restitution cap and more bracket damping brought this to 0.12 m/s. The chassis can yaw and the wall still flexes. The clip does not provide a measured chassis rebound speed.

## Floodlight assumptions

The two 40 mm diffusers point along the sloped intake cover normal. The viewer uses a spotlight and diffuse point source at each lens. Cinematic casts direct beam shadows, and Standard keeps colored lighting without shadow maps. The sensor renderer independently uses two beam depth maps, surface angle, distance falloff and tile spill. Lamp power, spectra, exposure and material gloss are visual estimates. This is not photometric calibration.

## Level 3 contact assumptions

The BRIDGE helper integrates field collisions and ball flight. The funnel uses a planar approximation of the current guides, with a 71 mm diameter, 80 mm throat and 52° walls. Ball centers and velocities advance in steps of at most 5 ms. The guides constrain the ball centers. A simultaneous pair can arch across the opening when the stagger and wall angle fit the friction limit. Individual roller deformation and a new funnel mesh would need new measurements. The 8 mm exposed cap is an estimate from the driver’s description. Measure from the front edge of the 406.4 mm chassis.

A miscalibrated hinge holds at a stop. The load moment uses settled pieces in both cells, their masses and their horizontal distances from the bearing. The extra 0.13 N m for 150 ms and 7 N s support impulse for release are estimates. The 5% setting controls the chance of a calibration fault per hinge at match start. The calibrated reference loads are exercised in `physics/test/hive.test.mjs`.

## Visual approximations and the earlier SCRIPTED fallback

- The chassis uses the center between the wheels as its origin. In the exported shooter, +X becomes forward at Hall zero. The static model excludes node 60, three named pollen instances, two halves of a fourth pollen and two off-robot compression samples. The mounted 4.5 mm guide remains.
- The ramp mirrors one CAD arm and inverts the lip about its mounting line. The 102° stroke is an estimate from lowered CAD to a raised pose like the practice clip. Both sides move together. The revised shape, tubing, intake wheels and six discs are approximations. The rollers use direct motor rotation, with the last roller reversed. Marks help show shaft phase.
- SCRIPTED uses 24 collectible pollen in six zones and 16 sideline positions. Preloads come out of the starting side's rack. The field's static Nectar positions stay visible. PARK and GARDEN inject ideal tag data into HiveVision. In this fallback the rendered hive stays fixed.
- In SCRIPTED mode pollen follows an approximate path along the funnel, tied to pickup, feed and reverse progress. A release begins at flywheel center height about 20 mm ahead of the pivot. The 72 mm wheel at 1,400 ticks/s has a rim speed near 11.3 m/s. Multiplying by 0.488 and the compression setting gives about 5.5 m/s at baseline. The CAD-based 76° elevation gives a rise time near the observed half second. The projectile inherits chassis translation and rotation plus the muzzle's motion around the turret. Gravity and quadratic drag act until floor contact. The nominal drag coefficient of 0.035 per metre is provisional. Changes to the turret after release cannot steer a shot. There is no aim correction, hive collision, bounce, score detection or recovery of spent pieces. Pollen can visibly overlap field geometry or the intake. These arcs are for checking logic and timing.
- Bench mode supplies unlimited pieces and retains the last 40 released pieces for display. EMPTY disables pickups. A disconnected beam affects only the controller's view of the physical events.

## Hardware and field inputs

| Item | Input and limits |
|---|---|
| Drive | Four team-reported 435 RPM motors. Uses FTCodeSim mecanum dynamics and Pinpoint with independent speed and acceleration estimates. The nominal 16 in collision box does not expand with the ramp. |
| Turret | Two continuous Axon MAX commands drive one axis. Hall at 0°, assumed ±0.75° detection. The team's gear and encoder constants set ticks/degree and travel limits. The intake motor port exposes the turret encoder with the sign expected by the robot. |
| Flywheel | Team-reported 1:1 drive, 72 mm Rhino wheel and six 60 mm steel disks at about 250 g each. The [goBILDA 6,000 RPM motor](https://www.gobilda.com/5203-series-yellow-jacket-motor-1-1-ratio-24mm-length-8mm-rex-shaft-6000-rpm-3-3-5v-encoder/) supplies the nominal 28 ticks/rev. A first-order motor response approximates 2 s to 1,400 ticks/s at 12 V full power. The estimated 40 RPM shot drop equals 18.7 ticks/s. Recovery depends on the actual controller. |
| Intake and trigger | Both modeled as [goBILDA 1,150 RPM motors](https://www.gobilda.com/5202-series-yellow-jacket-planetary-gear-motor-5-2-1-ratio-24mm-length-6mm-d-shaft-1150-rpm-36mm-gearbox-3-3-5v-encoder/) at 145.1 ticks/rev. The trigger model is provisional. Timing stands in for the Gecko intake, tubing, mixed trigger wheels and final Gecko compression. |
| Ramps and gate | Both ramp servos must reach the team's lowered commands. The inverted shape and one-sided CAD are abstracted into a deployment fraction. The old gate name resolves for SDK compatibility. It never impedes flow. |
| Storage and lights | Four internal pieces. Each planned funnel or trigger-exit crossing creates an assumed 55 ms low pulse. The old mouth input stays clear. The robot owns its debounce, color commands and count. BRIDGE mode adds two visible mouth positions. A one-time pickup jam is optional. The two front lights follow the servo output. |
| Power and mass | Rested supply 12.8 V and effective resistance 0.065 Ω. The team estimated 13.5 V charged and 10 or 9.5 V loaded. Use `volts` for a fixed operating point. The roughly 35 lb chassis estimate remains unverified. |
| Vision | SCRIPTED mode uses synthetic PARK, GARDEN or missing observations. BRIDGE mode uses the simulated camera mounts and can decode rendered frames. |

The [FIRST BIOBUZZ manual §9.8](https://ftc-resources.firstinspires.org/ftc/game/manual/#page=74) gives a nominal 2.8 in POLLEN diameter. The [field setup in §10.3.1](https://ftc-resources.firstinspires.org/ftc/game/manual/#page=83) informs the four pieces per flower or garden. [PollenField](src/biobuzz/PollenField.java) uses approximate finite pickup zones in the team's 141.5 in frame, with 5–13 in forward reach and roughly 45° heading tolerance. The model omits loose pieces and hive redistribution.

## Most useful measurements for the next level

1. Log one turret sweep in each direction with time, both powers, encoder count and Hall state. Include part-power and full-power motion to measure how speed scales.
2. Record flywheel power, encoder ticks/s, battery voltage, trigger target and both beam states on one clock during a four-piece feed. Start from rest and include the recovery. A 10 ms sample interval would resolve the modeled pulses.
3. Record a side view with a scale at the exit and a view of the revised intake. Show a complete collection and ramp deployment. This can establish actual exit geometry and separate approach time from transport time.
