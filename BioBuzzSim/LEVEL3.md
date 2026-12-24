# BioBuzzSim Level 3 handoff

The simulator lives entirely in `BioBuzzSim/`. The student owns the competition code. The green desktop station uses Jacob's FTCodeSim lifecycle and keeps the existing AdvantageScope layout. The working robot repository and the [shared simulator repository](https://github.com/sharpfacerobotics/BioBuzzSim-SFR) are separate.

## First run

On this Mac, use **BioBuzz Sim** or **BioBuzz Auto** with `viewer=true` for automatic colored lighting or `viewer=false` to skip launching the local viewer. Relaunch after editing [tuning.properties](tuning.properties). The installed SFR BioBuzz Sim model has both moving hives, their shared support, four wall-mounted flowers, twelve wall panels and the brighter floodlights. Reopen AdvantageScope once. For preselection and controller input see the [station guide](README.md#driver-station).

On another Mac, put the simulator folder beside TeamCode. Install Node.js 24 and the 2026–27 FTC V1 AdvantageScope field. From the robot project root run

```sh
./BioBuzzSim/run setup
python3 BioBuzzSim/assets/build_field.py --install
./BioBuzzSim/run test --full
./BioBuzzSim/run contact
```

Use Cinematic 3D rendering for moving shadows. The simulator camera images use their own lighting even on battery. Open the local viewer with [Floodlights.command](Floodlights.command) and load the new `sim-logs/Contact_4_*.rlog`. The field generator uses the bundled 23-component robot and the installed stock field to build a local override and 42-component robot. It leaves the stock field and saved layout intact. The existing game-piece sources hide the stationary hives, support, panels and flowers. Old logs with game pieces may lack some of those assemblies. See the [README](README.md) for the source list.

For sharing, include the simulator source, helper lockfiles, documentation, tuning, executable launcher, Gradle script and assets. Exclude the robot project, runtime, dependencies, build directory, CAD, footage, local layout snapshots and replays. Keep the launcher executable.

## Check a jam and a tip

`./BioBuzzSim/run contact -Dbiobuzz.intakeRow=4` runs an isolated, fixed-step experiment. Use 1, 2, 3 or 4. It sets a four-piece preload and eight pollen in the red hive, enables poor calibration and places the selected row against the rollers. The rig drives the motors directly. It uses a sparse world and fixed test settings so Auto, cameras and local tuning edits do not decide this test.

| Time in the four-ball replay | What to inspect |
|---|---|
| 0.0–0.8 s | The loaded red hive waits at its initial stop. Four balls touch the intake. |
| 0.8–1.1 s | The rollers grip a pair. The pair wedges near the throat. The queue beam stays clear. |
| 2.2–2.5 s | The intake reverses and releases the pair. |
| 3.4–4.1 s | The robot drives into the support. Both bearings move with the twisting support. The red arm releases. |
| About 5.3 s | The red arm arrives at the other stop. The tip counter advances once. |
| 8.98–9.3 s | The rail bows outward about 18 mm and the flower moves with it. The chassis recoils. |
| 9.65–11.5 s | The robot backs off and the panels return to rest. |

The one-ball replay shows the fifth ball with approximately 8 mm outside the front edge. For driver practice in the normal FIELD world, `intakeRow=1` through `4` moves existing rack balls to X = 1 m, centered on Y = −1 m. Approach along +X. Restore zero for normal staging. Set `hiveStuckPercent=100` to exercise both faulty hinges, or 0 to disable that fault. Seed 7 with the supplied 5% setting selects the blue hinge.

### Four or five pollen

Use `./BioBuzzSim/run contact -Dbiobuzz.ramPollen=4` or `5` for a calibrated hive and an unobstructed approach. At the default settings the recorded contact was at 4.08 s. Four pollen finished tipping at 6.33 s and five at 5.90 s. The corresponding slow-push tests held. See [calibration](CALIBRATION.md#frame-contact-and-lighting-23-december) for what was observed and what was estimated.

## Model and signals

The following keys sit under `RealOutputs/BioBuzz`.

- **Driver Station.** Voltage and telemetry refresh about every 400 ms. The OpMode reads the flywheel encoder in steps of 20 ticks/s. Compare `Flywheel/measuredTicksPerSec` against `Flywheel/ticksPerSec` in AdvantageScope. Use `stationRefreshMs` and `flywheelStepTicksPerSec` in `tuning.properties` to tune each behavior independently.
- **Hives.** Each hinge gets one calibration per match. A faulty hinge holds at either stop when the usual tipping load is reached. Sustained excess gravity torque or a hard frame hit releases it. Rapier determines the resulting swing. The counter advances near the opposite stop, at 99% of travel. Watch `Physics/redHiveMiscalibrated`, `redHiveStuck`, `redHiveDegrees`, `redTips` and their blue equivalents. `Physics/hiveFrameImpulseNs` records the support impulse. The shared support twists with off-center impacts and returns under spring torque. Both bearings, baskets and tag poses follow it. Watch `Physics/hiveFrameYawDegrees` and tune `frameSpring`.
- **Intake.** `Intake/contacts` and `peakContacts` measure external roller contacts before the capacity check. `Physics/mouth` counts up to two waiting pieces. `Storage/physical` counts four internal positions. The queue beam pulses on completed transfer. Ball centers and velocities advance inside two tapered guides. Only pieces gripped together can wedge, including with `jamOnPickup`. A jam persists until sustained reverse. A partially transferred ball backs out along the pickup path. Track `Intake/jammed` and `Intake/jams`.
- **Flowers.** A wall can carry a flower sideways even when the robot misses its posts. A direct hit also bends the bracket and pushes its wall. Watch `Physics/flowerPoses` and tune `flowerSpring`. The bottom ball carries the weight of the touching stack. Off-center approaches and angled engagement reduce grip. The lowered ramp gives the stack a vertical impulse based on entry speed. Ramp motion accelerates and brakes through reversals.
- **Drive.** The simulated motor commands run through Jacob's mecanum dynamics. Four wheel contacts share traction between turning and translation. Their estimated static and sliding grip coefficients are 0.9 and 0.7. `robotMassKg` affects motor acceleration, yaw inertia and impact force. Keep `driveTurnBrake` independent of turret tuning. See `Physics/wheelsSlipping`, `pushNewtons` and `Drive/turnDegPerSec`.
- **Shooting.** The turret and flywheel have breakaway and running friction. The reference wheel hold power is 0.70 at 1,400 ticks/s and 12.5 V. Seeded feed, speed and pitch variation act on the actual launch state. Pollen has gravity, drag, spin, collision response and rolling resistance. `Trigger/lastExitErrorDegrees` helps separate physical turret error from range variation.
- **Animation.** Zero-based component indices 0–8 cover the turret, ramp and rollers, 9–12 the mecanum wheels, 13–22 the two PWM floodlights' color variants, 23–24 the blue and red hives, 25–36 the wall panels, 37 the support and 38–41 the four flowers. The wheel rollers spin with the wheel assembly. The enhanced viewer replaces the translucent sheets with moving light sources and softens specular highlights. The cameras shade incoming images using the same PWM colors before running detection. The stock app keeps its fallback sheets. Watch `Physics/wallFlexMm` for deformation.
- **Scoring.** `Score/Red` and `Score/Blue` project end-of-period points for one simulated robot. Auto robot points carry forward into the next TeleOp. Current pieces in the garden, flowers and upward cell plus parking affect TeleOp projections. No penalties, legal-entry checks, other robots, ranking points or human players are included.

## Verification and limits

The floodlight and floor-contact update passed 73 Java, 80 physics and 36 camera checks. The side-impact drill covers all four flowers. The hive unload test compares smooth and scattered landings with a fixed seed. The desktop checks cover live RLOG, viewer opt-out, and Cinematic and Standard playback. See [calibration notes](CALIBRATION.md) for the clip comparison.

Earlier on 23 December 2026 the simulator passed 72 Java, 78 physics and 32 camera checks. Run `./BioBuzzSim/run test --full` from the project root and `npm test` from both helper folders. The eight-pollen contact drill still exercised jam clearing and a miscalibrated hinge. Its red arm tipped once at 5.29 s. The attached flower moved with the wall at 9.02 s. The four- and five-pollen ram drills each scored exactly one red tip.

A seed-7 Parallel Auto Inside Blue run finished after 23.66 s. It collected eight and fired eight. One launch occurred before the turret reported ready. All three loaded end-stop detections occurred at 0° as balls settled. The blue hive completed its tip at 16.98 s in the log. The Limelight and webcam produced 465 and 404 frames respectively.

The previous live station test verified the timed handoff to SingleController_BASIC and ran BeamBreakTest. Test two physical controllers on the driver laptop.

An earlier seed-1 Blue Auto comparison used the same working-tree competition sources with the pre-change and updated simulators. Both collected four, fired four and recorded no blue tip. Those outcomes depend on the current robot logic. The controlled tests independently exercise both calibrated and poorly calibrated hinges under the reference loads.

The guide surfaces, ball compression, release torque, grip coefficients, robot mass and camera mounts are estimates. The mouth uses planar contacts and the internal queue follows a path. Flexible tubing, a deforming funnel, independent suspension, chassis pitch and roll are outside this model. Check stopping distance, beam timing at different offsets, fifth-ball exposure, jam frequency, turret reversals, shot dispersion and battery sag against real runs before using scores as performance predictions. See [calibration notes](CALIBRATION.md).
