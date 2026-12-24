# BioBuzzSim · Team 30450

Level 3 runs the team's competition Java on FTCodeSim 0.3.1-beta. The robot sees FTC motor, servo, voltage, Limelight and sensor interfaces. Mechanism state advances from motor and servo commands. The robot's own controllers decide when to aim, collect, fire and stop.

See the [Level 3 handoff](LEVEL3.md) for the changes, verification, scoring assumptions and remaining work. On a new Mac with the 2026–27 FTC V1 field installed, run `python3 BioBuzzSim/assets/build_field.py --install` from the project root and restart AdvantageScope. The script creates a local field override and adds the two hinges to the packaged robot. Keep the existing layout.

## Run from Android Studio

Use the green Run button with one of the two shared Gradle configurations in `.run/`. Run one at a time because they share RLOG port 5800.

- **BioBuzz Sim** opens the green Driver Station mock. Select an Auto or TeleOp and press **INIT**. The enhanced viewer connects to the simulator automatically. Press the **play triangle** when ready. Use this configuration for choosing routines and controlling the start time.
- **BioBuzz Auto** starts ParallelAutoInsideBlue immediately after compilation, streams live and saves a replay. The enhanced viewer starts with Auto. The replay includes the start even if 3D assets take a few seconds to load. To choose a different class, append e.g. `-Dbiobuzz.auto=ParallelAutoInsideRed` in its Gradle arguments.

**Choose the viewer** in [tuning.properties](tuning.properties). Both macOS Run buttons use `viewer=true` by default. Set `viewer=false` to run without opening the enhanced viewer. For a single launch use `-Dbiobuzz.viewer=false` or `-Dbiobuzz.viewer=true`. This leaves the physics, camera frames, live stream and log files enabled. An already running viewer can reconnect until you quit it.

Both load [tuning.properties](tuning.properties) once at launch. Save the file, stop the running configuration and run it again. Starting a new OpMode in an already open Driver Station keeps the old settings. Jacob's original `SimTest.test` remains independent. If the configurations are missing, reopen the project.

## Driver Station

Use **BioBuzz Sim** or `./BioBuzzSim/run live` from the project root. The green window runs in the desktop JVM with FTCodeSim's OpMode lifecycle, hardware updates and RLOG. It uses the Driver Hub landscape layout. The network name, channel, ping and DS battery are display values for a local simulation. The displayed robot voltage and telemetry refresh together about every 400 ms. The smaller voltage is the minimum sampled since INIT, including dips between display updates. Controls, timers, physics and logs keep running at their own rates.

`SingleController_BASIC` shows flywheel speed in encoder ticks/s. The simulated encoder reports steps of 20 ticks/s, so 1489 reads 1480 and 1491 reads 1500. This is the feedback the OpMode uses. Wheel energy and ball flight use the continuous shaft speed. Set either `stationRefreshMs` or `flywheelStepTicksPerSec` to zero to turn off that approximation for diagnostics.

1. Click the left triangle for Autonomous or the right one for TeleOp. Scroll with the wheel, drag the list, or use the arrow keys and Enter. Escape dismisses a popup. The station scans the whole compiled `org.firstinspires.ftc.teamcode` package tree, including tests and tuners. It follows FTCodeSim's annotation registry and skips disabled and abstract classes. An OpMode can still depend on hardware or Android services the simulator does not implement.
2. After selecting an Auto, use the tray at lower left to preselect a TeleOp. Tap again to clear it. **⋮ → Settings → Op Mode Auto Queue** controls automatic preselection from `@Autonomous(preselectTeleOp="...")`. Use the TeleOp display name. The setting defaults to on each launch. Manual selection works with automatic selection off.
3. Press INIT and then play. The small square cancels during initialization. The large square or Escape stops a run. The switch toggles a 30-second Auto or 120-second TeleOp limit before play. The separate practice timer runs for 2:30.
4. An Auto that finishes itself or hits the enabled timer loads the queued TeleOp and waits for INIT. Manual stop cancels the handoff. This follows [FIRST's preselection rules](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/auto_load_opmode/auto-load-opmode.html).
5. Connect gamepads in User 1 and User 2 order. With no first controller, use Jacob's keyboard mapping. WASD and IJKL are sticks, U/O are triggers, Q/E are bumpers and the arrows are the D-pad. Focus loss releases keyboard input. Scroll on the telemetry panel to read long output.

The overflow menu provides simulator settings, status, local connection details and exit. The configuration, programming and inspection pages describe the simulated robot. They do not configure a physical hub. The station uses the [libGDX Jamepad build](https://central.sonatype.com/artifact/com.badlogicgames.jamepad/jamepad/2.30.0.0) for native Apple Silicon support. Leave Gradle online for the first build on a new computer. Standard SDL controller mappings are built in. Optional custom mappings go in `gamecontrollerdb.txt`.

## Tune Level 3

Edit **[BioBuzzSim/tuning.properties](tuning.properties)**. Keep one value per line. The run console prints the applied settings. A Gradle argument such as `-Dbiobuzz.turretRate=760` takes precedence for that launch. Remove old overrides from your run arguments if a file edit seems to do nothing. The existing AdvantageScope layout works with the Level 3 asset.

| What you see | First change to try |
|---|---|
| Turret tracks too quickly | Reduce `turretRate` from 860 to 760. This scales partial-power motion. For fast unwinds lower the separate `turretMax` cap from 310 to 280 degrees/s. |
| Turret stops too cleanly | Raise `turretResponseMs` from 90 to 115 for more coasting. Raise `turretDelayMs` from 35 to 50 for later corrections. Test each independently. |
| Turret holds the wrong angle | Set `encoderSlipDegrees=10` and `slipAfterDegrees=45` for a repeatable sensor fault. Restore `encoderSlipDegrees=0` afterwards. |
| Drive is slow | Increase `driveAccel` for short runs, `driveForward` or `driveStrafe` for long ones. Check `Battery/volts` for load effects. |
| Chassis coasts past a turn | Raise `driveTurnBrake` from 16 toward 20. Try 0 to compare the original braking. |
| Intake needs a jam test | Run `./BioBuzzSim/run contact` to see a four-ball jam and reverse. Use `intakeRow=4` for a practice row in live FIELD mode. |
| Chassis turns slowly | Increase `driveTurn` for sustained rotation or `driveTurnAccel` for the initial turn. |
| Ramp moves too quickly | Increase `rampDownSeconds` or `rampUpSeconds`. A simulated flower becomes available only when fully down. |
| Shots fall short | Check actual flywheel speed first. Raise `compression` slightly for more transfer. Compare `Trigger/lastExitMetersPerSec` and the RPM dip. |

### Check turret behavior in three seconds of simulation

Run from the repository root. These commands use the current competition turret controller with simulated inputs and print the results in the terminal. They leave the settings file alone.

```sh
./BioBuzzSim/run tune
./BioBuzzSim/run tune -Dbiobuzz.encoderSlipDegrees=10 -Dbiobuzz.slipAfterDegrees=45
```

The bench starts on the Hall switch, holds a 90° target for two seconds, then sweeps the target toward 150° at 60°/s for one second. Compare **controller ready** with the first time the physical shaft gets within 1°. The hold range covers the final half second at 90°. Positive lag means the shaft trails the moving target. Timing varies a little with the FTC clock. For the full path, use BioBuzz Auto or BioBuzz Sim.

The fault adds an offset to the encoder after the chosen **total distance turned**, counting both directions. It leaves the Hall sensor, 3D model and release direction tied to the physical shaft. It is an experiment for a possible failure mode. A wrong controller target or robot pose can also produce a miss even when tracking error is zero. See [calibration notes](CALIBRATION.md).

## Colored floodlights and the local viewer

The macOS [launcher](Floodlights.command) runs a separate AdvantageScope 26.0.2 desktop copy. On first use it reads the installed app in `/Applications` and uses npm to install Electron 39.2.7 under `.tools`. Run `./BioBuzzSim/Floodlights.command` to open it separately, or pass an absolute path to an RLOG file. Quit the viewer with Command-Q and launch again after changing the renderer. It reuses its existing instance on repeated runs.

The viewer copies preferences and layout once. It fills an empty default FRC 3D tab with the BioBuzz sources when the profile has no configured 3D sources. It keeps its own state under `build/lit-profile`. Leave your stock app, assets and layout in place. For diagnostics see `build/floodlights.log`. The integration checks the installed version and bundle structure. A different AdvantageScope release may require an update to [the builder](assets/build_lit_viewer.py). The local viewer targets RLOG. Use the regular app for compressed WPILOG, Hoot and video downloads.

Both front lamps follow logged component poses, including older replays with those poses. The viewer lights nearby surfaces with a broad beam and diffuse spill, uses a matte finish on game pieces and structures, and renders beam shadows in Cinematic. [Lamp settings](camera/floodlights.mjs) control the ten colors, beam intensity, range, spread and spill. After tuning, quit and relaunch. The official app retains the original translucent glow.

## See the animation in AdvantageScope

The **SFR BioBuzz Sim** asset lives alongside the existing models on this Mac. The launcher leaves the saved UI alone. No CAD reimport is needed.

For real moving shadows, choose **Cinematic** in AdvantageScope’s 3D graphics preferences. The recommended setting on this Mac is Cinematic on AC and Standard on battery. Restart AdvantageScope after installing the updated model. This uses the same layout and 42 poses. Standard mode leaves out the viewer’s shadows. Simulated camera lighting runs independently in both modes.

1. Reopen AdvantageScope once after installing the 42-component model. Keep the current layout if it already shows the robot and game pieces.
2. For a fresh installation with the optional local preset, use **File → Import Layout…** and choose [BioBuzz.json](AdvantageScope/BioBuzz.json). This optional preset copies the original tabs and camera view and changes the sources on the 3D Field tab. Importing a layout reopens the windows. Export your current layout first if you have made changes since this snapshot. [Original.json](AdvantageScope/Original.json) restores the saved snapshot.
3. Use **File → Open Log(s)…** and select a new replay from `BioBuzzSim/sim-logs/`. Earlier Level 1 logs lack the 3D signals. Open **3D Field** and play. Find each launch at the rising steps of `BioBuzz/Storage/exited`.
4. The same sources work for live RLOG on localhost port 5800 once an OpMode is initialized.

For manual setup on the 2026–2027 FTC field, use these sources in order. Keep the coordinate system on Automatic. Drag Components onto the robot as a child. Add the three game-piece sources separately at the top level. A game-piece source hides the field's default staged pieces, so all three are needed to see the full setup.

| Signal under RealOutputs | 3D Field type | Selection |
|---|---|---|
| Mecanum/position ftc coords (m) | Robot | SFR BioBuzz Sim |
| BioBuzz/3D/Components | Component | Child of the robot above |
| BioBuzz/3D/Pollen | Game Piece | Pollen |
| BioBuzz/3D/BlueNectar | Game Piece | Nectar (Blue) |
| BioBuzz/3D/RedNectar | Game Piece | Nectar (Red) |

The first 23 poses drive turret yaw, the linked flower ramp, the flywheel, the intake shaft, five trigger rollers, four mecanum wheels and ten color options for the two front floodlights. Poses 24 and 25 carry the blue and red hives. Poses 26–37 move three panels per wall. Pose 38 carries the shared hive support and poses 39–42 carry the four flowers. Both hive pivots move with the support. Older logs with active game pieces can hide the static versions of parts for which they have no poses. Use a fresh run to see all assemblies. The robot-relative positions are in metres. Game pieces use field coordinates. Use slow playback for quick feeds. High-speed rollers may appear to reverse or freeze between display frames.

## Run from the repository root

```sh
./BioBuzzSim/run test
./BioBuzzSim/run tune
./BioBuzzSim/run contact
./BioBuzzSim/run auto
./BioBuzzSim/run live
```

- **test** runs the JVM checks, including actual Storage, Turret, HiveVision, PollenLauncher, Trigger, Auto and TeleOp code. The storage check takes real time because the FTC timers use the system clock.
- **tune** measures 90° response and moving-target lag with the current tuning file and prints a short summary.
- **Partial-load ram.** Run `./BioBuzzSim/run contact -Dbiobuzz.ramPollen=4` or use `5`. Open the latest `sim-logs/Ram_4_*.rlog` or `Ram_5_*.rlog`. Watch the red foot from 4 s. The drill clears the approach, stages the selected load in a calibrated hive and drives at the foot. The hinge angle and tip time come from physics. These isolated regression runs use built-in settings. Use BioBuzz Sim or Auto to try your own tuning.
- **contact** saves an 11.5-second controlled replay with eight pollen in the miscalibrated red hive and four inside the robot. A row of four touches the intake, the rollers reverse, then the robot hits the frame and strafes into a flexible wall. Try `./BioBuzzSim/run contact -Dbiobuzz.intakeRow=1` for a single fifth ball. This check uses fixed settings and a sparse field so the results are independent of OpMode decisions. It needs the physics helper.
- **auto** runs ParallelAutoInsideBlue in real time without a GUI unless you request the live stream with `-Dbiobuzz.stream=true`. It stops at the OpMode's stop request or 30 seconds, prints physical events and writes a replay under `BioBuzzSim/sim-logs/`. A successful build means the run completed. Check the counters and readiness before judging the routine.
- **live** starts the green station. The enhanced viewer connects to localhost port 5800 by default on macOS. With it disabled, use **File → Connect to Simulator → RLOG** in regular AdvantageScope or open a replay. Driver inputs stay in-process. Run one simulator at a time. The launcher disables AdvantageScope auto-configuration to preserve your layout, preferences and assets. It keeps the existing Mecanum data keys.

The launcher uses the project's wrapper and Android Studio's bundled JDK on this Mac. Append `--offline` to use the local Gradle cache. The simulator needs the repository's Android SDK setup, TeamCode dependencies and local Bass jar. The simulator needs no CAD files at runtime.

## Useful experiments

```sh
# Drive the current red routine at low voltage with the other hive state.
./BioBuzzSim/run auto -Dbiobuzz.auto=ParallelAutoInsideRed -Dbiobuzz.vision=GARDEN -Dbiobuzz.volts=10

# Test the no-camera fallback and missed intake.
./BioBuzzSim/run auto -Dbiobuzz.vision=MISSING -Dbiobuzz.supply=EMPTY

# Test storage and shooting without navigating to a flower.
./BioBuzzSim/run live -Dbiobuzz.supply=BENCH

# Compare the future intake time with a stuck beam.
./BioBuzzSim/run auto -Dbiobuzz.pickupSeconds=1 -Dbiobuzz.beams=QUEUE_STUCK

# Repeat the slowest observed shot sequence or try the original uniform estimate.
./BioBuzzSim/run auto -Dbiobuzz.burst=5
./BioBuzzSim/run auto -Dbiobuzz.feedSeconds=0.7 -Dbiobuzz.turretRate=90
```

For a bench check, select Comp TeleOp Blue and start. Hold gamepad 1 right trigger until four pieces have entered. Allow the queue debounce to finish. Release it, then use gamepad 2 right trigger to test the aim and speed interlocks or Y to exercise the override. Gamepad 1 X reverses. A fresh TeleOp begins empty. Starting TeleOp immediately after Auto carries the remaining physical inventory and depleted field forward. The competition code manages its own estimate separately.

## Physics and camera pictures (optional)

This copy enables `physics=BRIDGE` and `cameraFrames=true` in [tuning.properties](tuning.properties) for both Run buttons. This Mac uses a local Node.js runtime in `BioBuzzSim/.tools/node`. The runtime and installed packages are excluded from Git. On a fresh clone, install [Node.js](https://nodejs.org) 18 or newer and run `./BioBuzzSim/run setup` once. For a run without the helpers, pass both `-Dbiobuzz.physics=SCRIPTED` and `-Dbiobuzz.cameraFrames=false`.

```sh
./BioBuzzSim/run setup
./BioBuzzSim/run live -Dbiobuzz.physics=BRIDGE
./BioBuzzSim/run auto -Dbiobuzz.physics=BRIDGE -Dbiobuzz.cameraFrames=true -Dbiobuzz.cameraPort=5801
```

On Windows, run these in Git Bash. If cloning stops with "Filename too long", run `git config --global core.longpaths true` and clone again.

- **`physics=BRIDGE`** runs a [Rapier](https://rapier.rs) physics helper in `physics/`. Walls, the HIVE frame's legs and FLOWERs stop the robot, which can drive under the frame, and Pinpoint reads the stopped pose. The intake takes real pieces, FLOWERs only with the ramp down. A normally calibrated hive tips under the reference loads of three nectar and three pollen or eight pollen. Placement, impacts and poor calibration can change the result. Pushing a structure draws extra current, so `Battery/volts` dips. The Limelight sees only tags in its field of view, and tags move with a tipping HIVE. `vision=PARK` and `GARDEN` then both mean camera on.
- **`cameraFrames=true`** also draws what the Limelight and the webcam see (`camera/`). The camera renderer uses both colored chassis lamps, three white overhead lights and moving depth maps for shadows from the hive, frame, field, chassis and game pieces. Tag and colour results come from those pictures, including occlusions and processing delay. `ElementVision.java` runs unchanged against them through desktop stand-ins for `VisionPortal` and `ColorBlobLocatorProcessor`, which exist only in the simulator's test sources.
- **`-Dbiobuzz.cameraPort=5801`** shows the Limelight at <http://localhost:5801> and the webcam at <http://localhost:5802>, on this computer only.
- AdvantageScope uses the same sources as before. New signals are under `BioBuzz/Physics`, `BioBuzz/Camera` and `BioBuzz/Vision/visibleTags`. When game-piece sources are active, the local field override hides the stationary hives, support, rails and flowers. The 42-component model draws the moving assemblies.

### Contact, friction and faults

These values are estimates unless a source is given. Most live in `physics/constants.mjs`, the ones worth changing in `tuning.properties`.

- **Loose balls** retain roughly 55% of the vertical impact speed on tiles. Hard moving landings redirect part of that rebound sideways. `floorScatter` controls variation and `rollDecel` controls rolling slowdown. They bounce off each other, the chassis, HIVEs and FLOWERs.
- **Drive** uses a shared translation and rotation traction limit at each wheel. At the default mass of 14.5 kg the existing drive settings apply. Increasing mass reduces acceleration for the same motor effort. Wall and frame impacts can cause recoil. Wheel grip uses estimated static and sliding coefficients of 0.9 and 0.7.
- **Hives** rotate under gravity, contact impulses and bearing friction. An off-center strike twists the supporting frame about its center. Both hinges and their tags follow the frame as it springs back. The contact impulse and approach speed determine how hard the nearby arm rocks. A hard ram can tip a hive with four or five pollen. A slow push does not continuously drive the arm. A stalled arm between stops resumes under the net torque of the arm and contents. A balanced tie returns toward the last stop. Each hinge receives a calibration once per match from `shotSeed`. A faulty hinge waits at its current stop until extra load supplies enough torque or a hard hit releases it. The arm swings freely after release. A tip counts when the arm reaches 99% of travel toward the opposite stop.
- **Flowers** move with the adjacent wall. A direct impact bends the mount and loads the wall. The stack, intake, cameras and scoring use the displaced rings. Flowers resist extraction more when the approach is off-center or more pieces press on the bottom ball. A faster ramp impact lifts the stack higher. The fall uses gravity and rigid-body contacts.
- **Intake** tracks contacts across the whole roller span before checking room. Up to two balls can wait ahead of the four queue slots. With intake and trigger both running forward, waiting balls enter as slots open. Holding fire can send all six through unless the funnel jams. For shots five and six the simulator repeats the first two delays of the four-shot timing profile. A jam requires a pair gripped together. Arrival stagger, guide angle, throat width and friction determine whether the pair wedges. A ball that arrives later cannot jam with one already parked. Sustained reverse clears the jam. A partially collected ball backs out along the pickup path.
- **The flywheel** needs about 0.70 power to hold 1400 ticks/s at 12.5 V, as the team reported, and can hold it down to about 9 V. It recovers more slowly after a shot than it used to. **The turret** needs more power to start (`turretStatic`) than to keep moving.

### Please check these against the real field and robot

The HIVE, frame, FLOWER and AprilTag layout follows the game manual's section 9 figures. `physics/constants.mjs` marks every value as printed in the manual, read off a figure, or assumed. The ones that matter most:

- **Camera mounts**, `limelightForward` to `webcamPitch` in `tuning.properties`. The Limelight sits on top of the shooter and turns with the turret. Its position is scaled from a CAD side view, and its angle is the team's estimate of 30° from vertical, taken as looking 30° up. Neither has been measured on the robot. The angle decides which side Auto shoots from: in `ParallelAutoInsideBlue`, 30° and 45° read the HIVE correctly before both volleys, but at 60° the camera misses the tags and `HiveVision` falls back to its position guess. The webcam mount is assumed.
- **HIVE mass, inertia and balance.** These are tuned to the field guide's tip counts, and the balance that satisfies all four counts is a narrow band.
- **Tag spacing** is read off the figures. The frame collision boxes follow the installed FTC V1 assembly, including feet, leaning tubes, crossbar and sign panels.
- **Launch speed and angle**, checked against practice footage and a controlled launch comparison. See [calibration](CALIBRATION.md) for the limits of the estimate.

Pictures have no blur, noise, glare or lens distortion, and the robot itself is not drawn, so real detection range is shorter. Touching pieces of one colour count as one blob.

## How to read a replay

Look under `RealOutputs/BioBuzz` alongside FTCodeSim's `Mecanum` outputs.

| Signals | Question |
|---|---|
| Storage/physical, Storage/reported, queueBlocked, exitBlocked | Did a real beam transition make it through the software debounce? |
| Storage/collected, exited, ejected, coldFeeds | What crossed the planned sensors? A cold feed has under 1 flywheel tick/s. |
| Trigger/ticksPerSec, exitsBeforeAim, exitsBeforeSpeed | Did an override feed pollen while a controller reported unready? |
| Turret/targetDegrees, controllerDegrees, degrees | Compare the commanded angle, the robot's estimate and the physical angle. |
| Turret/power1, appliedPower, speedDegPerSec | How much time passes between a requested correction and a change in direction? |
| Turret/physicalErrorDegrees, encoderSlipDegrees, readyButOff | Is physical aim outside the robot's tolerance despite the controller reporting ready? Error is target minus actual, wrapped to ±180°. |
| Trigger/lastExitErrorDegrees, exitsReadyButOff | What was the angle error at the most recent exit? How many exits occurred with a false ready indication? |
| Drive/forwardInPerSec, strafeInPerSec, turnDegPerSec | How fast did the chassis move in its own frame? |
| Battery/volts, estimatedAmps | Did a dip in the shared supply coincide with a slower mechanism? |
| Flywheel/measuredTicksPerSec, ticksPerSec | Compare encoder feedback with actual simulated shaft speed. |
| Flywheel/lutTicksPerSec, ticksPerSec, power, ready | How did the wheel track the shooting table and recover? The LUT signal excludes manual overrides. |
| Intake/rollerFraction, rampFraction, rampDown, leftServo, rightServo | Did both ramp commands lower the mechanism before pickup? |
| Field/contact, remaining | Which pickup zone was available and how many pieces remained? |
| Lights/color, Lights/position | Which PWM color did the robot command for both front floodlights? |
| Drive/wheelRadians | Which way did each wheel spin in front left, front right, back left, back right order? |
| Storage/withMouth, Physics/mouth, Intake/jammed, Intake/jams | Are pieces waiting outside the queue or stalled at the entrance? How often has it jammed? |
| Intake/contacts, peakContacts | How many field balls touched the rollers during this step and at the peak this match? |
| Physics/redHiveMiscalibrated, blueHiveMiscalibrated | Which hinges have a calibration fault this match? |
| Physics/redHiveStuck, blueHiveStuck, hiveFrameImpulseNs | A loaded end-stop detection means the hinge is still at its stop under nominal tipping torque. One hold can register several times as pieces move. The impulse measures the support hit in N s. |
| Physics/hiveFrameYawDegrees, flowerPoses | Twist of the shared support and four flower poses in field coordinates |
| Physics/wallFlexMm | Maximum current panel displacement in millimetres across all four sides |
| Physics/wheelsSlipping, contact, pushNewtons | Did the wheels break loose while pushing or reversing? |
| Score/Blue/projectedPoints, Score/Red/projectedPoints | What is the estimated score if this period ends now? See [Level 3 assumptions](LEVEL3.md). |
| Battery/volts, Vision/scenario, Scenario | What output and simulation conditions accompanied the event? |

A physical exit is a piece crossing the trigger-exit beam. With `physics=SCRIPTED` the flight animation is approximate and has no effect on scoring or sensors. The physical count can differ from the robot estimate during debounce, when a sensor fails, or when robot code resets its counter. Compare them after the pulse clears. `shootCycleForce()` checks the launcher alone. The simulator reports readiness at each exit without adding an interlock of its own.

## Parameters

Pass `-Dbiobuzz.NAME=VALUE` after the command. Launch options `auto`, `seconds` and `stream` belong in the run arguments. The other parameters below can also go in `tuning.properties` without the prefix. The test suite validates the file and uses isolated fixtures for its numerical checks. The table gives starting values.

| NAME | Default | Meaning |
|---|---|---|
| auto, seconds | ParallelAutoInsideBlue, 30 | Concrete class in the auto package and replay duration limit |
| supply | FIELD | FIELD for finite zones, BENCH for continuous supply, EMPTY for missed collection |
| preload | -1 | Auto starts with four, fresh TeleOp with zero. Values 0–4 override simulated inventory only. |
| vision | PARK | PARK, GARDEN or MISSING. Synthetic fiducial responses exercise both alliance branches. |
| beams | PLANNED | Active-low funnel and trigger-exit sensors. MISSING keeps both clear. QUEUE_STUCK and EXIT_STUCK hold one blocked. |
| pickupSeconds | 1.5 | Time for four with uninterrupted contact at full roller speed. Spin-up from rest adds time. |
| burst | 3 | Practice sequence 1–5. Default uses the median first-to-fourth span of 0.87 s plus an estimated 0.175 s first feed. Use 0 for uniform spacing. |
| feedSeconds | unset | Setting this alone selects uniform spacing, including the first feed. A value of 0.7 gives four feeds in 0.7 s at 2380 ticks/s. |
| stationRefreshMs | 400 | Voltage and telemetry display interval in ms. Zero refreshes every repaint. |
| flywheelStepTicksPerSec | 20 | Encoder step in ticks/s. Zero returns the exact simulated speed. |
| openVolts, batteryOhms | 12.8, 0.065 | Approximate rested voltage and effective resistance under load |
| volts | unset | Supplying this fixes the battery voltage and disables sag. Try 12 for comparison, 10 or 9.5 for low voltage. |
| spinUp, shotDropRpm | 2, 40 | Approximate time to 1400 ticks/s at full power at 12 V, and motor RPM lost per feed at the reference 3,000 RPM |
| discGrams, compression, exitAngle, dragPerMeter | 1500, 1, 76, 0.035 | Combined steel mass, relative transfer, elevation in degrees, drag per metre |
| rollerResponseMs | 35 | Intake and trigger speed response time in ms |
| turretStart, turretRate, turretMax | 0, 860, 310 | Initial degrees from forward, speed gain and loaded cap in degrees/s |
| turretDelayMs, turretResponseMs, turretDeadband | 35, 90, 0.018 | Command latency and speed response in ms, minimum servo power while moving |
| turretStatic | 0.028 | Servo power needed to start from rest |
| flywheelHoldPower | 0.70 | Power that holds 1400 ticks/s at 12.5 V |
| funnelFriction | 0.6 | Ball friction in the funnel, which decides how nearly level a pair must be to jam. 0 disables. |
| viewer | true | Open and connect the local viewer for live runs on macOS |
| floorBounce, rollDecel | 0.55, 0.22 | Vertical speed fraction after a tile impact, and rolling slowdown in m/s² |
| floorScatter | 1 | Seeded sideways deflection of hard landings from 0 to 2. Zero disables it. |
| hiveStuckPercent, hiveExtraTorqueNm | 5, 0.13 | Chance per hinge per match in percent, and extra breakaway moment in N m. Set 100 to test both. |
| chassisRestitution | 0.44 | Chassis rebound against the wall and hive frame. The flexible flower bracket has a separate cap of 0.14. |
| hiveImpactScale | 1 | Multiplier for the tipping impulse from a frame collision. Try 0.8 for less or 1.1 for more. Zero disables that impulse. Gravity, physical support motion and breakaway remain active. |
| frameSpring, flowerSpring | 8500, 950 | Support and flower bracket stiffness in N m/rad. Lower increases motion. Zero locks that joint. The flower base always follows its panel. |
| wallSpring | 6000 | Stiffness per seam, N/m. Lower for softer walls. Zero selects a rigid perimeter. |
| robotMassKg | 14.5 | Chassis mass for drive acceleration, yaw inertia and impact forces |
| intakeRow | 0 | 1–4 moves that many sideline balls to a row at field X = 1 m, centered on Y = −1 m. Approach facing +X. Zero restores normal staging. |
| intakeGripMs | 45 | Minimum uninterrupted grip time at full power before collection |
| funnelNeckMm, funnelAngleDegrees | 80, 52 | Width between guides and each guide’s angle from forward |
| mouthExposureMm | 8 | How much of a single waiting ball projects past the front edge |
| encoderSlipDegrees, slipAfterDegrees | 0, 180 | Signed encoder offset and travel threshold, in degrees |
| driveForward, driveStrafe, driveAccel | 80, 61, 260 | Forward and strafe speeds in inches/s at 12 V and acceleration in inches/s² |
| driveTurn, driveTurnAccel | 330, 750 | Angular speed in degrees/s and angular acceleration in degrees/s² |
| rampDownSeconds, rampUpSeconds | 1.05, 0.95 | Full travel times in seconds |
| missingHall | false | Set true to disconnect the simulated Hall switch. |
| driveTurnBrake | 16 | Extra yaw damping in inverse seconds when the demanded speed drops. |
| jamOnPickup, jamClearSeconds | 0, 0.15 | Optionally force a jam on a numbered pickup with a simultaneous pair. Single and sequential arrivals remain free. Set the sustained reverse time in seconds. |
| physics | BRIDGE | Runs the physics helper. SCRIPTED uses the original pickup zones and flight arcs. |
| cameraFrames, cameraFps | true, 20 | Draw camera pictures (needs physics=BRIDGE), and how many per second. |
| limelightForward/Left/Up/Yaw/Pitch | -0.045, 0, 0.40, 0, 30 | Limelight mount in metres and degrees from the turret pivot (height from the floor). It turns with the turret. |
| webcamForward/Left/Up/Yaw/Pitch | 0.10, 0, 0.25, 0, -15 | Assumed webcam mount in metres and degrees. |

## Build isolation

The two IDE configurations and the shell launcher apply `sim.init.gradle`. It selects simulator tests and redirects build products to `BioBuzzSim/build`. Standard builds, competition sources and the existing SimTest stay separate. No deploy task runs. CAD, video, build products and logs are ignored locally. The shell command `./BioBuzzSim/run auto` can also stream with `-Dbiobuzz.stream=true`.

Live and the BioBuzz Sim button compile the full working tree. The default test command excludes tests and tuners from TeamCode. Use `./BioBuzzSim/run test --full` to include them. Auto and tune compile just the current Auto, robot and Pedro paths. An optional scope flag must immediately follow the command.

- `--auto-only` also excludes TeleOp while it is under development. The two TeleOp tests are skipped.
- `--full` includes diagnostic and tuning OpModes and requires those Java files to compile.
- `--committed` exports the last Git commit's auto, teleop, robot and Pedro Constants sources into a separate build folder. This explicit fallback ignores local competition edits and uses the working project's dependencies. It prints the commit used.

## Extending the model

- `Rig` registers hardware, preserves the shared turret encoder port and connects FTCodeSim's update/reset lifecycle. `Session` provides the SDK stop callback. `SimSession` isolates access to FTCodeSim's package-private OpMode registry. The desktop view, controller input, telemetry and handoff logic live in `src/biobuzz/station`.
- `Scenario` validates the inputs. `Drive`, `Battery`, `TurretAxis` and `MechanismMotor` describe the hardware. `FeedTiming` and `PollenFlow` handle transport.
- `PollenField` owns finite pickup zones. Source indices 0–3 are north, east, south and west flowers. 4–5 are southwest and northeast gardens. -1 means no available source, 6 is the bench. Flowers require a deployed ramp. Each field keeps a `PollenScene` for display across Auto and TeleOp. Flight does not change physical inventory once a piece has crossed the beam.
- `Signals` observes controller fields by type after initialization and publishes native PsiKit outputs. `MechanismPoses` supplies all 42 transforms. `MatchScore` reads the physical pieces and HIVE counters in BRIDGE mode.

See [measurements and assumptions](CALIBRATION.md) for the inputs behind these choices.

## Rebuild the visual asset only when needed

The installer is separate from Gradle. The following commands rebuild the asset from the December GLB in an isolated Python environment. The generator is keyed to this export's node IDs. Check the IDs, axle positions and `MechanismPoses` before using another revision.

```sh
python3 -m venv BioBuzzSim/build/cad-env
BioBuzzSim/build/cad-env/bin/python -m pip install numpy==2.0.2 fast-simplification==0.1.12
BioBuzzSim/build/cad-env/bin/python BioBuzzSim/assets/build_robot.py
python3 BioBuzzSim/assets/package_robot.py
```

The base robot has 23 components. After repackaging, run `python3 BioBuzzSim/assets/build_field.py --install` to add both hive components and the matching field override on this Mac. Restart AdvantageScope. The generator also accepts `--stock` and `--user-assets` paths. Leave the saved layout in place.

For the native file formats see [AdvantageScope custom assets](https://docs.advantagescope.org/more-features/custom-assets/) and [3D Field components and game pieces](https://docs.advantagescope.org/tab-reference/3d-field/).
