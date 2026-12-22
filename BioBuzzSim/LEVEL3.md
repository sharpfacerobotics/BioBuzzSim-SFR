# BioBuzzSim Level 3 handoff

Work stays in `BioBuzzSim/`. The student owns all FTC robot code. Keep the existing Jacob's FTCodeSim Driver Station and AdvantageScope layout. The working robot repository is separate from the shared simulator repository. Copy only the simulator folder when sharing. Exclude the backup, local runtime, dependencies, build directory, CAD, video and replays.

## Starting point

The local simulator contains [BioBuzzSim-SFR PR #1](https://github.com/sharpfacerobotics/BioBuzzSim-SFR/pull/1) at `94a0a1e`. Its Rapier bridge and camera rendering are enabled. A simulator-local Node executable is supported on this Mac. For a fresh clone use Node 24, run `./BioBuzzSim/run setup` and then `./BioBuzzSim/run test`. Run `npm test` in both `BioBuzzSim/physics` and `BioBuzzSim/camera`. Use `./BioBuzzSim/run auto` for the real-time Blue Auto check. The existing BioBuzz Sim and BioBuzz Auto IDE configurations use the same tuning file.

Baseline passed 42 Java, 46 physics and 27 camera checks. Blue Auto stopped at 25.89 s, collected eight, launched eight, and reported one unready turret exit. It rendered 514 Limelight and 505 webcam frames. The simulator should expose controller errors without modifying team code or forcing shots to score.

## Implemented and unit tested

- The existing component array keeps its first nine entries. Indices 9–12 are the motor-driven front left, front right, back left and back right wheels. Each wheel contains its CAD roller assembly. Roller bearings are rigid within the spinning wheel. Indices 13–22 switch the lens colors on two individual front floodlights. The lights use the actual servo position from the OpMode. Their dimensions and angle are estimates. The installed asset retains the name SFR BioBuzz Sim.
- The new `driveTurnBrake` value damps excess angular velocity as turn effort falls. It defaults to 16 per second. Zero restores the original response. A Blue Auto return turn settled at about 91° in the first new run, compared with 104° in the previous run. Direction and timing can change across runs. Keep the turret and chassis calibrations independent.
- In BRIDGE mode two pieces can wait at the intake ahead of four internal slots. Only a completed transfer pulses the queue beam. Read `Storage/physical`, `Storage/withMouth` and `Physics/mouth` together. `jamOnPickup=0` disables faults. Try `-Dbiobuzz.jamOnPickup=3` for a one-time roller stall before pickup three. Reverse continuously for `jamClearSeconds` to clear it. The default is 0.15 s. Existing pieces downstream can still fire.
- `MatchScore` projects end-of-period points for a single simulated robot. Look under `RealOutputs/BioBuzz/Score/Red` and `Blue`. HIVE tips accumulate from the bridge. Autonomous robot points carry into the next TeleOp. TeleOp adds the instantaneous garden, flower, upward cell and park estimates. The assigned robot alliance is read from the OpMode. If absent, robot points are omitted. Values are projections while pieces are still moving.
- Scoring follows the [FIRST BIOBUZZ competition manual, sections 9 and 10.5](https://ftc-resources.firstinspires.org/ftc/game/manual?fid=71b3f40c-229b-4af1-a51a-08adafb29597#page=89). Loading and garden tape locations come from the local AdvantageScope 2026–27 FTC field. The bridge uses an approximate 16-inch square chassis, a 144-inch field, projected tape boundaries and a cylindrical flower volume. No penalties, legal-entry checks, ranking points, human players or additional robots are modeled.

## Share and reproduce

1. Copy the simulator source, docs, tuning and `assets/Robot_SFRBioBuzzSim.zip` into the simulator repository on top of PR #1. Keep the executable bit on `run`. The ZIP contains only the optimized robot model. The CAD and practice video are unnecessary to run.
2. On another machine, extract the folder `Robot_SFRBioBuzzSim` into the AdvantageScope user assets folder. The extracted folder should directly contain config.json, model.glb and model_0.glb through model_22.glb. Restart AdvantageScope. Use the existing component source and a fresh Level 3 log. Do not reimport a layout.
3. To regenerate the archive from this CAD revision, follow README.md for the Python environment and run `python3 BioBuzzSim/assets/package_robot.py` after building. The packager checks file counts, component bounds, emissive materials and ZIP integrity.
4. Run all three test suites and Blue Auto. Check wheel direction during a strafe and a turn, distinct front lamps, and conservation of all 40 pollen in the default field run. Check that a stalled pickup cannot increment Storage and reversing restores pickup. Compare the controller target with physical yaw during a forced volley.

## Verification on this Mac

48 Java checks, 46 physics checks and 27 camera checks passed with the real helpers installed. Java tests include forward, strafe and turn wheel directions, all PWM colors, braking distance, mouth inventory, jam clearing, scoring geometry and Auto point carryover. The two default-mode tests use a separate empty settings fixture, so local driver tuning cannot invalidate their assumptions.

The final ParallelAutoInsideBlue run stopped at 25.59 seconds. It collected eight pieces, launched eight and finished with four inside. It recorded a projected 28 Auto points, comprising one blue HIVE tip and eight robot points. The return to the shooting position settled near 89°. One exit occurred while the turret controller reported unready. A previous run took the opposite direction on a nearly 180° turn and recorded two unready exits. Check both paths before making competition decisions.

The replay had 23 component poses, 1,515 distinct wheel rotations per wheel, six commanded light colors, all 40 pollen visible throughout, 512 Limelight frames and 504 webcam frames. The installed model matched the generated files byte for byte. Actual on-screen appearance was not checked in AdvantageScope.

### Contact and friction update

58 Java checks, 62 physics checks and 27 camera checks pass. `ParallelAutoInsideBlue` was run before and after the change with shot seeds 1 to 6. Every pair collected and launched the same number of pieces, tipped the blue HIVE once and projected 28 points. The funnel never jammed. Seed 7 draws the 5% HIVE fault: the first tip binds, and that Auto projects 8 points instead of 28 every time. The replay summary prints the seed, stuck HIVEs and jams. Set `hiveStuckPercent=0` when comparing robot code.

## Priorities for the next session

1. Restart AdvantageScope after installing the model. Check the front lamps in a front three-quarter view and wheel phasing in slow motion. A photo with mount measurements will help adjust the two pod positions. The cosmetic wheel markers and light pod dimensions are estimates.
2. Compare several red and blue paths, especially 180° turns, using `Drive/turnDegPerSec`, `Turret/state`, `Turret/physicalErrorDegrees` and `Trigger/lastExitErrorDegrees`. Calibrate braking from robot logs. Preserve unready shots in the simulation.
3. Measure the turn response, compression, roller stall and real beam timing. The jam is a reproducible injected fault. Natural jams now come from the funnel's shape (see Contact, friction and faults in README.md). Flexible material deformation, pieces slipping out of an idle mouth and individual free roller spin are future work.
4. Check a full Auto to TeleOp handoff on both alliances against manually counted field results. Add foul adjudication, other robots and legal scoring windows only if required. Verify the HIVE balance, camera mounts and flight against field data. The fixed field mesh in AdvantageScope cannot display HIVE rotation. Use `Physics/blueHiveDegrees` and `Physics/redHiveDegrees`.
5. Keep the robot and simulator repositories separate. On this Mac the active project remote points at SFRBioBuzz. The intended collaboration repo is [BioBuzzSim-SFR](https://github.com/sharpfacerobotics/BioBuzzSim-SFR). The handoff archive contains only the BioBuzzSim folder. Do not include the local backup or any teamcode changes.
