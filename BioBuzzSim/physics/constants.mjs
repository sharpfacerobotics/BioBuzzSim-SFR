// Shared numbers for the BioBuzz physics helper.
//
// Frame: FTC field frame, metres, origin at the field centre on the floor, +Z up,
// headings in radians counter-clockwise about +Z with 0 along +X (same as PollenScene.java).
//
// Every dimension says where it comes from:
//   "manual"     the public 2026-27 game manual, section 9 (version TU06); "manual fig 9-x" names the figure.
//                "read off" means measured from a figure without a printed number.
//   "FTC field"  the standard FTC field (six 24 in tiles per side, perimeter wall)
//   "team"       the team's own BioBuzzSim Java (PollenScene.java, PollenField.java)
//   "tuning"     non-geometric physics tuning shared by the bridge design
//   "assumption" a plain value chosen here because no published figure gives it

export const PROTOCOL = 'biobuzz-bridge-1';

/** Physics tuning. */
export const GRAVITY = -9.81; // tuning
export const MAX_SUBSTEP = 1 / 120; // tuning: physics step 1/120 s or smaller
export const MAX_DT = 0.1; // assumption: refuse longer protocol steps
export const FRICTION = 0.6; // tuning: pieces and structures
// Starting estimates for outgoing / incoming normal speed. Fixed surfaces use the
// lower of the two values. Tune from a drop test (sqrt(rebound height / drop height)).
// `robot` is a piece hitting the chassis; `recoil` is the chassis hitting a wall or HIVE frame. A compliant flower has a lower cap.
export const BOUNCE = {piece: .60, tile: .55, hive: .25, wall: .34, robot: .35, recoil: .44, flower: .14};
export const ROLL_DECEL = .22; // m/s² once rolling on tiles, estimate
/** Settings a caller may send with init (protocol "tuning"). Estimates; HIVE faults are off unless asked for. */
export const TUNING_DEFAULTS = {floorBounce: BOUNCE.tile, floorScatter: 1, rollDecel: ROLL_DECEL, chassisRestitution: BOUNCE.recoil, wallSpring: 6000, frameSpring: 8500, flowerSpring: 950, hiveStuckPercent: 0, hiveExtraTorqueNm: .13, hiveImpactScale: 1, intakeRow: 0, seed: 1};

/** Game pieces. */
export const POLLEN_RADIUS = 0.071 / 2; // manual: POLLEN 0.071 m diameter
export const NECTAR_RADIUS = 0.091 / 2; // manual: NECTAR 0.091 m diameter
export const POLLEN_MASS = 0.0249; // tuning
export const NECTAR_MASS = 0.0413; // tuning
export const HOLLOW_INERTIA = 2 / 3; // tuning: thin hollow ball, I = 2/3 m r^2
export const PIECE_LINEAR_DAMPING = 0.05; // assumption: a little air drag
export const PIECE_ANGULAR_DAMPING = 0.3; // assumption: rolling resistance on tiles

/** Field. */
export const FIELD_HALF = 3.6576 / 2; // FTC field: 6 x 24 in tiles = 3.6576 m square (inner wall faces)
export const WALL_HEIGHT = 0.3048; // assumption: 12 in perimeter wall
export const WALL_THICKNESS = 0.0254; // assumption: 1 in perimeter wall
export const FLOOR_HALF = 2.3; // assumption: floor reaches past the wall so pieces staged outside it rest

/** FLOWER (manual fig 9-12): rings joined by pipes, with a retrieval opening at the bottom facing the field. */
export const FLOWER = {
  height: 0.546, // manual fig 9-12: top ring opening 21.5 in above the tiles
  outerHalf: 0.061, // manual fig 9-12: 2.40 in from the centre to the ring edge (read off the figure; used on all sides)
  bottomRing: 0.011, // manual fig 9-12: bottom ring thickness 0.43 in
  bottomHole: 0.071, // manual fig 9-12: bottom ring hole 2.79 in, the bottom POLLEN sits in it
  opening: 0.090, // manual fig 9-12: retrieval opening 3.55 in high, tiles to the middle ring
  ring: 0.01, // assumption: middle and top ring thickness
  ringHole: 0.1015, // manual fig 9-12: top ring opening 4.0 in (middle ring assumed the same)
  pipe: 0.02, // assumption: square stand-in for each of the four HIPS pipes
  pipeCentre: 0.0385, // assumption: pipes hug a 0.071 POLLEN stack with a few mm clearance
  extrusion: 0.0254, // assumption: 1 in square extrusion joining the bottom and middle rings, wall side
  backstop: 0.0315, // manual fig 9-12: backstop 1.25 in tall on the wall side of the top ring
};
/** FLOWER centres and the direction their retrieval opening faces (toward the field interior).
 * Positions: team (PollenScene.staged zones 0-3), consistent with manual fig 9-2. */
export const FLOWERS = [
  {x: -1.7282, y: -0.5942, open: [1, 0]},
  {x: -0.5942, y: 1.7282, open: [0, -1]},
  {x: 1.7282, y: 0.5942, open: [-1, 0]},
  {x: 0.5942, y: -1.7282, open: [0, 1]},
];

/**
 * HIVE (manual figs 9-8 to 9-11, 9-16, 9-17). Field orientation: audience side is FTC +X, red alliance
 * wall FTC -Y, blue +Y (manual fig 9-2 and 9-17 read against the team's coordinates).
 * One shared frame of two triangles, one at each Y end, joined by a crossbar at the apexes.
 * Each HIVE is a straight seesaw arm in the X-Z plane on a hinge along Y, a CELL at each end.
 */
export const HIVE = {
  frameWidth: 1.2565, // manual fig 9-8: frame width, along FTC Y (between the two triangles' feet)
  frameDepth: 0.9895, // manual fig 9-8: frame depth, along FTC X (one triangle's base bar)
  pivotHeight: 1.1165, // manual fig 9-8
  apexY: .32375, // bearing spacing in the FTC V1 field assembly
  beam: .0254, // V1 am-5876 square leg cross section
  pivotY: 0.6475 / 2, // manual fig 9-10: HIVE centre to centre 0.6475
  armLength: 1.090, // manual fig 9-9: overall 42.91 in
  cellLength: 0.3058, // manual fig 9-9: 12.04 in per CELL along the arm
  cellGap: 0.4785, // manual fig 9-9: 18.84 in between CELLs, so inner faces 0.239 from the pivot
  cellWidth: 0.508, // manual fig 9-11: 20 in, along the hinge axis
  sideHeight: 0.1935, // manual fig 9-11: side walls 7.61 in
  peakHeight: 0.3555, // manual fig 9-11: roof peak 14 in above the floor
  tilt: Math.PI / 6, // manual fig 9-10: each stable position is 30 degrees from level
  // In the leveled AdvantageScope FTC V1 assembly the bottom skin is 38 mm below
  // the hinge. Use the inside surface, a millimetre above the underside.
  floorOffset: -0.037,
  wall: 0.005, // assumption: panel thickness
  armBar: 0.0254, // V1 basket base tube
  barStart: 0.120, // tube starts 120 mm out from the hinge
  mass: 4, // assumption: rotating assembly mass
  inertia: 0.38, // estimated kg m^2 from the playoff clip. See CALIBRATION.md.
  // Tuned to the field guide 12.3 calibration (3 NECTAR + 3 POLLEN tip, 3 + 2 hold;
  // 8 POLLEN tip, 7 hold): centre of mass height above the pivot along the stop bisector.
  // The lower CELL floor increases the lever arm of a resting load.
  comRadius: 0.0218, // includes the hinge friction below
  angularDamping: 0.5, // assumption
  stops: {travel: 0.025, stiffness: 150, damping: 4.5, maxTorque: 12}, // tuning
  alternate: {blue: Math.PI / 3, red: -Math.PI / 3}, // tuning: joint angle of the second stop
  restingSpeed: 0.05, // assumption: a piece slower than this (m/s) is resting
  hingeFriction: 0.015, // assumption: kinetic (sliding) bearing torque while the arm swings, N m
  // Estimate from Playoff 6. Small impacts mostly excite the frame.
  // Hard rams flex the support enough to transfer more energy to the arm.
  impact: {lever: .0014, softSpeed: 1.02, hardSpeed: 1.55, flexLever: .0096, maxAngularImpulse: .212},
  // A poorly balanced HIVE needs extra moment at the stop. A brief landing
  // should not count as a whole extra load. Frame impulse is in N s.
  breakaway: {loadSeconds: .15, frameImpulse: 7},
};

/** AprilTags: 82.55 mm (team: limelight/pipeline0_biobuzz_hive_tags.json fiducial_size; manual fig 9-16 36h11). */
export const TAG_SIZE = 0.08255;

/** Robot defaults (protocol). */
export const ROBOT_DEFAULTS = {length: 0.4064, width: 0.4064, height: 0.33, mass: 14.5, x: 0, y: 0, heading: 0};
export const ROBOT_CLEARANCE = 0.005; // assumption: chassis box floats 5 mm over the tiles
// Drive force limit = grip * m * g. Past the static limit the wheels break loose and only the lower kinetic
// grip is left until the demand drops back under it. Estimates for mecanum wheels on foam tiles.
export const GRIP = {static: 0.9, kinetic: 0.7};
export const CONTACT_SLOP = 0.002; // assumption: within 2 mm counts as touching

/** Intake at a FLOWER (assumptions). Each POLLEN pressing down from above makes the bottom one slower to pull out.
 * The lowered ramp is a wedge: driving in lifts the stack at `lift` times the closing speed. */
export const FLOWER_INTAKE = {loadPerPollen: 0.25, lift: 0.77, minSpeed: 0.05, maxLift: 1.0};

/** Intake. */
export const INTAKE_THRESHOLD = 0.05; // protocol
export const MOUTH_DEFAULTS = {x: 0.265, y: 0, halfWidth: 0.127}; // protocol
export const MOUTH_HALF_DEPTH = 0.0625; // assumption: mouth box reaches back to a 0.4064 m robot's front face
/** Collision groups (Rapier: membership << 16 | filter). A released POLLEN ignores the robot until it is clear of the box.
 * The HIVE arms hang from the frame at the pivot and never touch it (the hinge carries them). */
export const GROUP_DEFAULT = (0x0001 << 16) | 0xffff;
export const GROUP_PIECE = (0x0020 << 16) | 0xffff;
// The chassis is two boxes in one place, so walls and pieces can bounce off it differently.
export const GROUP_ROBOT = (0x0002 << 16) | (0xffff & ~0x0020);
export const GROUP_ROBOT_SKIN = (0x0002 << 16) | 0x0020;
export const GROUP_RELEASED = (0x0004 << 16) | (0xffff & ~0x0002);

export const GROUP_FRAME = (0x0008 << 16) | (0xffff & ~0x0010);
export const GROUP_HIVE = (0x0010 << 16) | (0xffff & ~0x0008);

export const MOUTH_MAX_Z = 0.075; // assumption: only a POLLEN on the floor (centre 0.0355 m) can be taken
