// Shared by the camera and the local AdvantageScope renderer. Keep this module
// dependency-free. The component slots follow MechanismPoses and build_robot.py.
export const bioBuzzColors = {
  RED:[1,.005,.005], ORANGE:[1,.19,.003], YELLOW:[1,.79,.01], SAGE:[.35,.95,.34],
  GREEN:[.01,1,.03], AZURE:[.01,.65,1], BLUE:[.01,.06,1], INDIGO:[.17,.015,.75],
  VIOLET:[.68,.02,1], WHITE:[1,1,1]
};

// Metres, X forward, Z up. Start just outside the 17.6 mm diffusers on
// the sloped plate. The beam and diffuse spill are estimates, in candela.
const tilt = Math.atan2(11.731,29.772);
export const bioBuzzLamp = {
  forward:Math.sin(tilt), up:Math.cos(tilt),
  x:.069881 + .020*Math.sin(tilt), y:.097606, z:.227775 + .020*Math.cos(tilt),
  beam:3.2, range:1.65, angle:1.30, penumbra:.82, spill:.38, spillRange:1.1
};
