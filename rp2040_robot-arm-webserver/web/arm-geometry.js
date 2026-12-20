// Measured through FusionHeadless on 2026-11-14. See geometry-source.json
// and link-source.json for original CAD names, transforms and cylindrical faces.
export const geometry = Object.freeze({
  shoulderHeight: 36.4, // Turntable world Z 10.4 + shoulder bore local Z 26 mm.
  upperArm: 55, // Upper-arm pivot bores at local X 0 and 55 mm.
  toolX: 92.5, // Fixed front-face center of the gripper base, in elbow coordinates.
  toolZ: 11.65,
  toolSide: 0.6, // Midpoint between mounting rows at Y -12 and +13.2 mm.
  baseMin: -90,
  baseMax: 90,
});
