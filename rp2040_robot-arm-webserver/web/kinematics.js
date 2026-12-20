import {geometry as g} from './arm-geometry.js';
const rad = d => d * Math.PI / 180;
const deg = r => r * 180 / Math.PI;
const lower = Math.hypot(g.toolX, g.toolZ);
const offset = Math.atan2(g.toolZ, g.toolX);
export const maxReach = g.upperArm + lower;
export function forward(angles) {
  const [yaw, shoulder, elbow] = angles.map(rad);
  const r = g.upperArm * Math.cos(shoulder) + lower * Math.cos(shoulder + elbow + offset);
  const height = g.shoulderHeight + g.upperArm * Math.sin(shoulder) + lower * Math.sin(shoulder + elbow + offset);
  return {x: r * Math.cos(yaw) - g.toolSide * Math.sin(yaw),
    y: r * Math.sin(yaw) + g.toolSide * Math.cos(yaw), height};
}
export function inverse({x, y, height}) {
  if (![x, y, height].every(Number.isFinite)) return [];
  const rho = Math.hypot(x, y);
  if (rho < Math.abs(g.toolSide)) return [];
  const radial = Math.sqrt(rho * rho - g.toolSide * g.toolSide);
  const z = height - g.shoulderHeight;
  const c = (radial*radial + z*z - g.upperArm*g.upperArm - lower*lower) / (2*g.upperArm*lower);
  if (c < -1 - 1e-9 || c > 1 + 1e-9) return [];
  // The tool offset puts the gripper slightly behind the shoulder when upright.
  // Both signed radial branches are needed to recover that valid joint pose.
  return (radial<1e-9?[0]:[radial,-radial]).flatMap(r=>{
    const yaw = (deg(Math.atan2(y, x) - Math.atan2(g.toolSide, r))+540)%360-180;
    if (yaw < g.baseMin - 1e-7 || yaw > g.baseMax + 1e-7) return [];
    return [1, -1].map(sign => {
    const bend = sign * Math.acos(Math.max(-1, Math.min(1, c)));
    const shoulder = Math.atan2(z, r) - Math.atan2(lower*Math.sin(bend), g.upperArm + lower*Math.cos(bend));
    return [yaw, deg(shoulder), deg(bend - offset)];
    });
  });
}
// Calibration contains measured joint angles at each saved pulse endpoint.
export function toPulses(angles, axes, calibration) {
  if (!calibration || calibration.length !== 3) return null;
  const pulses = angles.map((angle, i) => {
    const {low, high} = calibration[i];
    if (![low, high].every(Number.isFinite) || Math.abs(high-low) < 0.01) return NaN;
    return Math.round(axes[i].min_us + (angle-low) / (high-low) * (axes[i].max_us-axes[i].min_us));
  });
  return pulses.every((p,i) => Number.isFinite(p) && p >= axes[i].min_us && p <= axes[i].max_us) ? pulses : null;
}
export function fromPulses(axes, calibration) {
  return axes.slice(0,3).map((a,i) => calibration[i].low +
    (a.current_us-a.min_us)/(a.max_us-a.min_us)*(calibration[i].high-calibration[i].low));
}
