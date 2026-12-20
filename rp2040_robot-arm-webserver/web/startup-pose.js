import {forward,toPulses} from './kinematics.js';

export function shoulderUprightStartupPose(axes,calibration) {
  if(!calibration||axes.some(axis=>axis.enabled))return null;
  const angles=[0,90,-90]; // Base centered, shoulder upright, elbow bent forward 90 degrees.
  const pulses=toPulses(angles,axes,calibration);
  return pulses?{point:forward(angles),pulses:[...pulses,axes[3].target_us]}:null;
}
