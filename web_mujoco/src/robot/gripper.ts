export const widestGrip = 0.1;
export const fingerJoints = ['left_outer', 'left_finger', 'left_inner', 'right_outer', 'right_finger', 'right_inner'] as const;

const link = 0.055;
const restAngle = 0.7672;
const pivot = 0.017178;
const fingertip = 0.0189;
const pads = 0.0092;

export function gripperAngle(width: number): number {
  const side = ((Math.min(Math.max(width, 0), widestGrip) + pads) / 2 + fingertip - pivot) / link;
  return Math.acos(Math.min(side, 1)) - restAngle;
}

export function gripperWidth(angle: number): number {
  return 2 * (link * Math.cos(angle + restAngle) + pivot - fingertip) - pads;
}

export function fingertipRise(width: number): number {
  return link * (Math.sin(gripperAngle(0) + restAngle) - Math.sin(gripperAngle(width) + restAngle));
}

export function jointTorque(force: number, width: number): number {
  return 2 * force * link * Math.sin(gripperAngle(width) + restAngle);
}

export const pad = {
  position: [-0.0004, fingertip + pads / 4, 0.0365],
  halfSize: [0.01, pads / 4, 0.0163],
} as const;
