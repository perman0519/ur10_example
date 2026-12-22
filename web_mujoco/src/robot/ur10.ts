export type Joints = readonly number[];

export const jointNames = [
  'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
] as const;
export const jointLabels = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'] as const;
export const maxTorque = [330, 330, 150, 56, 56, 56] as const;

export const radians = (degrees: number) => (degrees * Math.PI) / 180;
export const degrees = (radians: number) => (radians * 180) / Math.PI;

export const home: Joints = [-36.43, -66.455, 106.442, -90.071, 131.052, 51.534].map(radians);

export const assistHome: Joints = [-161.2337, -85.6822, -112.9278, -96.6459, -140.8965, -31.3427].map(radians);
export const assistPrefix = 'ur_right_';
