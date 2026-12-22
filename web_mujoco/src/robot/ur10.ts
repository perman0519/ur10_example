export type Joints = readonly number[];

export const jointNames = [
  'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint', 'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
] as const;
export const jointLabels = ['Base', 'Shoulder', 'Elbow', 'Wrist 1', 'Wrist 2', 'Wrist 3'] as const;
export const maxTorque = [330, 330, 150, 56, 56, 56] as const;

export const radians = (degrees: number) => (degrees * Math.PI) / 180;
export const degrees = (radians: number) => (radians * 180) / Math.PI;

export const home: Joints = [-20, -118, 118, -90, -90, -45].map(radians);
