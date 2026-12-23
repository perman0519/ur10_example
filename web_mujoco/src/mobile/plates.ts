import layout from '../../mjcf/mobile.json' with { type: 'json' };
import sizes from '../../mjcf/parts.json' with { type: 'json' };
import { sides, type Side } from './robot.ts';

export const kinds = ['disc', 'ring'] as const;
export type Kind = (typeof kinds)[number];
export type Plate = `${Kind}_${number}`;

const count = { disc: layout.rack.discs, ring: layout.rack.rings };
export const plates: readonly Plate[] = kinds.flatMap((kind) => Array.from({ length: count[kind] }, (_, index): Plate => `${kind}_${index + 1}`));
export const kindOf = (name: Plate) => name.split('_')[0] as Kind;
export const leadOf = (kind: Kind): Side => sides.find((side) => layout.boxes[side].holds === kind)!;
export const kindFor = (side: Side) => layout.boxes[side].holds as Kind;
export const radiusOf = (kind: Kind) => sizes[kind].outer / 2;
export const plateThickness = sizes.disc.thickness;
