import layout from '../../mjcf/mobile.json' with { type: 'json' };
import sizes from '../../mjcf/parts.json' with { type: 'json' };
import { add, column, norm, subtract, type Vec3 } from '../robot/math.ts';
import { findBox, findPlates, isGone, lookIntoSlots, slotPoint, standing, type FoundPlate, type Pictures, type SlotState } from './perception.ts';
import type { Pose } from './planning-arms.ts';
import { kindFor, kindOf, plates, radiusOf, type Plate } from './plates.ts';
import { both, sides, type Both, type Side } from './robot.ts';
import type { Slot } from './simulation.ts';

export interface BoxSight {
  pose: Pose;
  slots: SlotState[];
}
type Known = Pick<FoundPlate, 'pose' | 'quality'>;
export type SightProblem = { kind: 'box'; detail: Side } | { kind: 'seat'; detail: Plate };

const nominal = both((side): Pose => ({ position: layout.boxes[side].position as Vec3, rotation: [0, -1, 0, 1, 0, 0, 0, 0, 1] }));
const slotName = (side: Side, index: number) => `box_${side}_slot_${layout.boxes[side].open.indexOf(index) + 1}`;
const upright = Math.sin((8 * Math.PI) / 180);
const unmoved = 0.01;

export class Sight {
  readonly boxes: Both<BoxSight | null> = both(() => null);
  private readonly known: Map<Plate, Known>;
  private readonly seen = new Set<Plate>();
  private readonly seats = new Map<Plate, string>();

  constructor(layoutPoses: Record<Plate, Pose>) {
    this.known = new Map(plates.map((name) => [name, { pose: layoutPoses[name], quality: 0 }]));
  }

  *take(pictures: Pictures, fromAbove: boolean): Generator<void, SightProblem | null> {
    const found = yield* findPlates(pictures);
    for (const side of sides) {
      const before = this.boxes[side];
      const pose = fromAbove ? yield* findBox(pictures[side], nominal[side]) : before!.pose;
      if (!pose) return { kind: 'box', detail: side };
      const slots = yield* lookIntoSlots(pictures, side, pose);
      this.boxes[side] = { pose, slots: slots.map((state, index) => (before && (state === 'unknown' || before.slots[index] === 'foam') ? before.slots[index] : state)) };
    }
    const states = new Map(this.slots().map(({ name, state }) => [name, state]));
    const lost = [...this.seats].find(([, slot]) => states.get(slot) === 'free');
    if (lost) return { kind: 'seat', detail: lost[0] };
    this.name(found);
    for (const { name, box, state } of this.slots()) {
      if (state !== 'plate' || [...this.seats.values()].includes(name)) continue;
      const plate = plates.find((each) => kindOf(each) === kindFor(box) && !this.seen.has(each) && !this.seats.has(each));
      if (plate) this.put(plate, name);
    }
    for (const [name, { pose }] of this.known) if (!this.seen.has(name) && isGone(pictures, kindOf(name), pose)) this.known.delete(name);
    return null;
  }

  private name(found: readonly FoundPlate[]) {
    this.seen.clear();
    const taken = new Set<FoundPlate>();
    const pairs = found.flatMap((plate) => [...this.known].filter(([name]) => kindOf(name) === plate.kind)
      .map(([name, { pose }]) => ({ plate, name, away: norm(subtract(plate.pose.position, pose.position)) }))).sort((a, b) => a.away - b.away);
    for (const { plate, name, away } of pairs) {
      if (taken.has(plate) || this.seen.has(name)) continue;
      taken.add(plate);
      this.seen.add(name);
      if (away > unmoved || plate.quality > this.known.get(name)!.quality) this.known.set(name, plate);
    }
  }

  put(name: Plate, slot: string) {
    this.known.delete(name);
    this.seen.delete(name);
    this.seats.set(name, slot);
    const { box, index } = this.slots().find((each) => each.name === slot)!;
    this.boxes[box]!.slots[index] = 'plate';
  }

  slots(): (Slot & { index: number; state: SlotState })[] {
    return sides.flatMap((side) => {
      const sight = this.boxes[side];
      const { open, bed } = layout.boxes[side];
      return sight ? open.map((index) => ({ name: slotName(side, index), box: side, index, state: sight.slots[index], ...slotPoint(sight.pose, index, sizes.crate.wall + bed) })) : [];
    });
  }

  freeSlots(): Slot[] {
    return this.slots().filter(({ state }) => state === 'free');
  }

  get looked(): boolean {
    return sides.every((side) => this.boxes[side] !== null);
  }

  get stored(): Plate[] {
    return plates.filter((name) => this.seats.has(name));
  }

  onRack(): { name: Plate; pose: Pose }[] {
    return plates.filter((name) => this.seen.has(name)).map((name) => ({ name, pose: this.known.get(name)!.pose }));
  }

  canGrasp(name: Plate): boolean {
    return this.seen.has(name) && Math.abs(this.known.get(name)!.pose.rotation[8]) < upright;
  }

  obstacles(): Partial<Record<Plate, Pose>> {
    const poses: Partial<Record<Plate, Pose>> = Object.fromEntries([...this.known].map(([name, { pose }]) => [name, pose]));
    const slots = new Map(this.slots().map((slot) => [slot.name, slot]));
    for (const [name, slot] of this.seats) {
      const { position, rotation } = slots.get(slot)!;
      poses[name] = standing(add(position, [0, 0, radiusOf(kindOf(name))]), column(rotation, 1));
    }
    return poses;
  }
}
