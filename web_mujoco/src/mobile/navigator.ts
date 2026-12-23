import { cornerReach, dockLength, dockPose, lasting, referenceAt, smoothTrack, timeTrack, waypoints, wrap, type Pose2, type Reference } from './route.ts';

export interface DockError {
  along: number;
  across: number;
  heading: number;
}

export type NavigatorState = 'travelling' | 'docking' | 'settling' | 'backing' | 'docked' | 'failed';

export const dockTolerance = { position: 0.005, heading: (0.3 * Math.PI) / 180 } as const;
const fine = { position: 0.0015, heading: (0.08 * Math.PI) / 180 } as const;
const gains = { along: 2.5, across: 18, heading: 7.6 } as const;
const settle = { along: 2, heading: 2.5, speed: 0.04, turn: 0.12, still: 0.4, patience: 6 } as const;
const backing = 0.6;
const attempts = 2;
const astray = 0.25;

export function dockError([x, y, heading]: Pose2): DockError {
  const [dx, dy] = [dockPose[0] - x, dockPose[1] - y];
  const [c, s] = [Math.cos(dockPose[2]), Math.sin(dockPose[2])];
  return { along: dx * c + dy * s, across: -dx * s + dy * c, heading: wrap(dockPose[2] - heading) };
}

const within = ({ along, across, heading }: DockError, { position, heading: angle }: { position: number; heading: number }) =>
  Math.abs(along) < position && Math.abs(across) < position && Math.abs(heading) < angle;

const clamp = (value: number, most: number) => Math.min(Math.max(value, -most), most);

export class Navigator {
  state: NavigatorState = 'travelling';
  retries = 0;
  readonly track = smoothTrack(waypoints, cornerReach);
  private references: Reference[] = timeTrack(this.track, dockLength);
  private time = 0;
  private still = 0;
  remaining = this.track.length;

  get travelled(): number {
    return this.track.length - this.remaining;
  }

  private line(from: number, to: number): Reference[] {
    const [x, y, heading] = dockPose;
    const at = (distance: number) => [x - distance * Math.cos(heading), y - distance * Math.sin(heading)] as const;
    const references = timeTrack(smoothTrack([at(Math.max(from, to)), at(Math.min(from, to))], 0), Infinity);
    if (to < from) return references;
    return references.map((_, index) => {
      const { pose, speed, travelled } = references[references.length - 1 - index];
      return { pose, speed: -speed, turn: 0, travelled };
    });
  }

  update(pose: Pose2, elapsed: number): { speed: number; turn: number } {
    if (this.state === 'docked' || this.state === 'failed') return { speed: 0, turn: 0 };
    this.time += elapsed;
    this.remaining = this.state === 'travelling' ? this.track.length - referenceAt(this.references, this.time).travelled : Math.hypot(dockPose[0] - pose[0], dockPose[1] - pose[1]);
    if (this.state === 'settling') return this.settle(pose, elapsed);
    const { pose: [x, y, heading], speed, turn, travelled } = referenceAt(this.references, this.time);
    if (this.state === 'travelling' && travelled >= this.track.length - dockLength) this.state = 'docking';
    const [dx, dy] = [x - pose[0], y - pose[1]];
    const [c, s] = [Math.cos(pose[2]), Math.sin(pose[2])];
    const [along, across, off] = [dx * c + dy * s, -dx * s + dy * c, wrap(heading - pose[2])];
    if (Math.hypot(dx, dy) > astray) {
      this.state = 'failed';
      return { speed: 0, turn: 0 };
    }
    if (this.time >= lasting(this.references)) {
      this.time = 0;
      this.still = 0;
      if (this.state === 'backing') {
        this.state = 'docking';
        this.references = this.line(backing, 0);
      } else this.state = 'settling';
    }
    return { speed: speed * Math.cos(off) + gains.along * along, turn: turn + speed * gains.across * across + Math.abs(speed) * gains.heading * Math.sin(off) };
  }

  private settle(pose: Pose2, elapsed: number): { speed: number; turn: number } {
    const error = dockError(pose);
    this.still = Math.abs(error.along) < fine.position && Math.abs(error.heading) < fine.heading ? this.still + elapsed : 0;
    if (this.still > settle.still && within(error, dockTolerance)) {
      this.state = 'docked';
      return { speed: 0, turn: 0 };
    }
    if (this.still > settle.still || this.time > settle.patience) {
      this.time = 0;
      if (this.retries === attempts) this.state = 'failed';
      else {
        ++this.retries;
        this.state = 'backing';
        this.references = this.line(0, backing);
      }
      return { speed: 0, turn: 0 };
    }
    return { speed: clamp(settle.along * error.along, settle.speed), turn: clamp(settle.heading * error.heading, settle.turn) };
  }
}
