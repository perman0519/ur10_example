import type { Session } from '../app/session.ts';
import type { Words } from '../app/text.ts';
import { radians } from '../robot/ur10.ts';
import type { CameraPose } from '../view/stage.ts';
import type { Viewer } from '../view/viewer.ts';
import type { Point } from './overlay.ts';
import { gestures, type StepName, type TourWords } from './text.ts';

export type Target = string | { name: string; bodies: readonly string[] };

export interface Scene {
  session: Session;
  viewer: Viewer;
  words: Words;
  tour: TourWords;
  touch: boolean;
  compact: boolean;
  kept: boolean;
  cubeVisible: boolean;
  did: ReadonlySet<string>;
}

export interface View {
  spots: Target[];
  task?: string;
  points?: Point[];
  hint?: string;
  retry?: boolean;
}

export interface Step {
  name: StepName;
  picks?: boolean;
  advanceAfter?: number;
  checks: Record<string, (scene: Scene) => () => boolean>;
  view: (scene: Scene) => View;
}

const turned = radians(9);
const zoomed = 0.12;
const panned = 0.02;

const camera = (changed: (now: CameraPose, from: CameraPose) => boolean) => ({ viewer }: Scene) => {
  let from = viewer.pose();
  return () => {
    const now = viewer.pose();
    if (now.jumps !== from.jumps) from = now;
    return changed(now, from);
  };
};
const angleBetween = (a: number, b: number) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b)));

export const steps: readonly Step[] = [
  {
    name: 'welcome',
    checks: {},
    view: ({ tour, session }) => ({ spots: [], hint: session.pristine ? undefined : tour.kept }),
  },
  {
    name: 'camera',
    checks: {
      rotate: camera((now, from) => angleBetween(now.azimuth, from.azimuth) > turned || Math.abs(now.polar - from.polar) > turned),
      zoom: camera((now, from) => Math.abs(Math.log(now.distance / from.distance)) > zoomed),
      pan: camera((now, from) => now.target.distanceTo(from.target) > panned * now.distance),
    },
    view: ({ touch, tour, did }) => ({
      spots: ['#view'],
      points: gestures.map((name) => ({ term: tour.gestures[name], text: (touch ? tour.touch : tour.mouse)[name], done: did.has(name) })),
      task: tour.tryAll,
      hint: tour.viewButtons,
    }),
  },
  {
    name: 'pick',
    picks: true,
    advanceAfter: 1600,
    checks: {
      deliver: ({ session }) => {
        const { deliveries } = session;
        return () => session.deliveries > deliveries;
      },
    },
    view: ({ session, tour, words, cubeVisible, did }) => {
      if (session.activity === 'planning') return { spots: ['#view'], task: tour.planning };
      if (session.busy) return { spots: ['#view', '#steps'], task: tour.watch(words.phases[session.phase ?? 'move']) };
      if (did.has('deliver')) return { spots: ['#view'] };
      if (session.selected) return { spots: [{ name: 'tray', bodies: ['tray_green'] }, '[data-name=tray_green]'], task: tour.chooseTray };
      return {
        spots: [cubeVisible ? { name: 'cube', bodies: ['cube'] } : '#camera', '[data-name=cube]'],
        task: tour.chooseCube, hint: cubeVisible ? undefined : tour.cubeHidden, retry: session.message.tone === 'error',
      };
    },
  },
  {
    name: 'finish',
    checks: {},
    view: ({ tour: { more, returns }, compact, kept }) => ({
      spots: ['#help'],
      points: [more.plates, more.reset, ...(compact ? [more.panel] : [])].map(([term, text]) => ({ term, text })),
      hint: kept ? returns : undefined,
    }),
  },
];
