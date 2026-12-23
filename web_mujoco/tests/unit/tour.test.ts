import { describe, expect, it } from 'vitest';
import { intersect, placeBubble, separate, type Box } from '../../src/tour/boxes.ts';
import { steps } from '../../src/tour/steps.ts';
import { stepNames, tourWords } from '../../src/tour/text.ts';

const box = (left: number, top: number, width: number, height: number): Box => ({ left, top, right: left + width, bottom: top + height });
const screens = {
  desktop: { screen: { width: 1440, height: 900 }, scene: box(0, 0, 1092, 900), panel: box(1092, 0, 348, 900) },
  phone: { screen: { width: 390, height: 844 }, scene: box(0, 0, 390, 398), panel: box(0, 398, 390, 446) },
};
const bubble = { width: 324, height: 200 };
const at = ({ x, y }: { x: number; y: number }) => box(x, y, bubble.width, bubble.height);

describe.skip('placing the bubble', () => {
  for (const [name, { screen, scene, panel }] of Object.entries(screens)) {
    it(`stays on screen and off the highlighted parts (${name})`, () => {
      for (const spot of [
        box(panel.left + 10, panel.top + 60, 120, 40), box(panel.left + 10, screen.height - 60, 300, 40),
        box(scene.left + 5, scene.top + 5, 60, 40), box(scene.right - 60, scene.bottom - 60, 50, 50),
      ]) {
        const place = at(placeBubble(bubble, screen, { avoid: [spot], scene, panel, centred: false }, null));
        expect(place.left).toBeGreaterThanOrEqual(0);
        expect(place.top).toBeGreaterThanOrEqual(0);
        expect(place.right).toBeLessThanOrEqual(screen.width);
        expect(place.bottom).toBeLessThanOrEqual(screen.height);
        expect(intersect(place, spot)).toBeNull();
      }
    });

    it(`leaves the 3D view free when nothing in the panel is highlighted (${name})`, () => {
      const place = at(placeBubble(bubble, screen, { avoid: [], scene, panel, centred: false }, null));
      expect(intersect(place, scene)).toBeNull();
    });
  }

  it('does not jump while its place is still good, and moves when it is not', () => {
    const { screen, scene, panel } = screens.desktop;
    const first = placeBubble(bubble, screen, { avoid: [box(1100, 100, 300, 40)], scene, panel, centred: false }, null);
    const again = placeBubble(bubble, screen, { avoid: [box(1100, 110, 300, 40)], scene, panel, centred: false }, first);
    expect(again).toEqual(first);
    const covered = at(first);
    const moved = at(placeBubble(bubble, screen, { avoid: [covered], scene, panel, centred: false }, first));
    expect(intersect(moved, covered)).toBeNull();
  });
});

describe.skip('holes in the panel guard', () => {
  it('joins overlapping holes, so that no part is counted twice', () => {
    const joined = separate([box(0, 0, 10, 10), box(30, 0, 10, 10), box(5, 5, 30, 10), box(100, 100, 5, 5)]);
    expect(joined).toHaveLength(2);
    for (const a of joined) for (const b of joined) if (a !== b) expect(intersect(a, b)).toBeNull();
    expect(joined).toContainEqual({ left: 0, top: 0, right: 40, bottom: 15 });
  });
});

describe.skip('steps', () => {
  it('has words for every step in both languages', () => {
    expect(steps.map(({ name }) => name)).toEqual([...stepNames]);
    const collect = (value: unknown): string[] => typeof value === 'string' ? [value]
      : typeof value === 'function' ? [String((value as (...args: unknown[]) => unknown)(1, 2))]
      : value && typeof value === 'object' ? Object.values(value).flatMap(collect) : [];
    for (const text of collect(tourWords.en)) expect(text).not.toMatch(/[ㄱ-힣]/);
    expect(collect(tourWords.ko)).toHaveLength(collect(tourWords.en).length);
    for (const text of [...collect(tourWords.ko), ...collect(tourWords.en)]) expect(text.length).toBeGreaterThan(0);
  });
});
