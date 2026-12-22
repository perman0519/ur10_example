export interface Box {
  left: number;
  top: number;
  right: number;
  bottom: number;
}

export interface Size {
  width: number;
  height: number;
}

const margin = 12;
const gap = 14;
const settled = 0.15;

const area = ({ left, top, right, bottom }: Box) => Math.max(0, right - left) * Math.max(0, bottom - top);

export function intersect(a: Box, b: Box): Box | null {
  const box = {
    left: Math.max(a.left, b.left), top: Math.max(a.top, b.top),
    right: Math.min(a.right, b.right), bottom: Math.min(a.bottom, b.bottom),
  };
  return box.right > box.left && box.bottom > box.top ? box : null;
}

export const grow = ({ left, top, right, bottom }: Box, by: number): Box =>
  ({ left: left - by, top: top - by, right: right + by, bottom: bottom + by });

export const around = (a: Box, b: Box): Box => ({
  left: Math.min(a.left, b.left), top: Math.min(a.top, b.top),
  right: Math.max(a.right, b.right), bottom: Math.max(a.bottom, b.bottom),
});

export function separate(boxes: readonly Box[]): Box[] {
  const result: Box[] = [];
  for (let box of boxes) {
    for (let index = 0; index < result.length; ) {
      if (intersect(result[index], box)) {
        box = around(result.splice(index, 1)[0], box);
        index = 0;
      } else ++index;
    }
    result.push(box);
  }
  return result;
}

const between = (value: number, low: number, high: number) => Math.min(Math.max(value, low), Math.max(low, high));

export function placeBubble(
  size: Size, screen: Size, { avoid, scene, panel, centred }: { avoid: readonly Box[]; scene: Box | null; panel: Box; centred: boolean },
  now: { x: number; y: number } | null,
): { x: number; y: number } {
  const { width, height } = size;
  const inside = ({ x, y }: { x: number; y: number }) => ({
    x: Math.round(between(x, margin, screen.width - margin - width)),
    y: Math.round(between(y, margin, screen.height - margin - height)),
  });
  if (centred) return inside({ x: (screen.width - width) / 2, y: (screen.height - height) / 2 });
  const cost = ({ x, y }: { x: number; y: number }) => {
    const bubble = { left: x, top: y, right: x + width, bottom: y + height };
    let total = 0;
    let nearest = avoid.length ? Infinity : 0;
    for (const box of avoid) {
      const shared = intersect(bubble, box);
      if (shared) total += 20 + (100 * area(shared)) / Math.min(area(box), area(bubble));
      nearest = Math.min(nearest, Math.hypot(
        Math.max(0, box.left - bubble.right, bubble.left - box.right), Math.max(0, box.top - bubble.bottom, bubble.top - box.bottom)));
    }
    const hidden = scene && intersect(bubble, scene);
    if (hidden) total += area(hidden) / area(bubble);
    return total + nearest / Math.hypot(screen.width, screen.height);
  };

  const places: { x: number; y: number }[] = [];
  for (const region of [{ left: 0, top: 0, right: screen.width, bottom: screen.height }, panel])
    for (const x of [(region.left + region.right - width) / 2, region.left + margin, region.right - margin - width])
      for (const y of [region.top + margin, (region.top + region.bottom - height) / 2, region.bottom - margin - height]) places.push({ x, y });
  for (const { left, top, right, bottom } of avoid) {
    for (const y of [top, (top + bottom - height) / 2, bottom - height]) places.push({ x: left - gap - width, y }, { x: right + gap, y });
    for (const x of [(left + right - width) / 2, left, right - width]) places.push({ x, y: top - gap - height }, { x, y: bottom + gap });
  }

  const ranked = places.map(inside).map((place) => ({ place, cost: cost(place) }));
  const best = ranked.reduce((a, b) => (b.cost < a.cost - 1e-6 ? b : a));
  const current = now && inside(now);
  return current && cost(current) <= best.cost + settled ? current : best.place;
}
