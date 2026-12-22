import type { Failure, Phase } from '../planning/planner.ts';
import type { ObjectName, TrayName } from '../sim/scene.ts';

export const objectText: Record<ObjectName, string> = { cube: '빨간 큐브', cylinder: '노란 원기둥', block: '보라 블록' };
export const trayText: Record<TrayName, string> = { tray_green: '초록 상자', tray_blue: '파란 상자' };

export const phaseText: Record<Phase, string> = {
  move: '이동', rise: '접근', approach: '접근', descend: '하강', grasp: '파지', lift: '상승',
  transfer: '이동', lower: '상자로 하강', release: '놓기', retreat: '상자에서 상승', return: '복귀',
};
export const phaseSteps: { label: string; phases: Phase[] }[] = [
  { label: '접근', phases: ['rise', 'approach'] },
  { label: '하강', phases: ['descend'] },
  { label: '파지', phases: ['grasp'] },
  { label: '상승', phases: ['lift'] },
  { label: '이동', phases: ['transfer'] },
  { label: '놓기', phases: ['lower', 'release'] },
  { label: '복귀', phases: ['retreat', 'return'] },
];

const parts: [RegExp, string][] = [
  [/^table_(top|profile_table)$/, '작업대'],
  [/^table_floor$/, '바닥'],
  [/^table_/, '작업대 다리·선반'],
  [/^tray_green/, '초록 상자'],
  [/^tray_blue/, '파란 상자'],
  [/^cube$/, '큐브'],
  [/^cylinder$/, '원기둥'],
  [/^block$/, '블록'],
  [/^carried$/, '들고 있는 물체'],
  [/^rg2_/, '그리퍼'],
  [/^base_link/, '베이스'],
  [/^shoulder_link$/, '어깨'],
  [/^upper_arm_link$/, '상완'],
  [/^forearm_link$/, '전완'],
  [/^wrist_\d_link$/, '손목'],
];
const partText = (name: string) => parts.find(([pattern]) => pattern.test(name))?.[1] ?? name;

export function pairText(pair: string): string {
  const [first, second] = pair.split(' / ').map(partText);
  return `${first} ↔ ${second}`;
}

export function pairsText(pairs: readonly string[]): string {
  return [...new Set(pairs.map(pairText))].slice(0, 2).join(', ');
}

export function failureText(failure: Failure): string {
  const where = failure.phase === 'move' ? '가는 길에 ' : failure.phase ? `${phaseText[failure.phase]} 경로에서 ` : '';
  switch (failure.reason) {
    case 'collision': return `${where}충돌합니다: ${pairsText(failure.pairs ?? [])}`;
    case 'low': return `${where}로봇이 작업대에 너무 가깝습니다`;
    case 'limit': return `${where}관절 제한을 벗어납니다`;
    case 'unreachable': return failure.distance
      ? `도달할 수 없는 목표입니다 (${(failure.distance * 1000).toFixed(0)} mm 부족)`
      : '물체와 상자에 모두 닿는 팔 자세가 없습니다';
    case 'tilted': return '물체가 기울어져 있어 위에서 잡을 수 없습니다';
    case 'wide': return '물체가 그리퍼보다 넓습니다';
    case 'full': return '상자에 빈자리가 없습니다';
  }
}
