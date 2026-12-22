import type { Failure, Phase } from '../planning/planner.ts';
import type { ObjectName, TrayName } from '../sim/scene.ts';
import type { Mode } from './session.ts';

export type Language = 'ko' | 'en';

const pages = {
  ko: {
    title: 'UR10 웹 시뮬레이터', subtitle: 'MuJoCo WASM 물리',
    view: 'UR10 로봇과 작업대의 3D 화면', stage: '3D 화면', panel: '제어 패널', modes: '제어 모드', drawer: '조작 패널 접기/펼치기',
    phase: '동작', contact: '접촉', speed: '배속', joints: '관절', camera: '시점 초기화', views: '시점', topView: '탑뷰', frontView: '정면', sideView: '옆면', switchLanguage: 'Switch to English',
    actualTick: '눈금은 현재 관절값입니다.',
    handle: '3D 핸들', moveHandle: '이동 핸들', turnHandle: '회전 핸들',
    frame: '베이스 좌표계, 닫힌 손끝 기준. 회전은 Rz(Yaw)·Ry(Pitch)·Rx(Roll) 순서입니다.', goalReset: '목표를 현재 TCP로',
    objects: '옮길 물체', trays: '놓을 상자', clickHint: '3D 화면에서 직접 골라도 됩니다. 물체는 손가락과의 마찰만으로 들립니다.',
    width: 'RG2 폭', ghost: '목표 자세(ghost) 표시', licenses: '오픈소스 라이선스',
    execute: '실행', pause: '일시정지', resume: '재개', stop: '중지', home: 'Home', reset: 'Reset',
  },
  en: {
    title: 'UR10 Web Simulator', subtitle: 'MuJoCo WASM physics',
    view: '3D view of the UR10 robot and its table', stage: '3D view', panel: 'Control panel', modes: 'Control mode', drawer: 'Collapse or expand the controls',
    phase: 'State', contact: 'Contact', speed: 'Speed', joints: 'Joints', camera: 'Reset view', views: 'Viewpoint', topView: 'Top', frontView: 'Front', sideView: 'Side', switchLanguage: '한국어로 바꾸기',
    actualTick: 'The tick shows the current joint value.',
    handle: '3D handle', moveHandle: 'Move', turnHandle: 'Rotate',
    frame: 'Base frame, measured at the closed fingertips. Rotation is Rz(Yaw)·Ry(Pitch)·Rx(Roll).', goalReset: 'Set target to current TCP',
    objects: 'Object to move', trays: 'Destination tray', clickHint: 'You can also pick them in the 3D view. Objects are held by finger friction alone.',
    width: 'RG2 opening', ghost: 'Show target pose (ghost)', licenses: 'Open-source licenses',
    execute: 'Execute', pause: 'Pause', resume: 'Resume', stop: 'Stop', home: 'Home', reset: 'Reset',
  },
};
export type PageText = keyof typeof pages.ko;

const partPatterns = [
  [/^table_(top|profile_table)$/, 'table'], [/^table_floor$/, 'floor'], [/^table_/, 'frame'],
  [/^tray_green/, 'greenTray'], [/^tray_blue/, 'blueTray'],
  [/^cube$/, 'cube'], [/^cylinder$/, 'cylinder'], [/^block$/, 'block'], [/^carried$/, 'carried'],
  [/^rg2_/, 'gripper'], [/^base_link/, 'base'], [/^shoulder_link$/, 'shoulder'], [/^upper_arm_link$/, 'upperArm'],
  [/^forearm_link$/, 'forearm'], [/^wrist_\d_link$/, 'wrist'],
] as const;
type Part = (typeof partPatterns)[number][1];

const nameParts = (parts: Record<Part, string>) => (pairs: readonly string[]): string => {
  const partText = (name: string) => {
    const known = partPatterns.find(([pattern]) => pattern.test(name));
    return known ? parts[known[1]] : name;
  };
  return [...new Set(pairs.map((pair) => pair.split(' / ').map(partText).join(' ↔ ')))].slice(0, 2).join(', ');
};
const millimetres = (metres: number) => `${(metres * 1000).toFixed(0)} mm`;

export interface Words {
  language: Language;
  page: Record<PageText, string>;
  objects: Record<ObjectName, string>;
  trays: Record<TrayName, string>;
  phases: Record<Phase, string>;
  steps: readonly string[];
  idle: string;
  planning: string;
  onTable: string;
  onFloor: string;
  noContact: string;
  guide: Record<Mode, string>;
  arrived: string;
  stopped: string;
  demoStopped: string;
  targetFree: string;
  targetReset: string;
  fingersLow: string;
  alreadyHome: string;
  moving: string;
  pickFirst: string;
  handsFull: string;
  searching: string;
  planCancelled: string;
  restored: string;
  downloading: string;
  preparing: string;
  noWebgl: string;
  jointAngle: (joint: string) => string;
  goalField: (field: string) => string;
  paused: (phase: Phase | null) => string;
  pairs: (pairs: readonly string[]) => string;
  collision: (pairs: readonly string[]) => string;
  holding: (name: ObjectName) => string;
  chooseTray: (name: ObjectName) => string;
  delivering: (name: ObjectName, tray: TrayName) => string;
  delivered: (name: ObjectName, tray: TrayName) => string;
  lost: (name: ObjectName) => string;
  missed: (name: ObjectName, tray: TrayName) => string;
  failure: (failure: Failure) => string;
  refused: (failure: Failure) => string;
  startFailed: (reason: string) => string;
}

export const ko: Words = {
  language: 'ko',
  page: pages.ko,
  objects: { cube: '빨간 큐브', cylinder: '노란 원기둥', block: '보라 블록' },
  trays: { tray_green: '초록 상자', tray_blue: '파란 상자' },
  phases: {
    move: '이동', rise: '접근', approach: '접근', descend: '하강', grasp: '파지', lift: '상승',
    transfer: '이동', lower: '상자로 하강', release: '놓기', retreat: '상자에서 상승', return: '복귀',
  },
  steps: ['접근', '하강', '파지', '상승', '이동', '놓기', '복귀'],
  idle: '대기',
  planning: '경로 계획',
  onTable: '작업대',
  onFloor: '바닥',
  noContact: '없음',
  guide: {
    joint: '슬라이더로 목표 자세를 정하고 실행을 누르세요.',
    ik: '3D 핸들을 끌거나 좌표를 입력해 목표를 정하세요.',
    pick: '옮길 물체를 고르고 상자를 선택하세요.',
  },
  arrived: '목표 자세에 도착했습니다.',
  stopped: '정지했습니다. 현재 자세를 유지합니다.',
  demoStopped: '데모를 중지했습니다. 현재 자세를 유지합니다.',
  targetFree: '목표에 갈 수 있습니다. 실행을 누르세요.',
  targetReset: '목표를 현재 TCP로 되돌렸습니다.',
  fingersLow: '이 폭에서는 손끝이 작업대에 닿습니다.',
  alreadyHome: '이미 Home 자세입니다.',
  moving: '충돌 검사를 통과한 경로로 이동합니다.',
  pickFirst: '먼저 옮길 물체를 고르세요.',
  handsFull: '그리퍼가 물체를 잡고 있습니다. Joint 모드에서 그리퍼를 먼저 여세요.',
  searching: '충돌 없는 경로를 찾는 중입니다.',
  planCancelled: '경로 계획을 취소했습니다.',
  restored: '초기 상태로 되돌렸습니다.',
  downloading: '물리 엔진과 로봇 모델을 내려받는 중',
  preparing: '장면을 준비하는 중',
  noWebgl: '이 브라우저는 WebGL2를 지원하지 않습니다.',
  jointAngle: (joint) => `${joint} 각도`,
  goalField: (field) => `목표 ${field}`,
  paused: (phase) => (phase ? `일시정지 (${ko.phases[phase]})` : '일시정지'),
  pairs: nameParts({
    table: '작업대', floor: '바닥', frame: '작업대 다리·선반', greenTray: '초록 상자', blueTray: '파란 상자',
    cube: '큐브', cylinder: '원기둥', block: '블록', carried: '들고 있는 물체', gripper: '그리퍼',
    base: '베이스', shoulder: '어깨', upperArm: '상완', forearm: '전완', wrist: '손목',
  }),
  collision: (pairs) => `충돌 ${ko.pairs(pairs)}`,
  holding: (name) => `${ko.objects[name]} 파지`,
  chooseTray: (name) => `${ko.objects[name]}을(를) 놓을 상자를 선택하세요.`,
  delivering: (name, tray) => `${ko.objects[name]} → ${ko.trays[tray]}`,
  delivered: (name, tray) => `${ko.objects[name]} → ${ko.trays[tray]} 배치 완료`,
  lost: (name) => `파지 실패: ${ko.objects[name]}이(가) 손가락 사이에 없습니다.`,
  missed: (name, tray) => `배치 실패: ${ko.objects[name]}이(가) ${ko.trays[tray]} 안에 없습니다.`,
  failure: ({ phase, reason, pairs, distance }) => {
    const where = phase === 'move' ? '가는 길에 ' : phase ? `${ko.phases[phase]} 경로에서 ` : '';
    switch (reason) {
      case 'collision': return `${where}충돌합니다: ${ko.pairs(pairs ?? [])}`;
      case 'low': return `${where}로봇이 작업대에 너무 가깝습니다`;
      case 'limit': return `${where}관절 제한을 벗어납니다`;
      case 'unreachable': return distance ? `도달할 수 없는 목표입니다 (${millimetres(distance)} 부족)` : '물체와 상자에 모두 닿는 팔 자세가 없습니다';
      case 'tilted': return '물체가 기울어져 있어 위에서 잡을 수 없습니다';
      case 'wide': return '물체가 그리퍼보다 넓습니다';
      case 'full': return '상자에 빈자리가 없습니다';
    }
  },
  refused: (failure) => `실행하지 않았습니다. ${ko.failure(failure)}`,
  startFailed: (reason) => `시뮬레이터를 시작하지 못했습니다. ${reason}`,
};

export const en: Words = {
  language: 'en',
  page: pages.en,
  objects: { cube: 'Red cube', cylinder: 'Yellow cylinder', block: 'Purple block' },
  trays: { tray_green: 'Green tray', tray_blue: 'Blue tray' },
  phases: {
    move: 'Moving', rise: 'Approach', approach: 'Approach', descend: 'Descend', grasp: 'Grasp', lift: 'Lift',
    transfer: 'Transfer', lower: 'Lower into tray', release: 'Release', retreat: 'Rise from tray', return: 'Return',
  },
  steps: ['Reach', 'Down', 'Grip', 'Lift', 'Move', 'Place', 'Back'],
  idle: 'Idle',
  planning: 'Planning',
  onTable: 'Table',
  onFloor: 'Floor',
  noContact: 'None',
  guide: {
    joint: 'Set a target pose with the sliders, then press Execute.',
    ik: 'Drag the 3D handle or type coordinates to set a target.',
    pick: 'Choose an object, then choose a tray.',
  },
  arrived: 'Reached the target pose.',
  stopped: 'Stopped. Holding the current pose.',
  demoStopped: 'Demo stopped. Holding the current pose.',
  targetFree: 'The target is reachable. Press Execute.',
  targetReset: 'The target is back at the current TCP.',
  fingersLow: 'The fingertips would touch the table at this opening.',
  alreadyHome: 'Already at Home.',
  moving: 'Following a collision-checked path.',
  pickFirst: 'Choose an object first.',
  handsFull: 'The gripper is holding an object. Open it in Joint mode first.',
  searching: 'Looking for a collision-free path.',
  planCancelled: 'Planning cancelled.',
  restored: 'Back to the initial state.',
  downloading: 'Downloading the physics engine and the robot model',
  preparing: 'Preparing the scene',
  noWebgl: 'This browser does not support WebGL2.',
  jointAngle: (joint) => `${joint} angle`,
  goalField: (field) => `Target ${field}`,
  paused: (phase) => (phase ? `Paused (${en.phases[phase]})` : 'Paused'),
  pairs: nameParts({
    table: 'table', floor: 'floor', frame: 'table frame', greenTray: 'green tray', blueTray: 'blue tray',
    cube: 'cube', cylinder: 'cylinder', block: 'block', carried: 'held object', gripper: 'gripper',
    base: 'base', shoulder: 'shoulder', upperArm: 'upper arm', forearm: 'forearm', wrist: 'wrist',
  }),
  collision: (pairs) => `Collision: ${en.pairs(pairs)}`,
  holding: (name) => `Holding ${en.objects[name].toLowerCase()}`,
  chooseTray: (name) => `Choose a tray for the ${en.objects[name].toLowerCase()}.`,
  delivering: (name, tray) => `${en.objects[name]} → ${en.trays[tray].toLowerCase()}`,
  delivered: (name, tray) => `${en.objects[name]} placed in the ${en.trays[tray].toLowerCase()}.`,
  lost: (name) => `Grasp failed: the ${en.objects[name].toLowerCase()} is not between the fingers.`,
  missed: (name, tray) => `Placing failed: the ${en.objects[name].toLowerCase()} is not in the ${en.trays[tray].toLowerCase()}.`,
  failure: ({ phase, reason, pairs, distance }) => {
    const where = phase === 'move' ? ' on the way' : phase ? ` during "${en.phases[phase]}"` : '';
    switch (reason) {
      case 'collision': return `Collision${where}: ${en.pairs(pairs ?? [])}`;
      case 'low': return `The robot gets too close to the table${where}`;
      case 'limit': return `A joint limit is exceeded${where}`;
      case 'unreachable': return distance ? `Target out of reach (${millimetres(distance)} short)` : 'No arm pose reaches both the object and the tray';
      case 'tilted': return 'The object is tilted and cannot be grasped from above';
      case 'wide': return 'The object is wider than the gripper';
      case 'full': return 'The tray has no free spot';
    }
  },
  refused: (failure) => `Not executed. ${en.failure(failure)}`,
  startFailed: (reason) => `The simulator could not start. ${reason}`,
};

export const phaseSteps: readonly (readonly Phase[])[] = [
  ['rise', 'approach'], ['descend'], ['grasp'], ['lift'], ['transfer'], ['lower', 'release'], ['retreat', 'return'],
];

const storageKey = 'ur10-language';

export function preferredWords(): Words {
  let stored: string | null = null;
  try {
    stored = localStorage.getItem(storageKey);
  } catch {
    stored = null;
  }
  return (stored ?? navigator.language).startsWith('ko') ? ko : en;
}

export function rememberLanguage(language: Language) {
  try {
    localStorage.setItem(storageKey, language);
  } catch {
    return;
  }
}
