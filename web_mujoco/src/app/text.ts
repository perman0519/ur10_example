import type { Failure, Phase } from '../planning/planner.ts';
import { isCrate, isObject, isPlate, objectKind, type ItemName, type ObjectKind, type ObjectName, type PlaceName, type PlateKind, type PlateName } from '../sim/scene.ts';
import type { Mode } from './session.ts';

export type Language = 'ko' | 'en';

const pages = {
  ko: {
    title: 'UR10 웹 시뮬레이터', subtitle: 'MuJoCo WASM 물리',
    view: 'UR10 로봇과 작업대의 3D 화면', stage: '3D 화면', panel: '제어 패널', modes: '제어 모드', drawer: '조작 패널 접기/펼치기',
    phase: '동작', contact: '접촉', speed: '배속', joints: '관절', camera: '시점 초기화', views: '시점', topView: '탑뷰', frontView: '정면', sideView: '옆면', help: '사용법 튜토리얼 열기', switchLanguage: 'Switch to English',
    simulators: '시뮬레이터 선택', fixedMode: '고정형 셀', mobileMode: '모바일 양팔',
    actualTick: '눈금은 현재 관절값입니다.',
    handle: '3D 핸들', moveHandle: '이동 핸들', turnHandle: '회전 핸들',
    frame: '작업대 좌표계, 닫힌 손끝 기준. 회전은 Rz(Yaw)·Ry(Pitch)·Rx(Roll) 순서입니다.', goalReset: '목표를 현재 TCP로',
    objects: '옮길 물체', trays: '놓을 곳', clickHint: '3D 화면에서 직접 골라도 됩니다. 링과 원형판은 양팔로 잡아 칸막이 상자에 넣고, 눕힌 판은 먼저 세웁니다. 나머지는 한 팔로 작은 상자에 놓습니다.',
    width: 'RG2 폭', ghost: '목표 자세(ghost) 표시', licenses: '오픈소스 라이선스',
    add: '물체 추가', remove: '고른 물체 치우기', dragHint: '작은 물체와 인형은 3D 화면에서 끌어 옮길 수 있습니다. Reset은 처음 배치로 되돌립니다.',
    execute: '실행', pause: '일시정지', resume: '재개', stop: '중지', home: 'Home', reset: 'Reset',
  },
  en: {
    title: 'UR10 Web Simulator', subtitle: 'MuJoCo WASM physics',
    view: '3D view of the UR10 robot and its table', stage: '3D view', panel: 'Control panel', modes: 'Control mode', drawer: 'Collapse or expand the controls',
    phase: 'State', contact: 'Contact', speed: 'Speed', joints: 'Joints', camera: 'Reset view', views: 'Viewpoint', topView: 'Top', frontView: 'Front', sideView: 'Side', help: 'Open the tutorial', switchLanguage: '한국어로 바꾸기',
    simulators: 'Choose a simulator', fixedMode: 'Fixed cell', mobileMode: 'Mobile robot',
    actualTick: 'The tick shows the current joint value.',
    handle: '3D handle', moveHandle: 'Move', turnHandle: 'Rotate',
    frame: 'Table frame, measured at the closed fingertips. Rotation is Rz(Yaw)·Ry(Pitch)·Rx(Roll).', goalReset: 'Set target to current TCP',
    objects: 'Object to move', trays: 'Destination', clickHint: 'You can also select items in the 3D view. Both arms move rings and discs into crates, standing the flat disc up first. One arm moves other objects into trays.',
    width: 'RG2 opening', ghost: 'Show target pose (ghost)', licenses: 'Open-source licenses',
    add: 'Add an object', remove: 'Remove selected', dragHint: 'Drag small objects and teddies in the 3D view to move them. Reset restores the starting layout.',
    execute: 'Execute', pause: 'Pause', resume: 'Resume', stop: 'Stop', home: 'Home', reset: 'Reset',
  },
};
export type PageText = keyof typeof pages.ko;

const partPatterns = [
  [/^(stand|post|beam|foot|flange_.*|camera_.*)$/, 'stand'],
  [/^table_(top|profile_table)$/, 'table'], [/^table_floor$/, 'floor'], [/^(table|shelf)_/, 'frame'],
  [/^crate_\d/, 'crate'], [/^rack$/, 'rack'], [/^pedestal$/, 'pedestal'], [/^ring_\d/, 'ring'], [/^disc_\d/, 'disc'],
  [/^tray_green/, 'greenTray'], [/^tray_blue/, 'blueTray'],
  [/^cube(_\d)?$/, 'cube'], [/^cylinder(_\d)?$/, 'cylinder'], [/^block(_\d)?$/, 'block'], [/^bear_/, 'bear'], [/^carried/, 'carried'],
  [/^rg2_/, 'gripper'], [/^base_link/, 'base'], [/^shoulder_link$/, 'shoulder'], [/^upper_arm_link$/, 'upperArm'],
  [/^forearm_link$/, 'forearm'], [/^wrist_\d_link$/, 'wrist'],
] as const;
type Part = (typeof partPatterns)[number][1];

const nameParts = (parts: Record<Part, string>) => (pairs: readonly string[]): string => {
  const partText = (name: string) => {
    name = name.replace(/^right_/, '');
    const known = partPatterns.find(([pattern]) => pattern.test(name));
    return known ? parts[known[1]] : name;
  };
  return [...new Set(pairs.map((pair) => pair.split(' / ').map(partText).join(' ↔ ')))].slice(0, 2).join(', ');
};
const millimetres = (metres: number) => `${(metres * 1000).toFixed(0)} mm`;

export interface Words {
  language: Language;
  page: Record<PageText, string>;
  objects: Record<ObjectKind | PlateName, string>;
  objectName: (name: ItemName) => string;
  added: (name: ObjectName) => string;
  removed: (name: ObjectName) => string;
  noRoom: (kind: ObjectKind) => string;
  trays: Record<PlaceName, string>;
  plates: Record<PlateKind, string>;
  onRack: (count: number) => string;
  freeSlots: (count: number) => string;
  phases: Record<Phase, string>;
  steps: readonly string[];
  idle: string;
  planning: string;
  onTable: string;
  onPedestal: string;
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
  holding: (name: ItemName, both: boolean) => string;
  pairStopped: (lost: boolean) => string;
  choosePlace: (name: ItemName) => string;
  delivering: (name: ItemName, place: PlaceName) => string;
  delivered: (name: ItemName, place: PlaceName) => string;
  lost: (name: ItemName) => string;
  missed: (name: ItemName, place: PlaceName) => string;
  failure: (failure: Failure) => string;
  refused: (failure: Failure) => string;
  startFailed: (reason: string) => string;
}

function numbered(words: Words, name: ItemName): string {
  if (!isObject(name)) return words.objects[name];
  const number = name.slice(objectKind(name).length + 1);
  return number ? `${words.objects[objectKind(name)]} ${number}` : words.objects[name as ObjectKind];
}

export const ko: Words = {
  language: 'ko',
  page: pages.ko,
  objects: {
    cube: '빨간 큐브', cylinder: '노란 원기둥', block: '보라 블록', bear_brown: '갈색 인형', bear_white: '흰 인형',
    ring_1: '1번 링', ring_2: '2번 링', ring_3: '3번 링', ring_4: '4번 링', ring_5: '5번 링',
    disc_1: '1번 원형판', disc_2: '2번 원형판', disc_3: '눕힌 원형판',
  },
  objectName: (name) => numbered(ko, name),
  added: (name) => `${ko.objectName(name)} 추가. 3D 화면에서 끌어 옮길 수 있습니다.`,
  removed: (name) => `${ko.objectName(name)} 치움.`,
  noRoom: (kind) => `${ko.objects[kind]} 놓을 빈자리가 없습니다. 다른 물체를 옮기거나 치우세요.`,
  trays: { tray_green: '초록 상자', tray_blue: '파란 상자', crate_1: '칸막이 상자 1', crate_2: '칸막이 상자 2' },
  plates: { ring: '링', disc: '원형판' },
  onRack: (count) => `랙에 ${count}개`,
  freeSlots: (count) => `빈칸 ${count}개`,
  phases: {
    move: '이동', rise: '접근', approach: '접근', descend: '하강', grasp: '파지', raise: '세우기', lift: '상승',
    transfer: '이동', lower: '상자로 하강', release: '놓기', retreat: '상자에서 상승', return: '복귀',
  },
  steps: ['접근', '하강', '파지', '상승', '이동', '놓기', '복귀'],
  idle: '대기',
  planning: '경로 계획',
  onTable: '작업대',
  onPedestal: '받침 위',
  onFloor: '바닥',
  noContact: '없음',
  guide: {
    joint: '슬라이더로 목표 자세를 정하고 실행을 누르세요.',
    ik: '3D 핸들을 끌거나 좌표를 입력해 목표를 정하세요.',
    pick: '옮길 물체를 고르고 놓을 상자를 선택하세요.',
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
    stand: '양팔 지지대', table: '작업대', floor: '바닥', frame: '작업대 다리·선반', greenTray: '초록 상자', blueTray: '파란 상자',
    cube: '큐브', cylinder: '원기둥', block: '블록', bear: '곰 인형', carried: '들고 있는 물체', gripper: '그리퍼',
    crate: '칸막이 상자', rack: '랙', pedestal: '받침', ring: '링', disc: '원형판',
    base: '베이스', shoulder: '어깨', upperArm: '상완', forearm: '전완', wrist: '손목',
  }),
  collision: (pairs) => `충돌 ${ko.pairs(pairs)}`,
  holding: (name, both) => `${ko.objectName(name)} ${both ? '양팔 파지' : '파지'}`,
  pairStopped: (lost) => `${lost ? '파지 실패 또는 칸 정렬 오류로 양팔을 멈췄습니다.' : '양팔 이송을 중지했습니다.'} Reset을 눌러 다시 시작하세요.`,
  choosePlace: (name) => `${ko.objectName(name)}을(를) 놓을 ${isPlate(name) ? '칸막이 상자' : '초록·파란 상자'}를 선택하세요.`,
  delivering: (name, place) => `${ko.objectName(name)} → ${ko.trays[place]}`,
  delivered: (name, place) => `${ko.objectName(name)} → ${ko.trays[place]} ${isCrate(place) ? '빈칸에 삽입' : '배치'} 완료`,
  lost: (name) => `파지 실패: ${ko.objectName(name)}이(가) 손가락 사이에 없습니다.`,
  missed: (name, place) => `배치 실패: ${ko.objectName(name)}이(가) ${ko.trays[place]}${isCrate(place) ? '의 칸' : ''} 안에 없습니다.`,
  failure: ({ phase, reason, pairs, distance }) => {
    const where = phase === 'move' ? '가는 길에 ' : phase ? `${ko.phases[phase]} 경로에서 ` : '';
    switch (reason) {
      case 'collision': return `${where}충돌합니다: ${ko.pairs(pairs ?? [])}`;
      case 'low': return `${where}로봇이 작업대에 너무 가깝습니다`;
      case 'limit': return `${where}관절 제한을 벗어납니다`;
      case 'unreachable': return distance ? `도달할 수 없는 목표입니다 (${millimetres(distance)} 부족)` : '물체와 상자에 모두 닿는 팔 자세가 없습니다';
      case 'tilted': return '물체가 기울어져 있어 위에서 잡을 수 없습니다';
      case 'wide': return '물체가 그리퍼보다 넓습니다';
      case 'full': return '상자에 빈칸이 없습니다';
    }
  },
  refused: (failure) => `실행하지 않았습니다. ${ko.failure(failure)}`,
  startFailed: (reason) => `시뮬레이터를 시작하지 못했습니다. ${reason}`,
};

const inText = (name: ItemName) => (isPlate(name) ? en.objectName(name).toLowerCase() : `the ${en.objectName(name).toLowerCase()}`);

export const en: Words = {
  language: 'en',
  page: pages.en,
  objects: {
    cube: 'Red cube', cylinder: 'Yellow cylinder', block: 'Purple block', bear_brown: 'Brown teddy', bear_white: 'White teddy',
    ring_1: 'Ring 1', ring_2: 'Ring 2', ring_3: 'Ring 3', ring_4: 'Ring 4', ring_5: 'Ring 5',
    disc_1: 'Disc 1', disc_2: 'Disc 2', disc_3: 'Flat disc',
  },
  objectName: (name) => numbered(en, name),
  added: (name) => `Added ${en.objectName(name).toLowerCase()}. Drag it in the 3D view to move it.`,
  removed: (name) => `Removed ${en.objectName(name).toLowerCase()}.`,
  noRoom: (kind) => `There is no free spot for the ${en.objects[kind].toLowerCase()}. Move or remove something first.`,
  trays: { tray_green: 'Green tray', tray_blue: 'Blue tray', crate_1: 'Crate 1', crate_2: 'Crate 2' },
  plates: { ring: 'Ring', disc: 'Disc' },
  onRack: (count) => `${count} on rack`,
  freeSlots: (count) => `${count} free`,
  phases: {
    move: 'Moving', rise: 'Approach', approach: 'Approach', descend: 'Descend', grasp: 'Grasp', raise: 'Stand up', lift: 'Lift',
    transfer: 'Transfer', lower: 'Lower into place', release: 'Release', retreat: 'Rise', return: 'Return',
  },
  steps: ['Reach', 'Down', 'Grip', 'Lift', 'Move', 'Place', 'Back'],
  idle: 'Idle',
  planning: 'Planning',
  onTable: 'Table',
  onPedestal: 'On support',
  onFloor: 'Floor',
  noContact: 'None',
  guide: {
    joint: 'Set a target pose with the sliders, then press Execute.',
    ik: 'Drag the 3D handle or type coordinates to set a target.',
    pick: 'Choose an object, then choose where it goes.',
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
    stand: 'robot stand', table: 'table', floor: 'floor', frame: 'table frame', greenTray: 'green tray', blueTray: 'blue tray',
    cube: 'cube', cylinder: 'cylinder', block: 'block', bear: 'teddy bear', carried: 'held object', gripper: 'gripper',
    crate: 'crate', rack: 'rack', pedestal: 'support', ring: 'ring', disc: 'disc',
    base: 'base', shoulder: 'shoulder', upperArm: 'upper arm', forearm: 'forearm', wrist: 'wrist',
  }),
  collision: (pairs) => `Collision: ${en.pairs(pairs)}`,
  holding: (name, both) => `${both ? 'Both holding' : 'Holding'} ${en.objectName(name).toLowerCase()}`,
  pairStopped: (lost) => `${lost ? 'Grasp or slot alignment failed.' : 'Both arms stopped.'} Press Reset to restart.`,
  choosePlace: (name) => `Choose a ${isPlate(name) ? 'crate' : 'tray'} for ${inText(name)}.`,
  delivering: (name, place) => `${en.objectName(name)} → ${en.trays[place].toLowerCase()}`,
  delivered: (name, place) => `${en.objectName(name)} ${isCrate(place) ? 'inserted into a free slot of' : 'placed in the'} ${en.trays[place].toLowerCase()}.`,
  lost: (name) => `Grasp failed: ${inText(name)} is not between the fingers.`,
  missed: (name, place) => `Placing failed: ${inText(name)} is not in ${isCrate(place) ? 'a slot of' : 'the'} ${en.trays[place].toLowerCase()}.`,
  failure: ({ phase, reason, pairs, distance }) => {
    const where = phase === 'move' ? ' on the way' : phase ? ` during "${en.phases[phase]}"` : '';
    switch (reason) {
      case 'collision': return `Collision${where}: ${en.pairs(pairs ?? [])}`;
      case 'low': return `The robot gets too close to the table${where}`;
      case 'limit': return `A joint limit is exceeded${where}`;
      case 'unreachable': return distance ? `Target out of reach (${millimetres(distance)} short)` : 'No arm pose reaches both the object and its destination';
      case 'tilted': return 'The object is tilted and cannot be grasped from above';
      case 'wide': return 'The object is wider than the gripper';
      case 'full': return 'There is no free slot left';
    }
  },
  refused: (failure) => `Not executed. ${en.failure(failure)}`,
  startFailed: (reason) => `The simulator could not start. ${reason}`,
};

export const phaseSteps: readonly (readonly Phase[])[] = [
  ['rise', 'approach'], ['descend'], ['grasp', 'raise'], ['lift'], ['transfer'], ['lower', 'release'], ['retreat', 'return'],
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
