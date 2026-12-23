import type { Language } from '../app/text.ts';
import type { FailureKind, MissionState } from './mission.ts';
import { kindOf, kinds, plates, type Kind, type Plate } from './plates.ts';
import type { Side } from './robot.ts';

const pages = {
  ko: {
    title: '모바일 양팔 로봇 시뮬레이터', subtitle: 'MiR250 · UR7e 2대 · MuJoCo WASM 물리', stage: '3D 화면', panel: '제어 패널', drawer: '조작 패널 접기/펼치기',
    modes: '시뮬레이터 선택', fixedMode: '고정형 셀', mobileMode: '모바일 양팔', phase: '단계', contact: '충돌', rate: '배속',
    views: '시점', topView: '탑뷰', frontView: '정면', sideView: '옆면', camera: '시점 초기화', switchLanguage: 'Switch to English',
    steps: '작업 단계', progress: '작업 현황', discs: '옮긴 원형판', rings: '옮긴 링', slots: '남은 슬롯', elapsed: '경과 시간',
    sight: '뎁스 인식', rack: '랙', leftBox: '왼쪽 상자', rightBox: '오른쪽 상자',
    arms: '양팔과 그리퍼', arm: '팔', state: '상태', gripper: '그리퍼', left: '왼팔', right: '오른팔',
    heading: '방향', velocity: '속도', remaining: '남은 거리', offset: '정차 오차',
    simulationSpeed: '시뮬레이션 속도', viewOptions: '화면 표시', follow: '로봇 따라가기', route: '예정 경로', ghost: '팔 목표 자세', inside: '전장함 내부',
    feeds: '뎁스카메라', cameraMode: '카메라 영상 종류', depth: '뎁스', color: '컬러', headCamera: '머리 D435i', leftCamera: '왼손 D435', rightCamera: '오른손 D435',
    start: 'Start Mission', stop: 'Stop', reset: 'Reset', pause: '일시정지', resume: '재개', licenses: '오픈소스 라이선스',
  },
  en: {
    title: 'Mobile Dual-Arm Simulator', subtitle: 'MiR250 · two UR7e arms · MuJoCo WASM physics', stage: '3D view', panel: 'Control panel', drawer: 'Collapse or expand the controls',
    modes: 'Choose a simulator', fixedMode: 'Fixed cell', mobileMode: 'Mobile robot', phase: 'State', contact: 'Collision', rate: 'Speed',
    views: 'Viewpoint', topView: 'Top', frontView: 'Front', sideView: 'Side', camera: 'Reset view', switchLanguage: '한국어로 바꾸기',
    steps: 'Steps', progress: 'Progress', discs: 'Discs moved', rings: 'Rings moved', slots: 'Free slots', elapsed: 'Elapsed time',
    sight: 'Seen in depth', rack: 'Rack', leftBox: 'Left box', rightBox: 'Right box',
    arms: 'Arms and grippers', arm: 'Arm', state: 'State', gripper: 'Gripper', left: 'Left arm', right: 'Right arm',
    heading: 'Heading', velocity: 'Speed', remaining: 'To go', offset: 'Dock error',
    simulationSpeed: 'Simulation speed', viewOptions: 'Display', follow: 'Follow the robot', route: 'Planned route', ghost: 'Arm target pose', inside: 'Inside the control box',
    feeds: 'Depth cameras', cameraMode: 'Kind of camera picture', depth: 'Depth', color: 'Colour', headCamera: 'Head D435i', leftCamera: 'Left D435', rightCamera: 'Right D435',
    start: 'Start Mission', stop: 'Stop', reset: 'Reset', pause: 'Pause', resume: 'Resume', licenses: 'Open-source licenses',
  },
};
export type PageText = keyof typeof pages.ko;

export interface Words {
  language: Language;
  page: Record<PageText, string>;
  states: Record<MissionState, string>;
  failures: Record<FailureKind, (detail: string) => string>;
  downloading: string;
  preparing: string;
  noWebgl: string;
  startFailed: (reason: string) => string;
  idle: string;
  folding: string;
  driving: (metres: string) => string;
  docking: string;
  dockingAgain: string;
  scanning: string;
  counted: (found: Record<Kind, number>) => string;
  emptySlots: (count: number) => string;
  unseen: string;
  miss: (plates: string, slots: string) => string;
  planning: (plate: Plate) => string;
  working: (plate: Plate, box: Side, slot: number) => string;
  checking: string;
  complete: (moved: Record<Kind, number>, left: Record<Kind, number>) => string;
  stopped: string;
  failed: (reason: string) => string;
  noContact: string;
  still: string;
  moving: string;
  plate: (name: Plate) => string;
  empty: string;
  part: (name: string) => string;
}

const partNames: Record<string, { ko: string; en: string }> = {
  rack: { ko: '랙', en: 'rack' }, floor: { ko: '바닥', en: 'floor' },
  box_left: { ko: '왼쪽 상자', en: 'left box' }, box_right: { ko: '오른쪽 상자', en: 'right box' },
  stand_left: { ko: '왼쪽 상자 받침', en: 'left box stand' }, stand_right: { ko: '오른쪽 상자 받침', en: 'right box stand' },
};
const robotNames: [RegExp, { ko: string; en: string }][] = [
  [/rg2|pad|finger/, { ko: '그리퍼', en: 'gripper' }], [/wrist/, { ko: '손목', en: 'wrist' }], [/forearm/, { ko: '팔뚝', en: 'forearm' }], [/upper_arm/, { ko: '위팔', en: 'upper arm' }], [/shoulder|base/, { ko: '어깨', en: 'shoulder' }],
];
const armNames: Record<Language, Record<Side, string>> = { ko: { left: '왼팔', right: '오른팔' }, en: { left: 'left', right: 'right' } };

const boxNames: Record<Language, Record<Side, string>> = { ko: { left: '왼쪽', right: '오른쪽' }, en: { left: 'left', right: 'right' } };
const plateKo = (name: Plate) => `${name.split('_')[1]}번 ${{ disc: '원형판', ring: '링' }[kindOf(name)]}`;
const plateEn = (name: Plate) => name.replace('_', ' ');

const part = (language: Language, plateName: (name: Plate) => string, chassis: string) => (name: string) => {
  const side = (['left', 'right'] as const).find((prefix) => name.startsWith(`${prefix}_`));
  const robot = side && robotNames.find(([pattern]) => pattern.test(name));
  if (side && robot) return `${armNames[language][side]} ${robot[1][language]}`;
  const plate = plates.find((each) => each === name);
  return plate ? plateName(plate) : partNames[name]?.[language] ?? chassis;
};
const pair = (say: (name: string) => string, detail: string) => detail.split(', ')[0].split(' / ').map(say).join(' – ');
const listed = (counts: Record<Kind, number>, say: (kind: Kind, count: number) => string, and: string) =>
  kinds.filter((kind) => counts[kind]).map((kind) => say(kind, counts[kind])).join(and);

const partKo = part('ko', plateKo, 'AMR 본체');
const partEn = part('en', plateEn, 'mobile base');
const countKo = (kind: Kind, count: number) => `${{ disc: '원형판', ring: '링' }[kind]} ${count}개`;
const countEn = (kind: Kind, count: number) => `${count} ${kind}${count === 1 ? '' : 's'}`;

export const ko: Words = {
  language: 'ko', page: pages.ko,
  states: {
    IDLE: '대기', PREPARE_TRAVEL: '이동 준비', NAVIGATE_TO_WORKSTATION: '이동', ALIGN_AND_DOCK: '정밀 정차', SCAN_BOXES: '상자 촬영', DETECT_TARGET: '대상 확인', PLAN_DUAL_ARM_PATH: '계획',
    APPROACH: '접근', GRASP: '파지', LIFT: '들기', TRANSFER_TO_LEFT_BOX: '이송', TRANSFER_TO_RIGHT_BOX: '이송', ALIGN_SLOT: '정렬', INSERT: '삽입', RELEASE: '해제', RETRACT: '복귀',
    CHECK_REMAINING_OBJECTS: '확인', COMPLETE: '완료', STOPPED: '중지', FAILED: '실패',
  },
  failures: {
    reach: () => '팔이 닿는 자세를 찾지 못했습니다(IK 실패).', collision: () => '충돌하지 않는 경로를 찾지 못했습니다.', limit: () => '관절 한계 안에서 움직이는 경로를 찾지 못했습니다.',
    contact: (detail) => `충돌을 감지했습니다(${pair(partKo, detail)}).`, grasp: () => '그리퍼가 판을 제대로 잡지 못했습니다.', lost: () => '옮기는 중에 판을 놓쳤습니다.',
    slip: (detail) => `판이 그리퍼 안에서 ${detail} 미끄러졌습니다.`, alignment: (detail) => `판이 슬롯 가운데에서 ${detail} 벗어나 넣지 않았습니다.`,
    seat: () => '판이 슬롯 바닥에 제대로 놓이지 않았습니다.', plate: () => '랙에 바로 선 판이 없습니다.', slots: () => '상자에 빈 슬롯이 없습니다.',
    dock: () => '정차 위치를 허용 오차 안에 맞추지 못했습니다.', box: (side) => `뎁스 영상에서 ${boxNames.ko[side as Side]} 상자를 찾지 못했습니다.`,
  },
  downloading: '물리 엔진과 로봇 모델을 내려받는 중', preparing: '장면을 준비하는 중', noWebgl: '이 브라우저는 WebGL2를 지원하지 않습니다.',
  startFailed: (reason) => `시뮬레이터를 시작하지 못했습니다. ${reason}`,
  idle: 'Start Mission을 누르면 원형판은 왼쪽 상자로, 링(도넛 원판)은 오른쪽 상자로 옮깁니다.',
  folding: '이동하기 전에 두 팔을 차체 쪽으로 접습니다.', driving: (metres) => `작업장으로 이동합니다. 남은 거리 ${metres} m`,
  docking: '정차 위치와 방향을 맞춥니다.', dockingAgain: '오차가 커서 뒤로 물러났다가 다시 정차합니다.',
  scanning: '두 손의 뎁스카메라로 상자를 바로 위에서 내려다보며 빈 칸을 찾습니다.',
  counted: (found) => listed(found, countKo, ' · ') || '판 없음', emptySlots: (count) => `빈 칸 ${count}`, unseen: '촬영 전', miss: (plate, slot) => `실제와 차이 판 ${plate} · 칸 ${slot} mm`,
  planning: (plate) => `${plateKo(plate)}을 옮길 양팔 경로를 계산합니다.`, working: (plate, box, slot) => `${plateKo(plate)}을 ${boxNames.ko[box]} 상자의 ${slot}번 슬롯으로 옮깁니다.`, checking: '랙과 상자의 상태를 확인합니다.',
  complete: (moved, left) => `${listed(moved, countKo, ', ')}를 상자에 넣었습니다.${left.disc + left.ring ? ` 빈 슬롯이 없어 ${listed(left, countKo, ', ')}는 랙에 남았습니다.` : ''}`,
  stopped: '로봇을 멈췄습니다. Reset을 누르면 처음부터 다시 시작할 수 있습니다.', failed: (reason) => `${reason} 로봇을 안전하게 멈췄습니다. Reset을 눌러 주세요.`,
  noContact: '없음', still: '정지', moving: '동작 중', plate: plateKo, empty: '비어 있음', part: partKo,
};

export const en: Words = {
  language: 'en', page: pages.en,
  states: {
    IDLE: 'Idle', PREPARE_TRAVEL: 'Fold arms', NAVIGATE_TO_WORKSTATION: 'Drive', ALIGN_AND_DOCK: 'Dock', SCAN_BOXES: 'Scan boxes', DETECT_TARGET: 'Detect', PLAN_DUAL_ARM_PATH: 'Plan',
    APPROACH: 'Approach', GRASP: 'Grasp', LIFT: 'Lift', TRANSFER_TO_LEFT_BOX: 'Transfer', TRANSFER_TO_RIGHT_BOX: 'Transfer', ALIGN_SLOT: 'Align', INSERT: 'Insert', RELEASE: 'Release', RETRACT: 'Retract',
    CHECK_REMAINING_OBJECTS: 'Check', COMPLETE: 'Complete', STOPPED: 'Stopped', FAILED: 'Failed',
  },
  failures: {
    reach: () => 'No arm pose reaches the target (IK failed).', collision: () => 'No path without a collision was found.', limit: () => 'No path within the joint limits was found.',
    contact: (detail) => `A collision was detected (${pair(partEn, detail)}).`, grasp: () => 'The grippers did not get hold of the plate.', lost: () => 'The plate was lost on the way.',
    slip: (detail) => `The plate slipped ${detail} in the gripper.`, alignment: (detail) => `The plate is ${detail} off the middle of the slot and was not inserted.`,
    seat: () => 'The plate does not sit on the bottom of the slot.', plate: () => 'No plate stands upright on the rack.', slots: () => 'The box has no free slot.',
    dock: () => 'The robot could not stop within the docking tolerance.', box: (side) => `The ${boxNames.en[side as Side]} box was not found in the depth pictures.`,
  },
  downloading: 'Downloading the physics engine and the robot model', preparing: 'Preparing the scene', noWebgl: 'This browser does not support WebGL2.',
  startFailed: (reason) => `The simulator could not start. ${reason}`,
  idle: 'Press Start Mission: the robot moves the discs to the left box and the rings to the right box.',
  folding: 'Both arms fold in before the robot drives.', driving: (metres) => `Driving to the workstation, ${metres} m to go`,
  docking: 'Aligning with the docking position.', dockingAgain: 'The error is too large, so the robot backs off and docks again.',
  scanning: 'Both wrist cameras look straight down into the boxes to find the empty slots.',
  counted: (found) => listed(found, countEn, ' · ') || 'no plate', emptySlots: (count) => `${count} empty`, unseen: 'Not scanned', miss: (plate, slot) => `off by: plates ${plate} · slots ${slot} mm`,
  planning: (plate) => `Planning the path of both arms for ${plateEn(plate)}.`, working: (plate, box, slot) => `Moving ${plateEn(plate)} to slot ${slot} of the ${boxNames.en[box]} box.`, checking: 'Checking the rack and the boxes.',
  complete: (moved, left) => `${listed(moved, countEn, ' and ')} are in the boxes.${left.disc + left.ring ? ` No slot was free for ${listed(left, countEn, ' and ')}, which stayed on the rack.` : ''}`,
  stopped: 'The robot has stopped. Press Reset to start over.', failed: (reason) => `${reason} The robot stopped safely. Press Reset.`,
  noContact: 'None', still: 'Still', moving: 'Moving', plate: plateEn, empty: 'Empty', part: partEn,
};
