import type { Language } from '../app/text.ts';

const pages = {
  ko: {
    title: '모바일 양팔 로봇 시뮬레이터', subtitle: 'MiR250 · UR7e 2대 · MuJoCo WASM 물리', stage: '3D 화면', panel: '제어 패널', drawer: '조작 패널 접기/펼치기',
    modes: '시뮬레이터 선택', fixedMode: '고정형 셀', mobileMode: '모바일 양팔', rate: '배속',
    views: '시점', topView: '탑뷰', frontView: '정면', sideView: '옆면', camera: '시점 초기화', switchLanguage: 'Switch to English',
    viewOptions: '화면 표시', inside: '전장함 내부 보기', licenses: '오픈소스 라이선스', pause: '일시정지', resume: '재개', reset: 'Reset',
  },
  en: {
    title: 'Mobile Dual-Arm Simulator', subtitle: 'MiR250 · two UR7e arms · MuJoCo WASM physics', stage: '3D view', panel: 'Control panel', drawer: 'Collapse or expand the controls',
    modes: 'Choose a simulator', fixedMode: 'Fixed cell', mobileMode: 'Mobile robot', rate: 'Speed',
    views: 'Viewpoint', topView: 'Top', frontView: 'Front', sideView: 'Side', camera: 'Reset view', switchLanguage: '한국어로 바꾸기',
    viewOptions: 'Display', inside: 'Show inside the control box', licenses: 'Open-source licenses', pause: 'Pause', resume: 'Resume', reset: 'Reset',
  },
};
export type PageText = keyof typeof pages.ko;

export interface Words {
  language: Language;
  page: Record<PageText, string>;
  downloading: string;
  preparing: string;
  noWebgl: string;
  startFailed: (reason: string) => string;
}

export const ko: Words = {
  language: 'ko', page: pages.ko,
  downloading: '물리 엔진과 로봇 모델을 내려받는 중', preparing: '장면을 준비하는 중', noWebgl: '이 브라우저는 WebGL2를 지원하지 않습니다.',
  startFailed: (reason) => `시뮬레이터를 시작하지 못했습니다. ${reason}`,
};

export const en: Words = {
  language: 'en', page: pages.en,
  downloading: 'Downloading the physics engine and the robot model', preparing: 'Preparing the scene', noWebgl: 'This browser does not support WebGL2.',
  startFailed: (reason) => `The simulator could not start. ${reason}`,
};
