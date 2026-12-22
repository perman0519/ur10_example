import type { Language } from '../app/text.ts';

export const stepNames = ['welcome', 'camera', 'pick', 'finish'] as const;
export type StepName = (typeof stepNames)[number];
export const gestures = ['rotate', 'zoom', 'pan'] as const;
export type Gesture = (typeof gestures)[number];

export interface TourWords {
  begin: string;
  skipTour: string;
  previous: string;
  next: string;
  skipStep: string;
  leave: string;
  finish: string;
  retry: string;
  language: string;
  steps: Record<StepName, { title: string; text: string; done?: string }>;
  kept: string;
  returns: string;
  gestures: Record<Gesture, string>;
  mouse: Record<Gesture, string>;
  touch: Record<Gesture, string>;
  tryAll: string;
  viewButtons: string;
  chooseCube: string;
  cubeHidden: string;
  chooseTray: string;
  planning: string;
  watch: (phase: string) => string;
  more: Record<'plates' | 'reset' | 'panel', [string, string]>;
  openTab: string;
  openPanel: string;
  resume: string;
  wait: string;
}

const ko: TourWords = {
  begin: '튜토리얼 시작',
  skipTour: '건너뛰기',
  previous: '이전',
  next: '다음',
  skipStep: '건너뛰기',
  leave: '종료',
  finish: '마치기',
  retry: '처음 배치로 되돌리기',
  language: '언어',
  steps: {
    welcome: { title: 'UR10 시뮬레이터 사용법', text: 'UR10 로봇과 RG2 그리퍼를 브라우저에서 움직이는 물리 시뮬레이터입니다. 카메라를 움직여 보고, 로봇으로 물체를 옮겨 봅니다.' },
    camera: { title: '카메라 움직이기', text: '3D 화면은 원하는 방향에서 볼 수 있습니다.', done: '카메라를 모두 움직여 봤습니다.' },
    pick: { title: '물체 옮기기', text: '물체와 놓을 곳을 고르면 로봇이 알아서 옮깁니다.', done: '큐브를 상자에 놓았습니다.' },
    finish: { title: '이제 자유롭게 조작해 보세요', text: '이 안내는 오른쪽 위의 ? 버튼으로 언제든 다시 볼 수 있습니다.' },
  },
  kept: '지금 장면은 보관해 두고 처음 배치에서 연습합니다. 튜토리얼이 끝나면 원래대로 돌아옵니다.',
  returns: '마치면 튜토리얼을 시작하기 전의 장면으로 돌아갑니다.',
  gestures: { rotate: '회전', zoom: '확대 · 축소', pan: '이동' },
  mouse: { rotate: '왼쪽 버튼으로 끌기', zoom: '마우스 휠 굴리기', pan: '오른쪽 버튼으로 끌기 (또는 Shift + 왼쪽 버튼)' },
  touch: { rotate: '한 손가락으로 끌기', zoom: '두 손가락을 벌리거나 모으기', pan: '두 손가락으로 함께 끌기' },
  tryAll: '3D 화면에서 세 가지를 한 번씩 해 보세요.',
  viewButtons: '탑뷰, 정면, 옆면 버튼은 정해진 방향으로 바꾸고, 시점 초기화는 첫 화면으로 돌아옵니다.',
  chooseCube: '작업대에 있는 빨간 큐브를 누르세요.',
  cubeHidden: '큐브가 화면에서 가려져 있습니다. 시점 초기화를 누르면 보입니다.',
  chooseTray: '초록 상자를 누르세요.',
  planning: '충돌하지 않는 경로를 찾고 있습니다.',
  watch: (phase) => `로봇이 큐브를 옮깁니다. 지금은 ‘${phase}’ 단계입니다.`,
  more: {
    plates: ['링 · 원형판', '칸막이 상자의 빈칸에 넣을 수 있습니다. 남은 빈칸 수는 상자 버튼에 나옵니다.'],
    reset: ['Reset', '물체와 로봇을 처음 배치로 되돌립니다.'],
    panel: ['패널 접기', '패널 위쪽 손잡이를 누르면 접히고 펼쳐집니다.'],
  },
  openTab: 'Pick & Place 탭을 누르세요.',
  openPanel: '패널이 접혀 있습니다. 손잡이를 누르면 펼쳐집니다.',
  resume: '일시정지 상태입니다. 재개를 누르세요.',
  wait: '로봇이 멈출 때까지 기다리세요.',
};

const en: TourWords = {
  begin: 'Start the tutorial',
  skipTour: 'Skip',
  previous: 'Back',
  next: 'Next',
  skipStep: 'Skip step',
  leave: 'Exit',
  finish: 'Finish',
  retry: 'Back to the initial layout',
  language: 'Language',
  steps: {
    welcome: { title: 'How to use the UR10 simulator', text: 'A physics simulator that runs a UR10 robot and an RG2 gripper in your browser. You will move the camera, then move an object with the robot.' },
    camera: { title: 'Move the camera', text: 'You can look at the 3D view from any direction.', done: 'You have tried every camera move.' },
    pick: { title: 'Move an object', text: 'Choose an object and a destination, and the robot does the rest.', done: 'The cube is in the tray.' },
    finish: { title: 'Now try it your own way', text: 'You can open this tutorial again at any time with the ? button at the top right.' },
  },
  kept: 'Your current scene is set aside while you practise on the initial layout. It comes back when the tutorial ends.',
  returns: 'Finishing brings back the scene you had before the tutorial.',
  gestures: { rotate: 'Rotate', zoom: 'Zoom', pan: 'Move' },
  mouse: { rotate: 'Drag with the left button', zoom: 'Turn the mouse wheel', pan: 'Drag with the right button (or Shift + left)' },
  touch: { rotate: 'Drag with one finger', zoom: 'Pinch or spread two fingers', pan: 'Drag with two fingers together' },
  tryAll: 'Try each of the three on the 3D view.',
  viewButtons: 'Top, Front and Side switch to a fixed direction, and Reset view returns to the first view.',
  chooseCube: 'Press the red cube on the table.',
  cubeHidden: 'The cube is out of sight. Press Reset view to bring it back.',
  chooseTray: 'Press the green tray.',
  planning: 'Looking for a collision-free path.',
  watch: (phase) => `The robot is moving the cube. Current step: ${phase}.`,
  more: {
    plates: ['Rings and discs', 'They go into the free slots of the crates. The crate buttons show how many are left.'],
    reset: ['Reset', 'Puts all objects and the robot back.'],
    panel: ['Fold the panel', 'Tap the handle at the top of the panel.'],
  },
  openTab: 'Press the Pick & Place tab.',
  openPanel: 'The panel is folded. Tap its handle to open it.',
  resume: 'The simulation is paused. Press Resume.',
  wait: 'Wait until the robot stops.',
};

export const tourWords: Record<Language, TourWords> = { ko, en };
export const languageNames: Record<Language, string> = { ko: '한국어', en: 'English' };
