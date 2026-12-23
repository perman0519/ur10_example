type Shortcut = { key: string; label: string; target: string };

const camera: Shortcut[] = [
  { key: 'r', label: 'R', target: '#camera' },
  { key: 'z', label: 'Z', target: '[data-view=top]' },
  { key: 'x', label: 'X', target: '[data-view=front]' },
  { key: 'c', label: 'C', target: '[data-view=side]' },
  { key: 'l', label: 'L', target: '#language' },
];
const reset: Shortcut = { key: '0', label: '0', target: '#reset' };
export const missionShortcuts: readonly Shortcut[] = [{ key: 'space', label: 'Space', target: '#execute' }, reset, ...camera];
const cellShortcuts: readonly Shortcut[] = [
  { key: '1', label: '1', target: '#tab-pick' },
  { key: '2', label: '2', target: '#tab-joint' },
  { key: '3', label: '3', target: '#tab-ik' },
  { key: 'q', label: 'Q', target: '[data-name=cube]' },
  { key: 'w', label: 'W', target: '[data-name=cylinder]' },
  { key: 'e', label: 'E', target: '[data-name=block]' },
  { key: 'b', label: 'B', target: '[data-name=bear_brown]' },
  { key: 'n', label: 'N', target: '[data-name=bear_white]' },
  { key: 'o', label: 'O', target: '[data-name=ring]' },
  { key: 'p', label: 'P', target: '[data-name=disc]' },
  { key: 'i', label: 'I', target: '[data-name=disc_3]' },
  { key: 'a', label: 'A', target: '[data-name=tray_green]' },
  { key: 's', label: 'S', target: '[data-name=tray_blue]' },
  { key: 'd', label: 'D', target: '[data-name=crate_1]' },
  { key: 'f', label: 'F', target: '[data-name=crate_2]' },
  { key: 'g', label: 'G', target: '[data-gizmo=translate]' },
  { key: 't', label: 'T', target: '[data-gizmo=rotate]' },
  { key: 'h', label: 'H', target: '#home' },
  { key: 'enter', label: 'Enter', target: '#execute' },
  { key: 'space', label: 'Space', target: '#pause' },
  { key: 'escape', label: 'Esc', target: '#stop' },
  reset,
  ...camera,
];

function pressedKey({ key, code }: KeyboardEvent): string {
  if (code === 'Space') return 'space';
  if (/^[a-z0-9]$/i.test(key) || key === 'Enter' || key === 'Escape') return key.toLowerCase();
  return code.replace(/^(Key|Digit|Numpad)/, '').toLowerCase();
}

export function registerShortcuts(shortcuts: readonly Shortcut[] = cellShortcuts) {
  const buttons = new Map<string, HTMLButtonElement>();
  for (const { key, label, target } of shortcuts) {
    const button = document.querySelector<HTMLButtonElement>(target)!;
    const hint = document.createElement('kbd');
    hint.textContent = label;
    hint.ariaHidden = 'true';
    button.append(hint);
    button.setAttribute('aria-keyshortcuts', label === 'Esc' ? 'Escape' : label);
    buttons.set(key, button);
  }

  let tabbing = false;
  document.addEventListener('pointerdown', () => (tabbing = false), true);
  document.addEventListener('keydown', (event) => {
    if (event.key === 'Tab') tabbing = true;
    if (event.repeat || event.ctrlKey || event.metaKey || event.altKey) return;
    const key = pressedKey(event);
    const button = buttons.get(key);
    if (!button) return;
    const focused = document.activeElement as HTMLElement | null;
    if (focused?.matches('input[type=number]') && key !== 'escape') {
      if (key === 'enter') focused.blur();
      return;
    }
    if (focused?.matches('button, a, input[type=checkbox]')) {
      if (tabbing && (key === 'space' || key === 'enter')) return;
      focused.blur();
    }
    event.preventDefault();
    if (!button.closest('[hidden]')) button.click();
  });
}
