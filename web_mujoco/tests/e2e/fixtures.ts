import { expect, test as base, type Page } from '@playwright/test';
import type { Planner } from '../../src/planning/planner.ts';
import type { Session } from '../../src/app/session.ts';
import type { Simulation } from '../../src/sim/simulation.ts';
import type { Viewer } from '../../src/view/viewer.ts';
import type { Clock } from '../../src/mobile/clock.ts';
import type { Mission, MissionState } from '../../src/mobile/mission.ts';
import type { MobileSimulation } from '../../src/mobile/simulation.ts';
import type { MobileViewer } from '../../src/mobile/viewer.ts';

declare global {
  interface Window {
    ur10: { session: Session; simulation: Simulation; planner: Planner; viewer: Viewer };
    mobile: { mission: Mission; simulation: MobileSimulation; clock: Clock; viewer: MobileViewer };
    states: MissionState[];
    record: { phases: string[]; carried: (string | null)[]; highest: number };
  }
}

const driverHint = /GL Driver Message \(OpenGL, Performance/;

export { expect, type Page };
export const visitKey = 'ur10-tour-v1';

export const test = base.extend<{ firstVisit: boolean; path: string; problems: string[] }>({
  path: ['./', { option: true }],
  firstVisit: [false, { option: true }],
  problems: [async ({ page, baseURL, firstVisit, path }, use) => {
    const problems: string[] = [];
    if (!firstVisit) await page.addInitScript((key) => localStorage.setItem(key, 'completed'), visitKey);
    page.on('console', (message) => {
      if (process.env.SOFTWARE_GL && driverHint.test(message.text())) return;
      if (['error', 'warning'].includes(message.type())) problems.push(message.text());
    });
    page.on('pageerror', (error) => problems.push(String(error)));
    page.on('websocket', (socket) => problems.push(`websocket ${socket.url()}`));
    page.on('request', (request) => {
      if (!request.url().startsWith(baseURL!) && !/^(data|blob):/.test(request.url())) problems.push(`request outside the site: ${request.url()}`);
    });
    page.on('response', (response) => response.status() >= 400 && problems.push(`${response.status()} ${response.url()}`));
    await page.goto(path);
    await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true', { timeout: 60_000 });
    await use(problems);
    expect(problems).toEqual([]);
  }, { auto: true }],
});
