import { expect, test as base, type Page } from '@playwright/test';
import type { Planner } from '../../src/planning/planner.ts';
import type { Session } from '../../src/app/session.ts';
import type { Simulation } from '../../src/sim/simulation.ts';
import type { Viewer } from '../../src/view/viewer.ts';

declare global {
  interface Window {
    ur10: { session: Session; simulation: Simulation; planner: Planner; viewer: Viewer };
    record: { phases: string[]; carried: (string | null)[]; highest: number };
  }
}

const driverHint = /GL Driver Message \(OpenGL, Performance/;

const test = base.extend<{ problems: string[] }>({
  problems: [async ({ page, baseURL }, use) => {
    const problems: string[] = [];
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
    await page.goto('./');
    await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true', { timeout: 60_000 });
    await use(problems);
    expect(problems).toEqual([]);
  }, { auto: true }],
});

const message = (page: Page) => page.locator('#message');
const enter = async (page: Page, selector: string, value: number) => {
  await page.fill(selector, String(value));
  await page.press(selector, 'Enter');
};
const joints = (page: Page) => page.evaluate(() => window.ur10.simulation.joints().map((value) => (value * 180) / Math.PI));
const tcp = (page: Page) => page.evaluate(() => window.ur10.simulation.tool().position.map((value) => value * 1000));
const place = (page: Page, name: string) => page.evaluate((id) => {
  const { simulation, viewer } = window.ur10;
  const position = id.startsWith('tray') ? simulation.tray(id as 'tray_green').position : simulation.objectBox(id as 'cube').position;
  return viewer.screenPosition(position);
}, name);

const frames = (page: Page, count: number) => page.evaluate(async (wanted) => {
  for (let index = 0; index < wanted; ++index) await new Promise(requestAnimationFrame);
}, count);

test('loads and renders in real time', async ({ page }) => {
  await page.waitForTimeout(1500);
  const picture = await page.locator('#view canvas').screenshot();
  expect(picture.length).toBeGreaterThan(40_000);
  const [fps, speed] = [await page.locator('#fps').textContent(), await page.locator('#speed').textContent()];
  test.info().annotations.push({ type: 'rates', description: `${fps} FPS, ${speed}` });
  if (!process.env.CI) {
    expect(Number(fps)).toBeGreaterThan(30);
    expect(parseFloat(speed!)).toBeGreaterThan(0.95);
  }
  await expect(page.locator('#contact')).toHaveText('없음');
});

test('dragging the scene orbits the camera', async ({ page }) => {
  const before = await place(page, 'cube');
  await page.mouse.move(700, 150);
  await page.mouse.down();
  await page.mouse.move(560, 190, { steps: 5 });
  await page.mouse.up();
  const shift = async () => {
    const now = await place(page, 'cube');
    return Math.hypot(now.x - before.x, now.y - before.y);
  };
  await expect.poll(shift).toBeGreaterThan(20);
  await page.click('#camera');
  expect(await shift()).toBeLessThan(2);
  await frames(page, 3);
  expect(await shift()).toBeLessThan(2);
});

test('joint mode moves the robot and the gripper', async ({ page }) => {
  await expect(page.locator('#execute')).toBeDisabled();
  await page.locator('#slider-0').fill('10');
  await enter(page, '#value-4', -75);
  await expect(message(page)).toHaveText('목표에 갈 수 있습니다. 실행을 누르세요.');
  expect((await joints(page))[0]).toBeCloseTo(-20, 1);
  await page.click('#execute');
  await expect(page.locator('#phase')).toHaveText('이동');
  await expect(page.locator('#tab-ik')).toBeDisabled();
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.');
  await page.waitForTimeout(300);
  const reached = await joints(page);
  expect(reached[0]).toBeCloseTo(10, 1);
  expect(reached[4]).toBeCloseTo(-75, 1);
  await page.locator('#width').fill('30');
  await expect(page.locator('#width-now')).toHaveText(/^(29\.\d|30\.\d) mm$/);
  await page.click('#home');
  await expect.poll(async () => (await joints(page))[0]).toBeCloseTo(-20, 1);
});

test('joint limits are refused', async ({ page }) => {
  await enter(page, '#value-2', 200);
  await expect(message(page)).toHaveText(/관절 제한/);
  await expect(message(page)).toHaveAttribute('data-tone', 'error');
  await expect(page.locator('#execute')).toBeDisabled();
});

test('ik mode reaches typed coordinates', async ({ page }) => {
  await page.click('#tab-ik');
  await enter(page, '#goal-0', -520);
  await enter(page, '#goal-1', 150);
  await enter(page, '#goal-2', 300);
  await enter(page, '#goal-5', 60);
  await page.click('#execute');
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.', { timeout: 20_000 });
  await page.waitForTimeout(300);
  const reached = await tcp(page);
  [-520, 150, 300].forEach((value, axis) => expect(Math.abs(reached[axis] - value)).toBeLessThan(1));
  await expect(page.locator('#tcp-5')).toHaveText(/^(59\.9|60\.0|60\.1)°$/);
});

test('the 3D handle moves the ik target', async ({ page }) => {
  await page.click('#tab-ik');
  await enter(page, '#goal-2', 400);
  await frames(page, 2);
  const tip = (offset: number) => page.evaluate((rise) => {
    const { session, viewer } = window.ur10;
    const [x, y, z] = session.goal.position;
    return viewer.screenPosition([x, y, z + rise]);
  }, offset);
  const [from, to] = [await tip(0.12), await tip(0.02)];
  await page.mouse.move(from.x, from.y);
  await page.mouse.down();
  await page.mouse.move(to.x, to.y, { steps: 8 });
  await page.mouse.up();
  await frames(page, 2);
  const goal = await page.evaluate(() => window.ur10.session.goal.position.map((value) => value * 1000));
  expect(goal[2]).toBeLessThan(330);
  expect(goal[2]).toBeGreaterThan(270);
  await page.click('#execute');
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.', { timeout: 20_000 });
  await page.waitForTimeout(300);
  expect(Math.abs((await tcp(page))[2] - goal[2])).toBeLessThan(1);
});

test('unreachable and colliding ik targets are refused', async ({ page }) => {
  await page.click('#tab-ik');
  const before = await joints(page);
  await enter(page, '#goal-0', -2200);
  await expect(message(page)).toHaveText(/도달할 수 없는 목표입니다 \(\d+ mm 부족\)/);
  await expect(page.locator('#execute')).toBeDisabled();
  await page.click('#goal-reset');
  await enter(page, '#goal-2', -90);
  await expect(message(page)).toHaveAttribute('data-tone', 'error');
  await expect(message(page)).toHaveText(/작업대/);
  await expect(page.locator('#execute')).toBeDisabled();
  await page.click('#goal-reset');
  await enter(page, '#goal-0', -120);
  await enter(page, '#goal-1', 0);
  await enter(page, '#goal-2', 150);
  await expect(message(page)).toHaveAttribute('data-tone', 'error');
  await expect(page.locator('#execute')).toBeDisabled();
  (await joints(page)).forEach((value, joint) => expect(value).toBeCloseTo(before[joint], 1));
});

test('pause freezes and reset restores immediately', async ({ page }) => {
  await page.locator('#slider-0').fill('60');
  await page.click('#execute');
  await page.waitForFunction(() => {
    const { progress } = window.ur10.simulation;
    if (!progress || progress.time < 0.3 * progress.duration) return false;
    document.getElementById('pause')!.click();
    return true;
  }, null, { polling: 5 });
  const frozen = await joints(page);
  expect(frozen[0]).toBeGreaterThan(-20);
  expect(frozen[0]).toBeLessThan(50);
  await page.waitForTimeout(500);
  expect(await joints(page)).toEqual(frozen);
  await page.click('#pause');
  await expect.poll(async () => (await joints(page))[0]).toBeGreaterThan(frozen[0] + 1);
  await page.click('#reset');
  expect((await joints(page))[0]).toBeCloseTo(-20, 2);
  await expect(page.locator('#phase')).toHaveText('대기');
});

test('clicking an object and a tray runs the whole demo', async ({ page }) => {
  await page.click('#tab-pick');
  const cube = await place(page, 'cube');
  await page.mouse.click(cube.x, cube.y);
  await expect(page.locator('[data-name=cube]')).toHaveAttribute('aria-pressed', 'true');
  const tray = await place(page, 'tray_blue');
  await page.evaluate(() => {
    const { session, simulation } = window.ur10;
    const record: Window['record'] = { phases: [], carried: [], highest: 0 };
    const step = simulation.step.bind(simulation);
    simulation.step = () => {
      step();
      const { phase } = session;
      if (phase && phase !== record.phases.at(-1)) record.phases.push(phase);
      if (phase === 'transfer') {
        const { held } = simulation.touch();
        if (!record.carried.includes(held)) record.carried.push(held);
      }
      record.highest = Math.max(record.highest, simulation.objectBox('cube').position[2]);
    };
    window.record = record;
  });
  await page.mouse.click(tray.x, tray.y);
  await expect.poll(() => page.evaluate(() => window.record.phases.length > 0 && !window.ur10.session.busy),
    { timeout: process.env.CI ? 200_000 : 40_000 }).toBe(true);
  const { phases, carried, highest } = await page.evaluate(() => window.record);
  expect(phases).toEqual(['approach', 'descend', 'grasp', 'lift', 'transfer', 'lower', 'release', 'retreat', 'return']);
  expect(carried).toEqual(['cube']);
  expect(highest).toBeGreaterThan(0.1);
  await expect(message(page)).toHaveText('빨간 큐브 → 파란 상자 배치 완료');
  await expect(page.locator('[data-name=cube] small')).toHaveText('파란 상자');
});

test('the demo locks manual control and can be stopped', async ({ page }) => {
  await page.click('#tab-pick');
  await page.click('[data-name=block]');
  await page.click('[data-name=tray_green]');
  await expect(page.locator('#phase')).toHaveText('접근');
  await expect(page.locator('#tab-joint')).toBeDisabled();
  await expect(page.locator('#home')).toBeDisabled();
  await expect(page.locator('[data-name=cube]')).toBeDisabled();
  await page.click('#stop');
  await expect(message(page)).toHaveText('데모를 중지했습니다. 현재 자세를 유지합니다.');
  await expect(page.locator('#tab-joint')).toBeEnabled();
  await page.click('#home');
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.');
});

test('the phone layout fits and works @phone', async ({ page }) => {
  expect(await page.evaluate(() => document.documentElement.scrollWidth <= innerWidth)).toBe(true);
  for (const id of ['execute', 'pause', 'stop', 'home', 'reset']) await expect(page.locator(`#${id}`)).toBeInViewport({ ratio: 1 });
  await page.tap('#tab-pick');
  for (const name of ['cube', 'cylinder', 'block', 'tray_green', 'tray_blue']) await expect(page.locator(`[data-name=${name}]`)).toBeInViewport({ ratio: 1 });
  await page.tap('[data-name=cylinder]');
  await page.tap('[data-name=tray_green]');
  await expect(message(page)).toHaveText('노란 원기둥 → 초록 상자 배치 완료', { timeout: process.env.CI ? 200_000 : 30_000 });
});
