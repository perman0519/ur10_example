import { expect, test, type Page } from './fixtures.ts';

test.use({ path: './mobile.html' });

const slow = process.env.CI ? 200_000 : 50_000;
const state = (page: Page) => page.evaluate(() => window.mobile.mission.state);
const reaches = (page: Page, wanted: string) =>
  page.waitForFunction((name) => window.mobile.mission.state === name || window.mobile.mission.failure !== null, wanted, { timeout: slow }).then(async () => expect(await state(page)).toBe(wanted));

test('one click drives the robot to the box and moves the first plate with both arms', async ({ page }) => {
  await expect(page.locator('#head-range')).toHaveText('2.03 m');
  await page.evaluate(() => {
    const { mission, clock } = window.mobile;
    const stops = [() => mission.state === 'TRANSFER_TO_LEFT_BOX', () => mission.transfers.length === 1];
    window.states = [];
    setInterval(() => {
      if (window.states.at(-1) !== mission.state) window.states.push(mission.state);
      if (!stops.length || !(mission.failure || stops[0]())) return;
      stops.shift();
      clock.paused = true;
    }, 2);
  });
  const paused = () => expect(page.locator('#pause')).toHaveAttribute('aria-pressed', 'true', { timeout: slow });
  await page.getByRole('button', { name: '4×' }).click();
  await page.getByRole('button', { name: 'Start Mission' }).click();
  await expect(page.locator('#execute')).toBeDisabled();
  await paused();
  await expect(page.locator('#left-held')).toHaveText('1번 원형판');
  await expect(page.locator('#right-held')).toHaveText('1번 원형판');
  await page.locator('#pause').click();
  await paused();
  await expect(page.locator('#discs')).toHaveText('1 / 5');
  await expect(page.locator('#rings')).toHaveText('0 / 4');
  await expect(page.locator('#slots')).toHaveText('7 / 8');
  await expect(page.locator('#rack-sight')).toHaveText('원형판 4개 · 링 4개');
  await expect(page.locator('#left-slots i[data-slot=free]')).toHaveCount(3);
  await expect(page.locator('#right-slots i[data-slot=free]')).toHaveCount(4);
  await expect(page.locator('#sight-miss')).toHaveText('실제와 차이 판 0.1 · 칸 0.2 mm');
  await expect(page.locator('#contact')).toHaveText('없음');
  expect(await page.evaluate(() => window.states.slice(0, 5))).toEqual(['IDLE', 'PREPARE_TRAVEL', 'NAVIGATE_TO_WORKSTATION', 'ALIGN_AND_DOCK', 'SCAN_BOXES']);
});

test('pause freezes, stop halts, a collision is reported and reset starts over', async ({ page }) => {
  const x = () => page.evaluate(() => window.mobile.simulation.base()[0]);
  await page.keyboard.press('Enter');
  await reaches(page, 'NAVIGATE_TO_WORKSTATION');
  await page.keyboard.press('Space');
  await expect(page.locator('#pause')).toHaveAttribute('aria-pressed', 'true');
  const paused = await x();
  await page.waitForTimeout(400);
  expect(await x()).toBe(paused);
  await page.keyboard.press('Space');
  await expect.poll(x).toBeGreaterThan(paused + 0.05);
  await page.keyboard.press('Escape');
  await expect(page.locator('#phase')).toHaveText('중지');
  await page.keyboard.press('0');
  await expect(page.locator('#phase')).toHaveText('대기');
  expect(await x()).toBeCloseTo(-3.6, 2);

  await page.keyboard.press('Enter');
  await reaches(page, 'NAVIGATE_TO_WORKSTATION');
  await page.evaluate(() => {
    const { position: [px, py, pz] } = window.mobile.simulation.tool('left');
    window.mobile.simulation.placePlate('disc_5', [px, py, pz], [1, 0, 0, 0]);
  });
  await expect(page.locator('#phase')).toHaveText('실패');
  await expect(page.locator('#message')).toHaveAttribute('data-tone', 'error');
  await expect(page.locator('#contact')).toHaveAttribute('data-tone', 'alert');
  await page.getByRole('button', { name: 'Reset' }).click();
  await expect(page.locator('#execute')).toBeEnabled();
});

test('the two simulators link to each other and share the language', async ({ page }) => {
  await page.locator('#language').click();
  await expect(page.getByRole('heading', { level: 1 })).toHaveText('Mobile Dual-Arm Simulator');
  await page.getByRole('link', { name: 'Fixed cell' }).click();
  await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true');
  await expect(page.locator('html')).toHaveAttribute('lang', 'en');
  await page.getByRole('link', { name: 'Mobile robot' }).click();
  await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true');
  await expect(page.locator('#message')).toContainText('Press Start Mission');
});

test('the mission runs on a phone and every control is reachable @phone', async ({ page }) => {
  await page.locator('#execute').tap();
  await reaches(page, 'NAVIGATE_TO_WORKSTATION');
  const { width, height } = page.viewportSize()!;
  expect(await page.evaluate(() => document.documentElement.scrollWidth)).toBeLessThanOrEqual(width);
  for (const id of ['execute', 'pause', 'stop', 'reset', 'language', 'camera']) {
    const box = (await page.locator(`#${id}`).boundingBox())!;
    expect(box.x).toBeGreaterThanOrEqual(0);
    expect(box.x + box.width).toBeLessThanOrEqual(width);
    expect(box.y + box.height).toBeLessThanOrEqual(height);
  }
  await page.locator('#inside').scrollIntoViewIfNeeded();
  await page.locator('#inside').check();
  await page.locator('#grip').tap();
  await expect(page.locator('#panel')).toHaveAttribute('data-drawer', 'closed');
  await page.locator('#stop').tap();
  await expect(page.locator('#phase')).toHaveText('중지');
});
