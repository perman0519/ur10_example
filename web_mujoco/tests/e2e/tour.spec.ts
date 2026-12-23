// import type { Locator } from '@playwright/test';
// import { expect, test, visitKey, type Page } from './fixtures.ts';
//
// test.use({ firstVisit: true });
// test.describe.configure({ timeout: process.env.CI ? 480_000 : 60_000 });
//
// const total = 4;
// const bubble = (page: Page) => page.locator('.tour-bubble');
// const press = async (page: Page, name: string) => tapOrClick(page, page.locator(`[data-tour=${name}]`));
// const task = (page: Page) => page.locator('.tour-task');
// const finished = (page: Page) => expect(task(page)).toHaveAttribute('data-done', 'true');
// const step = (page: Page, number: number) => expect(page.locator('.tour-count')).toHaveText(`${number} / ${total}`);
// const visit = (page: Page) => page.evaluate((key) => localStorage.getItem(key), visitKey);
// const touching = (page: Page) => page.evaluate(() => matchMedia('(pointer: coarse)').matches);
//
// async function tapOrClick(page: Page, target: Locator) {
//   if (await touching(page)) await target.tap();
//   else await target.click();
// }
//
// async function pointAt(page: Page, x: number, y: number) {
//   if (await touching(page)) await page.touchscreen.tap(x, y);
//   else await page.mouse.click(x, y);
// }
//
// async function pressAt(page: Page, selector: string, fraction: number) {
//   const { x, y, width, height } = (await page.locator(selector).boundingBox())!;
//   await pointAt(page, x + fraction * width, y + height / 2);
// }
//
// async function pickInScene(page: Page, name: 'cube' | 'tray_green') {
//   const { x, y } = await page.evaluate((id) => {
//     const { simulation, viewer } = window.ur10;
//     return viewer.screenPosition(id === 'cube' ? simulation.objectBox(id).position : simulation.tray(id).position);
//   }, name);
//   await pointAt(page, x, y);
// }
//
// const inPhase = (page: Page, phase: string, then?: 'pause' | 'drop') => page.waitForFunction(([wanted, action]) => {
//   const { session, simulation } = window.ur10;
//   if (session.phase !== wanted) return false;
//   if (action === 'pause') session.setPaused(true);
//   if (action === 'drop') simulation.setGripper(0.1);
//   return true;
// }, [phase, then] as const, { polling: 5 });
//
// const sceneCentre = (page: Page) => page.evaluate(() => {
//   const view = document.getElementById('view')!.getBoundingClientRect();
//   const panel = document.getElementById('panel')!.getBoundingClientRect();
//   const beside = panel.left >= view.right - 1;
//   return { x: view.left + view.width / 2, y: view.top + (beside ? view.height : panel.top) * 0.55 };
// });
//
// async function drag(page: Page, dx: number, dy: number, button: 'left' | 'right' = 'left') {
//   const { x, y } = await sceneCentre(page);
//   await page.mouse.move(x, y);
//   await page.mouse.down({ button });
//   await page.mouse.move(x + dx, y + dy, { steps: 5 });
//   await page.mouse.up({ button });
// }
//
// async function fingers(page: Page, from: [number, number][], to: [number, number][]) {
//   const { x, y } = await sceneCentre(page);
//   const devtools = await page.context().newCDPSession(page);
//   const points = (progress: number) => from.map(([fx, fy], index) =>
//     ({ x: x + fx + (to[index][0] - fx) * progress, y: y + fy + (to[index][1] - fy) * progress, id: index }));
//   await devtools.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: points(0) });
//   for (let move = 1; move <= 5; ++move)
//     await devtools.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: points(move / 5) });
//   await devtools.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
//   await devtools.detach();
// }
//
// const layout = (page: Page) => page.evaluate(() => {
//   const box = (element: Element) => {
//     const { left, top, right, bottom } = element.getBoundingClientRect();
//     return { left, top, right, bottom };
//   };
//   const speech = document.querySelector('.tour-bubble')!;
//   const body = document.querySelector('.tour-body')!;
//   return {
//     bubble: box(speech), cut: body.scrollHeight - body.clientHeight, screen: { width: innerWidth, height: innerHeight },
//     spots: [...document.querySelectorAll<SVGElement>('[data-spot]')].map((spot) => ({ name: spot.dataset.spot!, ...box(spot) })),
//   };
// });
//
// async function wellPlaced(page: Page, where: string) {
//   const problem = async () => {
//     const before = await layout(page);
//     await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve))));
//     const now = await layout(page);
//     const { bubble: speech, screen, spots, cut } = now;
//     if (JSON.stringify(before) !== JSON.stringify(now)) return 'still moving';
//     if (speech.left < 0 || speech.top < 0 || speech.right > screen.width || speech.bottom > screen.height) return 'the bubble leaves the screen';
//     if (cut > 1) return `the bubble text is cut by ${cut} px`;
//     for (const { name, left, top, right, bottom } of spots) {
//       if (left < 0 || top < 0 || right > screen.width || bottom > screen.height) return `${name} is highlighted off the screen`;
//       const [width, height] = [Math.min(right, speech.right) - Math.max(left, speech.left), Math.min(bottom, speech.bottom) - Math.max(top, speech.top)];
//       if (name !== '#view' && width > 1 && height > 1) return `the bubble covers ${name} by ${width.toFixed(0)} x ${height.toFixed(0)} px`;
//     }
//     return 'none';
//   };
//   await expect.poll(problem, { message: where }).toBe('none');
// }
//
// const spots = (page: Page) => page.evaluate(() => [...document.querySelectorAll<SVGElement>('[data-spot]')].map(({ dataset }) => dataset.spot));
//
// const toStep = async (page: Page, wanted: number) => {
//   if (await page.locator('[data-tour=begin]').count()) await press(page, 'begin');
//   for (;;) {
//     const now = Number((await page.locator('.tour-count').textContent())!.split(' ')[0]);
//     if (now >= wanted) return;
//     await press(page, await page.locator('[data-tour=skip]').count() ? 'skip' : 'next');
//     await step(page, now + 1);
//   }
// };
//
// const ticks = (page: Page) => page.evaluate(() =>
//   [...document.querySelectorAll<HTMLElement>('.tour-body dt[data-done]')].map(({ dataset }) => dataset.done === 'true'));
//
// async function walk(page: Page) {
//   const touch = await touching(page);
//   await step(page, 1);
//   await wellPlaced(page, 'welcome');
//   await press(page, 'begin');
//
//   await step(page, 2);
//   await wellPlaced(page, 'camera');
//   expect(await spots(page)).toEqual(['#view']);
//   await expect(page.locator('[data-tour=next]')).toBeDisabled();
//   expect(await ticks(page)).toEqual([false, false, false]);
//   if (touch) await fingers(page, [[0, 0]], [[70, 8]]);
//   else await drag(page, 110, 8);
//   await expect.poll(() => ticks(page)).toEqual([true, false, false]);
//   if (touch) await fingers(page, [[-60, 0], [60, 0]], [[-40, 0], [40, 0]]);
//   else {
//     const { x, y } = await sceneCentre(page);
//     await page.mouse.move(x, y);
//     await page.mouse.wheel(0, 400);
//   }
//   await expect.poll(async () => (await ticks(page))[1]).toBe(true);
//   if (!touch) expect(await ticks(page)).toEqual([true, true, false]);
//   if (touch) await fingers(page, [[-30, 0], [30, 0]], [[10, 40], [70, 40]]);
//   else await drag(page, 60, 40, 'right');
//   await expect.poll(() => ticks(page)).toEqual([true, true, true]);
//   await finished(page);
//   await wellPlaced(page, 'camera done');
//   await press(page, 'next');
//
//   await step(page, 3);
//   await wellPlaced(page, 'cube');
//   expect(await spots(page)).toEqual(['cube', '[data-name=cube]']);
//   await pickInScene(page, 'cube');
//   await expect.poll(() => spots(page)).toEqual(['tray', '[data-name=tray_green]']);
//   await wellPlaced(page, 'tray');
//   await pickInScene(page, 'tray_green');
//   await inPhase(page, 'transfer');
//   await expect(task(page)).toContainText('로봇이 큐브를 옮깁니다');
//   await wellPlaced(page, 'watch');
//
//   await expect(page.locator('.tour-count')).toHaveText(`4 / ${total}`, { timeout: process.env.CI ? 200_000 : 45_000 });
//   expect(await page.evaluate(() => window.ur10.simulation.trayOf('cube'))).toBe('tray_green');
//   await wellPlaced(page, 'finish');
//   await press(page, 'finish');
//
//   await expect(page.locator('.tour')).toHaveCount(0);
//   await expect(page.locator('#help')).toBeFocused();
//   expect(await visit(page)).toBe('completed');
//   expect(await page.evaluate(() => window.ur10.simulation.trayOf('cube'))).toBe('tray_green');
// }
//
// for (const tag of ['', ' @phone'])
//   test(`the whole tutorial can be done by operating the simulator${tag}`, async ({ page }) => {
//     await walk(page);
//   });
//
// test('it opens on the first visit only, and again from the help button', async ({ page }) => {
//   await step(page, 1);
//   await press(page, 'leave-tour');
//   await expect(page.locator('.tour')).toHaveCount(0);
//   expect(await visit(page)).toBe('skipped');
//   await page.reload();
//   await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true');
//   await expect(page.locator('.tour')).toHaveCount(0);
//   await page.locator('#language').click();
//   expect(await visit(page)).toBe('skipped');
//   await page.locator('#help').click();
//   await step(page, 1);
//   await expect(bubble(page)).toContainText('How to use the UR10 simulator');
//   await page.locator('#help').click();
//   await expect(page.locator('.tour')).toHaveCount(1);
// });
//
// for (const tag of ['', ' @phone'])
//   test(`the first screen offers both languages${tag}`, async ({ page }) => {
//     const choice = (language: string) => page.locator(`[data-tour=speak-${language}]`);
//     await expect(choice('ko')).toHaveAttribute('aria-pressed', 'true');
//     await tapOrClick(page, choice('en'));
//     await expect(bubble(page)).toContainText('How to use the UR10 simulator');
//     await expect(choice('en')).toHaveAttribute('aria-pressed', 'true');
//     await expect(page.locator('#reset')).toContainText('Reset');
//     await expect(page.locator('html')).toHaveAttribute('lang', 'en');
//     await wellPlaced(page, 'in English');
//     expect(await visit(page)).toBeNull();
//     await page.reload();
//     await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true');
//     await expect(bubble(page)).toContainText('How to use the UR10 simulator');
//     await tapOrClick(page, choice('ko'));
//     await expect(bubble(page)).toContainText('UR10 시뮬레이터 사용법');
//     await press(page, 'begin');
//     await expect(choice('ko')).toBeHidden();
//   });
//
// test('steps can be skipped, repeated and left at any time', async ({ page }) => {
//   await press(page, 'begin');
//   await press(page, 'skip');
//   await step(page, 3);
//   await press(page, 'previous');
//   await step(page, 2);
//   await expect(page.locator('[data-tour=next]')).toBeDisabled();
//   await drag(page, 110, 8);
//   await expect.poll(() => ticks(page)).toEqual([true, false, false]);
//   await press(page, 'previous');
//   await step(page, 1);
//   await press(page, 'begin');
//   expect(await ticks(page)).toEqual([true, false, false]);
//   await press(page, 'leave');
//   await expect(page.locator('.tour')).toHaveCount(0);
//   expect(await visit(page)).toBe('skipped');
// });
//
// test.describe('with a touch screen and a mouse', () => {
//   test.use({ hasTouch: true });
//   test('the instructions follow the input in use', async ({ page }) => {
//     await page.locator('[data-tour=begin]').click();
//     await expect(bubble(page)).toContainText('왼쪽 버튼으로 끌기');
//     const { x, y } = await sceneCentre(page);
//     await page.touchscreen.tap(x, y);
//     await expect(bubble(page)).toContainText('한 손가락으로 끌기');
//     await page.mouse.click(x, y);
//     await expect(bubble(page)).toContainText('왼쪽 버튼으로 끌기');
//   });
// });
//
// test('changing the viewpoint with a button does not count as moving the camera', async ({ page }) => {
//   await press(page, 'begin');
//   for (const view of ['top', 'front', 'side', 'start']) {
//     await page.locator(`[data-view=${view}]`).click();
//     await wellPlaced(page, view);
//   }
//   expect(await ticks(page)).toEqual([false, false, false]);
// });
//
// test('only the highlighted part of the panel reacts, and the 3D view always does', async ({ page }) => {
//   await press(page, 'begin');
//   const selected = () => page.evaluate(() => window.ur10.session.selected);
//   await wellPlaced(page, 'camera');
//   await pressAt(page, '[data-name=cylinder]', 0.1);
//   await pressAt(page, '[data-name=disc]', 0.5);
//   await pressAt(page, '#reset', 0.5);
//   expect(await selected()).toBeNull();
//   await pressAt(page, '#pause', 0.5);
//   expect(await page.evaluate(() => window.ur10.session.paused)).toBe(true);
//   await pressAt(page, '#pause', 0.5);
//   await pickInScene(page, 'cube');
//   expect(await selected()).toBe('cube');
//   await pickInScene(page, 'cube');
//   await toStep(page, 3);
//   await wellPlaced(page, 'cube');
//   await pressAt(page, '[data-name=cube]', 0.5);
//   await wellPlaced(page, 'tray');
//   await pressAt(page, '[data-name=tray_blue]', 0.5);
//   expect(await page.evaluate(() => window.ur10.session.busy)).toBe(false);
//   await pressAt(page, '[data-name=tray_green]', 0.5);
//   await inPhase(page, 'approach');
// });
//
// test('the scene of a returning visitor is set aside and comes back', async ({ page }) => {
//   await press(page, 'leave-tour');
//   await page.evaluate(() => {
//     const { session, viewer } = window.ur10;
//     session.setMode('joint');
//     session.setJoint(0, 0.2);
//     session.setGripper(0.03);
//     viewer.look('front');
//   });
//   await expect.poll(() => page.evaluate(() => window.ur10.simulation.width())).toBeLessThan(0.032);
//   const state = () => page.evaluate(() => {
//     const { session, simulation, viewer } = window.ur10;
//     const { position, target } = viewer.pose();
//     return {
//       mode: session.mode, target: session.target, gripper: simulation.gripperGoal, message: session.message.tone,
//       joints: simulation.joints().map((value) => value.toFixed(3)), cube: simulation.objectBox('cube').position.map((value) => value.toFixed(4)),
//       camera: [...position.toArray(), ...target.toArray()].map((value) => value.toFixed(3)),
//     };
//   });
//   const before = await state();
//   await page.locator('#help').click();
//   await expect(bubble(page)).toContainText('원래대로 돌아옵니다');
//   expect(await state()).toEqual(before);
//   await press(page, 'begin');
//   expect(await page.evaluate(() => window.ur10.session.pristine)).toBe(true);
//   await toStep(page, 3);
//   await pickInScene(page, 'cube');
//   await expect(task(page)).toHaveText('초록 상자를 누르세요.');
//   await pickInScene(page, 'tray_green');
//   await inPhase(page, 'lift');
//   await press(page, 'skip');
//   await expect(bubble(page)).toContainText('시작하기 전의 장면으로 돌아갑니다');
//   await press(page, 'finish');
//   expect(await state()).toEqual(before);
//   expect(await page.evaluate(() => window.ur10.session.busy)).toBe(false);
// });
//
// test('a running transfer continues after the tutorial was opened and closed', async ({ page }) => {
//   await press(page, 'leave-tour');
//   await page.evaluate(() => {
//     window.ur10.session.selectObject('cylinder');
//     void window.ur10.session.deliver('tray_blue');
//   });
//   await inPhase(page, 'transfer', 'pause');
//   await page.locator('#help').click();
//   await press(page, 'begin');
//   expect(await page.evaluate(() => [window.ur10.session.busy, window.ur10.session.paused])).toEqual([false, false]);
//   await press(page, 'leave');
//   expect(await page.evaluate(() => [window.ur10.simulation.touch().held, window.ur10.session.phase])).toEqual(['cylinder', 'transfer']);
//   await page.locator('#pause').click();
//   await expect.poll(() => page.evaluate(() => window.ur10.session.deliveries), { timeout: process.env.CI ? 200_000 : 30_000 }).toBe(1);
//   expect(await page.evaluate(() => window.ur10.simulation.trayOf('cylinder'))).toBe('tray_blue');
// });
//
// test('leaving or going back during the transfer does not disturb it', async ({ page }) => {
//   await toStep(page, 3);
//   await pickInScene(page, 'cube');
//   await expect(task(page)).toHaveText('초록 상자를 누르세요.');
//   await pickInScene(page, 'tray_green');
//   await inPhase(page, 'lift');
//   await press(page, 'previous');
//   await press(page, 'skip');
//   await step(page, 3);
//   await expect(task(page)).toContainText('로봇이 큐브를 옮깁니다');
//   await press(page, 'leave');
//   await expect(page.locator('.tour')).toHaveCount(0);
//   await expect.poll(() => page.evaluate(() => window.ur10.session.deliveries), { timeout: process.env.CI ? 200_000 : 30_000 }).toBe(1);
//   expect(await page.evaluate(() => window.ur10.simulation.trayOf('cube'))).toBe('tray_green');
// });
//
// test('it explains what to do when the tutorial cannot go on', async ({ page }) => {
//   await toStep(page, 3);
//   await page.keyboard.press('Space');
//   await expect(task(page)).toHaveText('일시정지 상태입니다. 재개를 누르세요.');
//   expect(await spots(page)).toEqual(['#pause']);
//   await page.locator('#pause').click();
//   await expect(task(page)).toHaveText('작업대에 있는 빨간 큐브를 누르세요.');
//   await page.keyboard.press('2');
//   await expect(task(page)).toHaveText('Pick & Place 탭을 누르세요.');
//   await page.locator('#tab-pick').click();
//
//   for (const [position, target] of [[[-0.45, 2.6, 0.35], [-0.45, 0, 0.05]], [[-1.7, -1.2, 1], [1.5, -1.2, 0.3]]]) {
//     await page.evaluate(([from, to]) => {
//       const { viewer } = window.ur10;
//       const pose = viewer.pose();
//       viewer.aim({ position: pose.position.fromArray(from), target: pose.target.fromArray(to) });
//     }, [position, target]);
//     await expect(page.locator('.tour-hint')).toContainText('시점 초기화를 누르면 보입니다');
//     expect(await spots(page)).toEqual(['#camera', '[data-name=cube]']);
//     await wellPlaced(page, 'hidden cube');
//     await page.locator('#camera').click();
//     await expect(page.locator('.tour-hint')).toHaveCount(0);
//   }
//
//   await pickInScene(page, 'cube');
//   await pickInScene(page, 'tray_green');
//   await inPhase(page, 'transfer', 'drop');
//   await expect(page.locator('.tour-alert')).toContainText('파지 실패');
//   await wellPlaced(page, 'after a lost cube');
//   await press(page, 'retry');
//   await expect(page.locator('.tour-alert')).toHaveCount(0);
//   await expect(task(page)).toHaveText('작업대에 있는 빨간 큐브를 누르세요.');
//   expect(await page.evaluate(() => window.ur10.session.pristine)).toBe(true);
// });
//
// test('every step fits in English', async ({ page }) => {
//   await tapOrClick(page, page.locator('[data-tour=speak-en]'));
//   await wellPlaced(page, 'step 1');
//   await press(page, 'begin');
//   for (let index = 2; index <= total; ++index) {
//     await step(page, index);
//     await wellPlaced(page, `step ${index}`);
//     expect(await bubble(page).innerText()).not.toMatch(/[ㄱ-힣]/);
//     if (index < total) await press(page, 'skip');
//   }
// });
//
// test('highlights and bubble follow the window size', async ({ page }) => {
//   await toStep(page, 3);
//   for (const [width, height] of [[393, 659], [1360, 820]]) {
//     await page.setViewportSize({ width, height });
//     await wellPlaced(page, `${width}x${height}`);
//     const cube = await page.evaluate(() => window.ur10.viewer.screenPosition(window.ur10.simulation.objectBox('cube').position));
//     const spot = (await layout(page)).spots.find(({ name }) => name === 'cube')!;
//     expect(cube.x).toBeGreaterThan(spot.left);
//     expect(cube.x).toBeLessThan(spot.right);
//     expect(cube.y).toBeGreaterThan(spot.top);
//     expect(cube.y).toBeLessThan(spot.bottom);
//   }
// });
//
// test('the highlight follows the cube while the camera turns', async ({ page }) => {
//   await toStep(page, 3);
//   await wellPlaced(page, 'before');
//   const { x, y } = await sceneCentre(page);
//   await page.mouse.move(x, y - 150);
//   await page.mouse.down();
//   for (const move of [20, 40, 60]) {
//     await page.mouse.move(x + move, y - 150);
//     await expect.poll(() => page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => {
//       const cube = window.ur10.viewer.screenPosition(window.ur10.simulation.objectBox('cube').position);
//       const spot = document.querySelector('[data-spot=cube]')!.getBoundingClientRect();
//       resolve(Math.hypot(cube.x - (spot.left + spot.right) / 2, cube.y - (spot.top + spot.bottom) / 2) < 12);
//     })))).toBe(true);
//   }
//   await page.mouse.up();
// });
//
// test('folding the panel is noticed and undone from the grip @phone', async ({ page }) => {
//   await toStep(page, 3);
//   await page.locator('#grip').tap();
//   await press(page, 'previous');
//   await expect(page.locator('#panel')).toHaveAttribute('data-drawer', 'closed');
//   await press(page, 'skip');
//   await expect(page.locator('#panel')).toHaveAttribute('data-drawer', 'open');
//   await page.locator('#grip').tap();
//   await expect(page.locator('.tour-hint')).toHaveText('패널이 접혀 있습니다. 손잡이를 누르면 펼쳐집니다.');
//   await expect.poll(() => spots(page)).toEqual(['cube', '#grip']);
//   await wellPlaced(page, 'folded');
//   await pickInScene(page, 'cube');
//   await expect(task(page)).toHaveText('초록 상자를 누르세요.');
//   await page.locator('#grip').tap();
//   await expect(page.locator('.tour-hint')).toHaveCount(0);
//   await wellPlaced(page, 'unfolded');
// });
//
// test('it works with the keyboard and does not take over the shortcuts', async ({ page }) => {
//   await expect(page.locator('[data-tour=begin]')).toBeFocused();
//   await page.keyboard.press('Enter');
//   await step(page, 2);
//   await press(page, 'skip');
//   await page.keyboard.press('Space');
//   await step(page, 3);
//   expect(await page.evaluate(() => window.ur10.session.paused)).toBe(true);
//   await page.keyboard.press('Space');
//   await page.locator('[data-tour=skip]').focus();
//   await page.keyboard.press('Space');
//   await step(page, 4);
//   expect(await page.evaluate(() => window.ur10.session.paused)).toBe(false);
//   await page.locator('[data-tour=finish]').focus();
//   await page.keyboard.press('Escape');
//   await expect(page.locator('.tour')).toHaveCount(0);
// });
//
// test('nothing is left behind after closing it', async ({ page }) => {
//   const devtools = await page.context().newCDPSession(page);
//   await devtools.send('Performance.enable');
//   const count = async () => {
//     await devtools.send('HeapProfiler.collectGarbage');
//     const { metrics } = await devtools.send('Performance.getMetrics');
//     return Object.fromEntries(metrics.filter(({ name }) => ['JSEventListeners', 'Nodes'].includes(name)).map(({ name, value }) => [name, value]));
//   };
//   const visitOnce = async () => {
//     await toStep(page, 3);
//     await press(page, 'leave');
//     await expect(page.locator('.tour')).toHaveCount(0);
//   };
//   await visitOnce();
//   await page.locator('#help').click();
//   await visitOnce();
//   const before = await count();
//   for (let round = 0; round < 6; ++round) {
//     await page.locator('#help').click();
//     await visitOnce();
//   }
//   const after = await count();
//   expect(after.JSEventListeners).toBeLessThanOrEqual(before.JSEventListeners);
//   expect(after.Nodes).toBeLessThanOrEqual(before.Nodes + 5);
// });
