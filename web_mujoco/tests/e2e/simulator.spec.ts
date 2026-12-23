import { expect, test, type Page } from './fixtures.ts';

const message = (page: Page) => page.locator('#message');
const enter = async (page: Page, selector: string, value: number) => {
  await page.fill(selector, String(value));
  await page.press(selector, 'Enter');
};
const joints = (page: Page) => page.evaluate(() => window.ur10.simulation.joints().map((value) => (value * 180) / Math.PI));
const tcp = (page: Page) => page.evaluate(() => window.ur10.simulation.tool().position.map((value) => value * 1000));
const place = (page: Page, name: string) => page.evaluate((id) => {
  const { simulation, viewer } = window.ur10;
  const raised = (rise: number, [x, y, z]: number[]) => viewer.screenPosition([x, y, z + rise]);
  if (id.startsWith('tray')) return raised(0, simulation.tray(id as 'tray_green').position);
  if (id.startsWith('crate')) return raised(-0.2, [...simulation.freeSlots(id as 'crate_1')[0].position.slice(0, 2), simulation.crate(id as 'crate_1').top]);
  return raised(id.startsWith('ring') ? 0.16 : 0, simulation.objectBox(id as 'cube').position);
}, name);

const recordDemo = (page: Page, item: string) => page.evaluate((name) => {
  const { session, simulation } = window.ur10;
  const record: Window['record'] = { phases: [], carried: [], highest: 0 };
  const step = simulation.step.bind(simulation);
  simulation.step = () => {
    step();
    const { phase } = session;
    if (phase && phase !== record.phases.at(-1)) record.phases.push(phase);
    if (phase === 'transfer') {
      const { held, assisted } = simulation.touch();
      if (name.startsWith('ring') && assisted !== name) throw new Error('Support grip lost during transfer');
      if (!record.carried.includes(held)) record.carried.push(held);
    }
    record.highest = Math.max(record.highest, simulation.objectBox(name as 'cube').position[2]);
  };
  window.record = record;
}, item);

const demoRecord = async (page: Page) => {
  await expect.poll(() => page.evaluate(() => window.record.phases.length > 0 && !window.ur10.session.busy),
    { timeout: process.env.CI ? 200_000 : 45_000 }).toBe(true);
  return page.evaluate(() => window.record);
};
const demoPhases = ['approach', 'descend', 'grasp', 'lift', 'transfer', 'lower', 'release', 'retreat', 'return'];

const frames = (page: Page, count: number) => page.evaluate(async (wanted) => {
  for (let index = 0; index < wanted; ++index) await new Promise(requestAnimationFrame);
}, count);

const pauseDuring = (page: Page, phase: string) => page.waitForFunction((wanted) => {
  if (window.ur10.session.phase !== wanted) return false;
  document.getElementById('pause')!.click();
  return true;
}, phase, { polling: 5 });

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

test('pick and place comes first and is selected', async ({ page }) => {
  await expect(page.locator('[role=tab] > span')).toHaveText(['Pick & Place', 'Joint', 'IK']);
  await expect(page.locator('#tab-pick')).toHaveAttribute('aria-selected', 'true');
  await expect(message(page)).toHaveText('옮길 물체를 고르고 놓을 상자를 선택하세요.');
  await expect(page.locator('#objects')).toBeVisible();
  await expect(page.locator('#execute')).toBeHidden();
});

test('joint mode moves the robot and the gripper', async ({ page }) => {
  await page.click('#tab-joint');
  await expect(page.locator('#execute')).toBeDisabled();
  await page.locator('#slider-0').fill('10');
  await enter(page, '#value-4', 115);
  await expect(message(page)).toHaveText('목표에 갈 수 있습니다. 실행을 누르세요.');
  expect((await joints(page))[0]).toBeCloseTo(-36.43, 1);
  await page.click('#execute');
  await expect(page.locator('#phase')).toHaveText('이동');
  await expect(page.locator('#tab-ik')).toBeDisabled();
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.');
  await page.waitForTimeout(300);
  const reached = await joints(page);
  expect(reached[0]).toBeCloseTo(10, 1);
  expect(reached[4]).toBeCloseTo(115, 1);
  await page.locator('#width').fill('30');
  await expect(page.locator('#width-now')).toHaveText(/^(29\.\d|30\.\d) mm$/);
  await page.click('#home');
  await expect.poll(async () => (await joints(page))[0]).toBeCloseTo(-36.43, 1);
});

test('joint limits are refused', async ({ page }) => {
  await page.click('#tab-joint');
  await enter(page, '#value-5', 400);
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
  await enter(page, '#goal-0', 340);
  await enter(page, '#goal-1', 0);
  await enter(page, '#goal-2', 150);
  await expect(message(page)).toHaveAttribute('data-tone', 'error');
  await expect(page.locator('#execute')).toBeDisabled();
  (await joints(page)).forEach((value, joint) => expect(value).toBeCloseTo(before[joint], 1));
});

test('pause freezes and reset restores immediately', async ({ page }) => {
  await page.click('#tab-joint');
  await page.locator('#slider-0').fill('60');
  await page.click('#execute');
  await page.waitForFunction(() => {
    const { progress } = window.ur10.simulation;
    if (!progress || progress.time < 0.3 * progress.duration) return false;
    document.getElementById('pause')!.click();
    return true;
  }, null, { polling: 5 });
  const frozen = await joints(page);
  expect(frozen[0]).toBeGreaterThan(-36.43);
  expect(frozen[0]).toBeLessThan(50);
  await page.waitForTimeout(500);
  expect(await joints(page)).toEqual(frozen);
  await page.click('#pause');
  await expect.poll(async () => (await joints(page))[0]).toBeGreaterThan(frozen[0] + 1);
  await page.click('#reset');
  expect((await joints(page))[0]).toBeCloseTo(-36.43, 2);
  await expect(page.locator('#phase')).toHaveText('대기');
});

test('clicking an object and a tray runs the whole demo', async ({ page }) => {
  await page.click('#tab-pick');
  const cube = await place(page, 'cube');
  await page.mouse.click(cube.x, cube.y);
  await expect(page.locator('[data-name=cube]')).toHaveAttribute('aria-pressed', 'true');
  const tray = await place(page, 'tray_blue');
  await recordDemo(page, 'cube');
  await page.mouse.click(tray.x, tray.y);
  const { phases, carried, highest } = await demoRecord(page);
  expect(phases).toEqual(demoPhases);
  expect(carried).toEqual(['cube']);
  expect(highest).toBeGreaterThan(0.1);
  await expect(message(page)).toHaveText('빨간 큐브 → 파란 상자 배치 완료');
  await expect(page.locator('[data-name=cube] small')).toHaveText('파란 상자');
});

test('a teddy bear is picked in the 3D view and ends up standing in a tray', async ({ page }) => {
  const bear = await place(page, 'bear_white');
  await page.mouse.click(bear.x, bear.y);
  await expect(message(page)).toHaveText('흰 인형을(를) 놓을 초록·파란 상자를 선택하세요.');
  await expect(page.locator('[data-name=bear_white]')).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('n');
  await expect(page.locator('[data-name=bear_white]')).toHaveAttribute('aria-pressed', 'false');
  await page.keyboard.press('n');
  await recordDemo(page, 'bear_white');
  await page.keyboard.press('a');
  const { phases, carried, highest } = await demoRecord(page);
  expect(phases).toEqual(demoPhases);
  expect(carried).toEqual(['bear_white']);
  expect(highest).toBeGreaterThan(0.15);
  await expect(message(page)).toHaveText('흰 인형 → 초록 상자 배치 완료');
  expect(await page.evaluate(() => window.ur10.simulation.objectBox('bear_white').rotation[8])).toBeGreaterThan(0.999);
});

test('a ring goes from the rack into a free slot of a crate', async ({ page }) => {
  const count = (name: string) => page.locator(`[data-name=${name}] small`);
  await expect(count('ring')).toHaveText('랙에 5개');
  await expect(count('crate_1')).toHaveText('빈칸 3개');
  await expect(count('disc')).toHaveText('랙에 2개');
  await expect(count('crate_2')).toHaveText('빈칸 4개');
  const ring = await place(page, 'ring_3');
  await page.mouse.click(ring.x, ring.y);
  await expect(message(page)).toHaveText('3번 링을(를) 놓을 칸막이 상자를 선택하세요.');
  await expect(page.locator('[data-name=ring]')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.locator('[data-name=tray_blue]')).toBeDisabled();
  await recordDemo(page, 'ring_3');
  const crate = await place(page, 'crate_2');
  await page.mouse.click(crate.x, crate.y);
  const { phases, carried, highest } = await demoRecord(page);
  await expect(message(page)).toHaveText('3번 링 → 칸막이 상자 2 빈칸에 삽입 완료');
  expect(phases).toEqual(demoPhases);
  expect(carried).toEqual(['ring_3']);
  expect(highest).toBeGreaterThan(0.55);
  await expect(count('ring')).toHaveText('랙에 4개');
  await expect(count('crate_1')).toHaveText('빈칸 3개');
  await expect(count('crate_2')).toHaveText('빈칸 3개');
});

test('the lying disc is stood up and goes into a crate', async ({ page }) => {
  const status = page.locator('[data-name=disc_3] small');
  await expect(status).toHaveText('받침 위');
  const disc = await place(page, 'disc_3');
  await page.mouse.click(disc.x, disc.y);
  await expect(message(page)).toHaveText('눕힌 원형판을(를) 놓을 칸막이 상자를 선택하세요.');
  await expect(page.locator('[data-name=disc_3]')).toHaveAttribute('aria-pressed', 'true');
  await expect(page.locator('[data-name=disc]')).toHaveAttribute('aria-pressed', 'false');
  await recordDemo(page, 'disc_3');
  await page.keyboard.press('d');
  const { phases } = await demoRecord(page);
  await expect(message(page)).toHaveText('눕힌 원형판 → 칸막이 상자 1 빈칸에 삽입 완료');
  expect(phases).toContain('raise');
  await expect(status).toHaveText('칸막이 상자 1');
  await expect(page.locator('[data-name=crate_1] small')).toHaveText('빈칸 2개');
});

test('small objects, rings and discs offer only the places that fit', async ({ page }) => {
  await page.keyboard.press('q');
  for (const name of ['tray_green', 'tray_blue']) await expect(page.locator(`[data-name=${name}]`)).toBeEnabled();
  for (const name of ['crate_1', 'crate_2']) await expect(page.locator(`[data-name=${name}]`)).toBeDisabled();
  await page.keyboard.press('o');
  await expect(message(page)).toHaveText('1번 링을(를) 놓을 칸막이 상자를 선택하세요.');
  for (const name of ['tray_green', 'tray_blue']) await expect(page.locator(`[data-name=${name}]`)).toBeDisabled();
  for (const name of ['crate_1', 'crate_2']) await expect(page.locator(`[data-name=${name}]`)).toBeEnabled();
  await page.keyboard.press('p');
  await expect(message(page)).toHaveText('1번 원형판을(를) 놓을 칸막이 상자를 선택하세요.');
  await expect(page.locator('[data-name=ring]')).toHaveAttribute('aria-pressed', 'false');
  for (const name of ['tray_green', 'tray_blue']) await expect(page.locator(`[data-name=${name}]`)).toBeDisabled();
  for (const name of ['crate_1', 'crate_2']) await expect(page.locator(`[data-name=${name}]`)).toBeEnabled();
  await page.keyboard.press('f');
  await pauseDuring(page, 'approach');
  await expect(message(page)).toHaveText('1번 원형판 → 칸막이 상자 2');
});

test('the demo locks manual control and can be stopped', async ({ page }) => {
  await page.click('#tab-pick');
  await page.click('[data-name=block]');
  await page.click('[data-name=tray_green]');
  await pauseDuring(page, 'approach');
  await expect(page.locator('#phase')).toHaveText('일시정지 (접근)');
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
  await page.tap('#tab-joint');
  for (const id of ['execute', 'pause', 'stop', 'home', 'reset']) await expect(page.locator(`#${id}`)).toBeInViewport({ ratio: 1 });
  await page.tap('#tab-pick');
  for (const name of ['cube', 'cylinder', 'block', 'bear_brown', 'bear_white', 'ring', 'disc', 'disc_3', 'tray_green', 'tray_blue', 'crate_1', 'crate_2']) {
    await page.locator(`[data-name=${name}]`).scrollIntoViewIfNeeded();
    await expect(page.locator(`[data-name=${name}]`)).toBeInViewport({ ratio: 1 });
  }
  await page.tap('[data-name=cylinder]');
  await page.tap('[data-name=tray_green]');
  await expect(message(page)).toHaveText('노란 원기둥 → 초록 상자 배치 완료', { timeout: process.env.CI ? 200_000 : 30_000 });
});

for (const tag of ['', ' @phone'])
  test(`the first view is close and hides no part of the robot${tag}`, async ({ page }) => {
    const { robot, width } = await page.evaluate(() => {
      const { simulation, viewer } = window.ur10;
      const { data, model } = simulation;
      const hinges = Array.from(model.jnt_type as Int32Array).flatMap((type, joint) => (type === 3 ? [joint] : [])).filter((_, i) => i % 12 < 6);
      if (simulation.joints().some((value, index) => value !== data.qpos[model.jnt_qposadr[hinges[index]]])) throw new Error('not the arm');
      const canvas = viewer.canvas.getBoundingClientRect();
      return {
        robot: [...hinges.map((joint) => Array.from(data.xanchor.slice(3 * joint, 3 * joint + 3) as Float64Array)), simulation.tool().position]
          .map((point) => viewer.screenPosition(point)),
        width: canvas.width,
      };
    });
    const covers = await page.locator('.title h1, .status div:visible, .corner button, #readout, #panel').evaluateAll((nodes) => nodes.map((node) => node.getBoundingClientRect().toJSON()));
    for (const { x, y } of robot) {
      expect(x).toBeGreaterThan(0);
      expect(x).toBeLessThan(width);
      expect(y).toBeGreaterThan(0);
      expect(covers.filter((box) => x > box.left && x < box.right && y > box.top && y < box.bottom)).toEqual([]);
    }
    expect(robot).toHaveLength(13);
    const xs = robot.map(({ x }) => x);
    expect((Math.max(...xs) - Math.min(...xs)) / width).toBeGreaterThan(0.4);
  });

test('the drawer slides down on a phone and leaves the 3D view usable @phone', async ({ page }) => {
  const client = await page.context().newCDPSession(page);
  const swipe = async (from: { x: number; y: number }, distance: number) => {
    await client.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [from] });
    for (let step = 1; step <= 8; ++step)
      await client.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [{ x: from.x, y: from.y + (distance * step) / 8 }] });
    await client.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
  };
  const middle = async (selector: string) => {
    const box = (await page.locator(selector).boundingBox())!;
    return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
  };
  const top = async () => (await page.locator('#panel').boundingBox())!.y;
  const height = page.viewportSize()!.height;
  const openTop = await top();
  expect(openTop).toBeLessThan(0.5 * height);

  await swipe(await middle('#grip'), 0.4 * height);
  await expect(page.locator('#grip')).toHaveAttribute('aria-expanded', 'false');
  await expect.poll(top).toBeGreaterThan(0.8 * height);
  await expect(page.locator('#readout')).toBeHidden();
  for (const id of ['message', 'pause', 'stop', 'home', 'reset']) await expect(page.locator(`#${id}`)).toBeInViewport({ ratio: 1 });

  await frames(page, 3);
  const cube = await place(page, 'cube');
  expect(cube.y).toBeGreaterThan(openTop);
  await page.touchscreen.tap(cube.x, cube.y);
  await expect(message(page)).toHaveText('빨간 큐브을(를) 놓을 초록·파란 상자를 선택하세요.');
  const tray = await place(page, 'tray_green');
  await page.touchscreen.tap(tray.x, tray.y);
  await expect(page.locator('#phase')).toHaveAttribute('data-activity', 'demo');
  await page.tap('#stop');

  await swipe(await middle('#grip'), -0.4 * height);
  await expect(page.locator('#grip')).toHaveAttribute('aria-expanded', 'true');
  await expect.poll(top).toBeCloseTo(openTop, 0);
  await swipe(await middle('#tab-joint'), 0.4 * height);
  await expect(page.locator('#grip')).toHaveAttribute('aria-expanded', 'false');
  await expect(page.locator('#tab-pick')).toHaveAttribute('aria-selected', 'true');
  await page.tap('#grip');
  await expect(page.locator('#grip')).toHaveAttribute('aria-expanded', 'true');
  await expect.poll(top).toBeCloseTo(openTop, 0);
  await page.tap('#tab-joint');
  await expect(page.locator('#tab-joint')).toHaveAttribute('aria-selected', 'true');
});

test('keyboard shortcuts press the buttons that show them', async ({ page }) => {
  const paused = page.locator('#pause');
  await page.click('#tab-joint');
  await page.locator('#slider-0').fill('30');
  await page.keyboard.press('Enter');
  await expect(page.locator('#phase')).toHaveText('이동');
  await page.keyboard.press('Space');
  await expect(paused).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('Space');
  await expect(paused).toHaveAttribute('aria-pressed', 'false');
  await page.keyboard.press('Escape');
  await expect(message(page)).toHaveText('정지했습니다. 현재 자세를 유지합니다.');
  await page.keyboard.press('0');
  await expect(message(page)).toHaveText('초기 상태로 되돌렸습니다.');

  await page.keyboard.press('3');
  await expect(page.locator('#tab-ik')).toHaveAttribute('aria-selected', 'true');
  await page.keyboard.press('t');
  await expect(page.locator('[data-gizmo=rotate]')).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('1');
  await page.keyboard.press('w');
  await expect(page.locator('[data-name=cylinder]')).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('a');
  await pauseDuring(page, 'approach');
  await expect(message(page)).toHaveText('노란 원기둥 → 초록 상자');
  await page.keyboard.press('Escape');
  await expect(message(page)).toHaveText('데모를 중지했습니다. 현재 자세를 유지합니다.');
  await page.keyboard.press('h');
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.');
});

test('space pauses even after a button was clicked, but not while tabbing', async ({ page }) => {
  const paused = page.locator('#pause');
  await page.click('[data-name=cube]');
  await page.keyboard.press('Space');
  await expect(paused).toHaveAttribute('aria-pressed', 'true');
  await expect(page.locator('[data-name=cube]')).toHaveAttribute('aria-pressed', 'true');
  await page.keyboard.press('Space');
  await expect(paused).toHaveAttribute('aria-pressed', 'false');
  await page.locator('[data-name=cube]').focus();
  await page.keyboard.press('Tab');
  await expect(page.locator('[data-name=cylinder]')).toBeFocused();
  await page.keyboard.press('Space');
  await expect(page.locator('[data-name=cylinder]')).toHaveAttribute('aria-pressed', 'true');
  await expect(paused).toHaveAttribute('aria-pressed', 'false');
});

test('typing numbers does not trigger shortcuts', async ({ page }) => {
  await page.click('#tab-joint');
  await page.click('#value-0');
  await page.keyboard.press('ControlOrMeta+a');
  await page.keyboard.type('10');
  await expect(page.locator('#tab-joint')).toHaveAttribute('aria-selected', 'true');
  await page.keyboard.press('Enter');
  await expect(message(page)).toHaveText('목표에 갈 수 있습니다. 실행을 누르세요.');
  expect((await joints(page))[0]).toBeCloseTo(-36.43, 1);
  await page.keyboard.press('Enter');
  await expect(message(page)).toHaveText('목표 자세에 도착했습니다.');
  await expect.poll(async () => (await joints(page))[0]).toBeCloseTo(10, 1);
});

test('r resets the view, also with a Korean input method', async ({ page }) => {
  const before = await place(page, 'cube');
  const shift = async () => {
    const now = await place(page, 'cube');
    return Math.hypot(now.x - before.x, now.y - before.y);
  };
  for (const key of ['r', 'ㄱ']) {
    await page.mouse.move(700, 150);
    await page.mouse.down();
    await page.mouse.move(560, 190, { steps: 5 });
    await page.mouse.up();
    await expect.poll(shift).toBeGreaterThan(20);
    await page.evaluate((pressed) => document.body.dispatchEvent(new KeyboardEvent('keydown', { key: pressed, code: 'KeyR', bubbles: true })), key);
    await frames(page, 3);
    expect(await shift()).toBeLessThan(2);
  }
});

test('top, front and side views look along the axes', async ({ page }) => {
  const project = (positions: number[][]) => page.evaluate((list) => list.map((position) => window.ur10.viewer.screenPosition(position)), positions);
  const [origin, x, y, z] = [[-0.25, 0.12, 0.4], [-0.05, 0.12, 0.4], [-0.25, 0.32, 0.4], [-0.25, 0.12, 0.6]];
  const views = [
    { key: 'z', name: 'top', x: [0, -1], y: [-1, 0], z: [0, 0] },
    { key: 'x', name: 'front', x: [0, 0], y: [-1, 0], z: [0, -1] },
    { key: 'c', name: 'side', x: [1, 0], y: [0, 0], z: [0, -1] },
  ];
  for (const press of [(view: (typeof views)[number]) => page.keyboard.press(view.key), (view: (typeof views)[number]) => page.click(`[data-view=${view.name}]`)])
    for (const view of views) {
      await press(view);
      const [from, ...tips] = await project([origin, x, y, z]);
      tips.forEach((tip, axis) => {
        const [right, down] = [view.x, view.y, view.z][axis];
        const [dx, dy] = [tip.x - from.x, tip.y - from.y];
        if (right || down) expect(dx * right + dy * down).toBeGreaterThan(40);
        expect(Math.abs(right ? dy : dx)).toBeLessThan(3);
        if (!right && !down) expect(Math.abs(dy)).toBeLessThan(3);
      });
    }
});

test.describe('in English', () => {
  test.use({ locale: 'en-US' });

  test('the browser language decides and the choice is remembered', async ({ page }) => {
    const hangul = () => page.evaluate(() => {
      const texts = [document.title, document.body.innerText, ...[...document.querySelectorAll('[aria-label]')].map((node) => node.ariaLabel)];
      return texts.join('\n').match(/.*[\uac00-\ud7a3].*/g)?.filter((line) => !/^한국어/.test(line)) ?? [];
    });
    await expect(page.locator('html')).toHaveAttribute('lang', 'en');
    await expect(message(page)).toHaveText('Choose an object, then choose where it goes.');
    for (const tab of ['#tab-ik', '#tab-joint', '#tab-pick']) {
      await page.click(tab);
      expect(await hangul()).toEqual([]);
    }
    await page.click('#tab-ik');
    await enter(page, '#goal-0', -2200);
    await expect(message(page)).toHaveText(/^Target out of reach \(\d+ mm short\)$/);
    await page.click('#language');
    await expect(message(page)).toHaveText(/^도달할 수 없는 목표입니다 \(\d+ mm 부족\)$/);
    await expect(page.locator('html')).toHaveAttribute('lang', 'ko');
    await page.reload();
    await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true');
    await expect(page).toHaveTitle('UR10 웹 시뮬레이터');
    await page.keyboard.press('l');
    await expect(page).toHaveTitle('UR10 Web Simulator');
    await page.click('[data-name=cube]');
    await page.click('[data-name=tray_blue]');
    await expect(message(page)).toHaveText('Red cube → blue tray');
    await expect(message(page)).toHaveText('Red cube placed in the blue tray.', { timeout: process.env.CI ? 200_000 : 40_000 });
  });
});

test('the loading bar follows the download and every file is fetched once', async ({ page }) => {
  const network = await page.context().newCDPSession(page);
  await network.send('Network.enable');
  await network.send('Network.clearBrowserCache');
  await network.send('Network.emulateNetworkConditions', { offline: false, latency: 20, downloadThroughput: 4e6, uploadThroughput: 4e6 });
  await page.addInitScript(() => {
    const seen: number[] = Object.assign(window, { seen: [] }).seen;
    const look = () => {
      const bar = document.querySelector<HTMLProgressElement>('#loading-bar');
      if (bar && bar.value !== seen.at(-1)) seen.push(bar.value);
      if (document.getElementById('app')?.dataset.ready !== 'true') setTimeout(look, 10);
    };
    look();
  });
  await page.reload();
  await expect(page.locator('#app')).toHaveAttribute('data-ready', 'true', { timeout: 60_000 });
  const { seen, fetched } = await page.evaluate(() => ({
    seen: (window as unknown as { seen: number[] }).seen,
    fetched: (performance.getEntriesByType('resource') as PerformanceResourceTiming[])
      .filter(({ name, transferSize }) => /\.(wasm|bin)$/.test(name) && transferSize > 0).map(({ name }) => name.split('/').at(-1)!.split('-')[0]),
  }));
  expect(seen.filter((value) => value > 0.05 && value < 0.9).length).toBeGreaterThan(3);
  expect(seen).toEqual([...seen].sort((a, b) => a - b));
  expect(fetched.sort()).toEqual(['arm_ik', 'models', 'mujoco']);
});

test('adds a block and drags it across the table', async ({ page }) => {
  await page.click('[data-add=cube]');
  await expect(page.locator('[data-name=cube_2]')).toHaveAttribute('aria-pressed', 'true');
  const where = () => page.evaluate(() => {
    const { simulation, viewer } = window.ur10;
    const { position } = simulation.objectBox('cube_2');
    return { position, screen: viewer.screenPosition(position), camera: viewer.pose().azimuth };
  });
  const before = await where();
  await page.mouse.move(before.screen.x, before.screen.y);
  await page.mouse.down();
  await page.mouse.move(before.screen.x + 40, before.screen.y + 10, { steps: 8 });
  await page.mouse.up();
  const after = await where();
  expect(Math.hypot(after.position[0] - before.position[0], after.position[1] - before.position[1])).toBeGreaterThan(0.02);
  expect(after.camera).toBeCloseTo(before.camera, 5);
  await page.click('#remove');
  await expect(page.locator('[data-name=cube_2]')).toBeHidden();
});

test.describe('on a sharp display', () => {
  test.use({ deviceScaleFactor: 2 });
  test('the fur gets fewer layers when it is small on the screen', async ({ page }) => {
    const layers = (distance: number) => page.evaluate((away) => {
      const { simulation, viewer } = window.ur10;
      const [x, y, z] = simulation.objectBox('bear_white').position;
      viewer.aim({ target: { x, y, z }, position: { x: x - away, y, z: z + 0.1 } } as Parameters<typeof viewer.aim>[0]);
      viewer.render(simulation.data);
      return viewer['furs'].filter((fur) => fur.parent!.visible).map((fur) => fur.geometry.instanceCount);
    }, distance);
    const [near, far] = [await layers(0.35), await layers(4)];
    expect(new Set(near)).toEqual(new Set([18]));
    expect(new Set(far)).toEqual(new Set([9]));
  });
});
