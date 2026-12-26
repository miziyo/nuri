// 화면을 실제 브라우저로 열어 누르고 끌어 본다. Playwright가 있는 곳에서 손으로 돌린다 (Julia 시험에는 들어 있지 않다).
// 사용: node packages/NuriScreen/test/browser/screen_check.js [화면 사진을 둘 폴더]

const { spawn, execFileSync } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-screen-'));
const nuri = (...args) => ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), ...args];
const operation = (...args) => JSON.parse(execFileSync('julia', nuri(...args, '--project', project), { encoding: 'utf8' }));

async function start() {
  const server = spawn('julia', nuri('gui', project, '--port', '8740', '--no-browser'), { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  return { server, address };
}

async function main() {
  fs.mkdirSync(path.join(project, 'parts'));
  const copy = (name, as = name) => fs.copyFileSync(path.join(root, 'examples/step', name), path.join(project, 'parts', as));
  const specialName = '<img src=x onerror=alert(1)>.step';
  const windows = process.platform === 'win32';
  copy('stepped_plate.step');
  copy('lap_joint.step', windows ? 'lap_joint.step' : specialName);
  const { server, address } = await start();
  const browser = await chromium.launch();
  const problems = [];
  const open = async (settings, query = '', checkName = false) => {
    const page = await browser.newPage(settings);
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
    page.on('dialog', () => problems.push('파일 이름이 코드로 실행되었습니다'));
    if (windows && checkName) {
      // Windows 파일명에는 꺾쇠를 넣을 수 없어 첫 목록 응답에서만 실제 파일의 이름을 바꾼다.
      await page.route('**/api/file_list', async (route) => {
        const response = await route.fetch();
        const result = await response.json();
        const part = result.files.find((file) => file.path === 'parts/lap_joint.step');
        assert.ok(part, '실제 부품이 목록에 없습니다');
        part.path = `parts/${specialName}`;
        await route.fulfill({ response, json: result });
      }, { times: 1 });
    }
    await page.goto(address + query);
    await page.waitForFunction(() => window.nuri?.look);
    return page;
  };
  const picture = async (page, name) => pictures && page.screenshot({ path: path.join(pictures, `${name}.png`) });
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await open({ viewport: { width: 1360, height: 820 } }, '', true);
    const panel = (name) => page.locator(`#panel-${name}`);
    const areaOf = (name) => page.evaluate((id) => document.getElementById(`panel-${id}`).parentElement.dataset.area ?? 'float', name);
    const selected = () => page.evaluate(() => window.nuri.selected.map((face) => face.number));
    // 면의 가운데가 보이는 자리 (창의 px)
    const spot = (test) => page.evaluate((source) => {
      const { view, shape } = window.nuri, face = shape.shapes[0].faces.find(new Function('face', `return ${source}`));
      view.draw();
      const box = view.container.getBoundingClientRect(), [x, y] = view.project(face.center_m);
      return { x: box.left + x, y: box.top + y, number: face.number };
    }, test);
    const drag = async (from, to) => { await page.mouse.move(...from); await page.mouse.down(); await page.mouse.move((from[0] + to[0]) / 2, (from[1] + to[1]) / 2); await page.mouse.move(...to); };
    const grab = async (name) => { const box = await panel(name).locator('header').boundingBox(); return [box.x + 30, box.y + 12]; };
    const saved = (work) => Promise.all([page.waitForResponse((reply) => reply.url().endsWith('/api/ui_edit') && reply.ok()), work()]).then(() => page.waitForTimeout(150));

    await step('파일 이름은 글로만 보인다', async () => {
      await page.getByText(specialName).first().waitFor();
      if (windows) {
        await panel('files').getByRole('button', { name: '새로 읽기' }).click();
        await page.locator('[data-path="parts/lap_joint.step"]').waitFor();
      }
    });
    await step('부품을 열고 3D에서 면을 고른다', async () => {
      await page.click('[data-path="parts/stepped_plate.step"]');
      await page.waitForFunction(() => window.nuri.shape?.shapes[0].faces.length === 11);
      const top = await spot('face.normal && face.normal[2] > 0.9');
      await page.mouse.click(top.x, top.y);
      assert.deepEqual(await selected(), [top.number]);
      await panel('selection').getByText(`faces = [${top.number}]`).waitFor();
      const side = await spot('face.normal && face.normal[1] < -0.9');
      await page.keyboard.down('Shift');
      await page.mouse.click(side.x, side.y);
      await page.keyboard.up('Shift');
      assert.deepEqual(await selected(), [top.number, side.number]);
      await picture(page, 'faces');
    });
    await step('방향 그림과 집중 보기, 해석 전 패널의 표시를 확인한다', async () => {
      const tools = page.getByRole('toolbar', { name: '3D 보기' });
      for (const title of ['맞추기', '비스듬히', '앞', '오른쪽', '위', '모서리', '면 이름표', '화면 바꾸기']) {
        const control = tools.getByRole('button', { name: title, exact: true });
        assert.equal(await control.locator('svg[aria-hidden="true"]').count(), 1);
        assert.ok(await control.getAttribute('title'));
      }
      const marked = await tools.locator('svg path[fill="currentColor"]').evaluateAll((paths) => paths.map((path) => path.getAttribute('d')));
      assert.equal(new Set(marked).size, 3);
      assert.equal(await panel('settings').isVisible(), false);
      assert.equal(await panel('results').isVisible(), false);
      assert.equal(await panel('conditions').locator('button.choice').count(), 7);
      const before = await page.evaluate(() => window.nuri.look.layout);
      const faces = await selected();
      await tools.getByRole('button', { name: '집중 보기' }).click();
      await page.waitForFunction(() => window.nuri.view.width === innerWidth);
      assert.equal(await panel('files').isVisible(), false);
      await page.keyboard.press('Escape');
      await page.waitForFunction(() => window.nuri.view.width < innerWidth);
      assert.equal(await panel('files').isVisible(), true);
      assert.deepEqual(await selected(), faces);
      assert.deepEqual(await page.evaluate(() => window.nuri.look.layout), before);
    });
    await step('위아래로도 막히지 않고 한 바퀴를 돈다', async () => {
      const axes = () => page.evaluate(() => window.nuri.view.axesNow);
      const far = (one, other) => Math.max(...['right', 'up', 'back'].flatMap((name) => one[name].map((value, at) => Math.abs(value - other[name][at]))));
      const start = await axes();
      // 한 바퀴는 2π / 0.008 = 785.4 px다. 왼쪽 단추로 반, 가운데 단추로 나머지를 돈다.
      const seen = [];
      for (const [button, share] of [['left', 0.25], ['left', 0.25], ['middle', 0.25], ['middle', 0.25]]) {
        const length = 2 * Math.PI / 0.008 * share;
        await page.mouse.move(700, 600);
        await page.mouse.down({ button });
        for (let at = 1; at <= 10; at++) await page.mouse.move(700, 600 + length * at / 10);
        await page.mouse.up({ button });
        seen.push(await axes());
      }
      assert.ok(far(seen[1], start) > 1.5, '반 바퀴를 돌면 뒤집혀 보인다');
      assert.ok(seen[1].up[2] < -0.5);
      assert.ok(far(seen[3], start) < 0.01, JSON.stringify([start, seen[3]]));
      // 비스듬히 여러 번 돌려도 세 축은 서로 수직이고 길이가 1이다.
      const worst = await page.evaluate(() => {
        const { view } = window.nuri, dot = (a, b) => a.reduce((sum, value, at) => sum + value * b[at], 0);
        for (let count = 0; count < 5000; count++) view.turn(7 - count % 13, count % 11 - 4);
        const { right, up, back } = view.axesNow;
        return Math.max(...[dot(right, up), dot(up, back), dot(back, right), dot(right, right) - 1, dot(up, up) - 1, dot(back, back) - 1].map(Math.abs));
      });
      assert.ok(worst < 1e-12);
      await page.getByRole('button', { name: '비스듬히' }).click();
      assert.ok(far(await axes(), start) < 1e-12);
    });
    await step('돌린 뒤에도 보이는 면을 고른다', async () => {
      const before = await page.evaluate(() => window.nuri.view.axesNow);
      await drag([700, 700], [500, 740]);
      await page.mouse.up();
      const after = await page.evaluate(() => window.nuri.view.axesNow);
      const along = (one, other) => one.reduce((sum, value, at) => sum + value * other[at], 0);
      assert.ok(along(after.back, before.up) > 0.1, '아래로 끌면 위쪽이 보인다');
      assert.ok(along(after.back, before.right) > 0.5, '왼쪽으로 끌면 오른쪽이 보인다');
      assert.equal((await selected()).length, 2);
      const top = await spot('face.normal && face.normal[2] > 0.9');
      await page.mouse.click(top.x, top.y);
      assert.deepEqual(await selected(), [top.number]);
      await panel('faces').getByText('오목한 원기둥').click();
      assert.deepEqual(await selected(), [11]);
    });
    await step('빈 곳을 누르면 고르기가 지워진다', async () => {
      await page.mouse.click(300, 800);
      assert.deepEqual(await selected(), []);
    });
    await step('패널을 끌어 오른쪽에 붙이고, 가운데에 띄운다', async () => {
      const right = await page.locator('.area[data-area="right"]').boundingBox();
      await drag(await grab('faces'), [right.x + 60, right.y + right.height - 20]);
      await saved(() => page.mouse.up());
      assert.equal(await areaOf('faces'), 'right');
      await drag(await grab('selection'), [700, 300]);
      await saved(() => page.mouse.up());
      assert.equal(await areaOf('selection'), 'float');
      await drag(await grab('selection'), [700, 815]);
      await saved(() => page.mouse.up());
      assert.equal(await areaOf('selection'), 'bottom');
      await picture(page, 'moved');
    });
    await step('자리의 크기를 끌어서 바꾸고, 다시 열어도 남는다', async () => {
      const left = await page.locator('.area[data-area="left"]').boundingBox();
      await drag([left.x + left.width, 400], [left.x + left.width + 90, 400]);
      await saved(() => page.mouse.up());
      await page.reload();
      await page.waitForFunction(() => window.nuri?.shape);
      assert.equal(Math.round((await page.locator('.area[data-area="left"]').boundingBox()).width), Math.round(left.width) + 90);
      assert.equal(await areaOf('selection'), 'bottom');
    });
    await step('패널을 숨기고 다시 연다', async () => {
      await saved(() => panel('files').getByLabel('이 패널 숨기기').click());
      assert.equal(await panel('files').isVisible(), false);
      await saved(() => page.getByRole('button', { name: '부품 열기' }).click());
      assert.equal(await panel('files').isVisible(), true);
    });
    await step('창을 좁히거나 패널을 접어도 3D가 보이고 저장한 너비는 남는다', async () => {
      const viewport = page.viewportSize();
      const original = await page.evaluate(() => window.nuri.look.layout.areas);
      const setAreas = (areas) => saved(() => page.evaluate((areas) => window.nuri.editLook({ layout: { areas } }), areas));
      const check = async (width, left, right) => {
        await page.setViewportSize({ width, height: viewport.height });
        await page.waitForFunction(([left, right]) => {
          const areas = window.nuri.layout.areas;
          const canvas = window.nuri.view;
          return areas.left.offsetWidth === left && areas.right.offsetWidth === right
            && canvas.width === innerWidth - left - right && canvas.height === canvas.container.getBoundingClientRect().height;
        }, [left, right]);
        const view = await page.locator('.view canvas').boundingBox();
        assert.ok(view.width >= 320 && view.height > 0);
        assert.equal(view.x, left);
        assert.equal(view.width, width - left - right);
      };
      await setAreas({ left: { size: 550 }, right: { size: 550 } });
      await check(1600, 550, 550);
      const canvas = page.locator('.view canvas');
      const camera = () => page.evaluate(() => {
        const { axesNow, target, zoom } = window.nuri.view;
        return { axesNow, target, zoom };
      });
      await canvas.press('0');
      const wide = await camera();
      await check(1024, 352, 352);
      await check(800, 240, 240);
      const narrow = await camera();
      assert.deepEqual(narrow.axesNow, wide.axesNow);
      assert.ok(narrow.zoom < wide.zoom);
      // 형상을 감싼 상자의 여덟 꼭짓점이 모두 창 안에 있는지 확인한다.
      const inside = await page.evaluate(() => {
        const view = window.nuri.view;
        for (let corner = 0; corner < 8; corner++) {
          const point = [0, 1, 2].map((axis) => view.box[(corner >> axis) & 1][axis]);
          const [x, y] = view.project(point);
          if (!(x >= 0 && x <= view.width && y >= 0 && y <= view.height)) return false;
        }
        return true;
      });
      assert.ok(inside);
      await picture(page, 'narrow');
      await canvas.press('+');
      await canvas.press('Shift+ArrowRight');
      const manual = await camera();
      assert.ok(manual.zoom > narrow.zoom);
      assert.notDeepEqual(manual.target, narrow.target);
      await check(1600, 550, 550);
      assert.deepEqual(await camera(), manual);
      await canvas.press('0');
      assert.deepEqual(await camera(), wide);
      await check(800, 240, 240);
      await saved(() => panel('files').getByLabel('이 패널 숨기기').click());
      await check(800, 0, 480);
      await check(1024, 0, 550);
      await saved(() => page.getByRole('button', { name: '부품 열기' }).click());
      await check(761, 220, 221);
      await page.setViewportSize({ width: 390, height: viewport.height });
      const mobile = await page.locator('.view canvas').boundingBox();
      assert.equal(mobile.width, await page.locator('#frame').evaluate((frame) => frame.clientWidth));
      assert.equal((await panel('files').boundingBox()).width, mobile.width);
      await check(1420, 550, 550);

      // 한계에서 더 늘려도 원래 너비를 잃지 않는다. 줄일 때는 보이는 경계에서 시작한다.
      const grip = page.getByRole('separator', { name: '왼쪽 자리의 크기' });
      await check(1024, 352, 352);
      await grip.press('ArrowRight');
      await check(1600, 550, 550);
      await check(1024, 352, 352);
      const box = await grip.boundingBox();
      const start = [box.x + 3, box.y + 40];
      await drag(start, [start[0] - 40, start[1]]);
      await saved(() => page.mouse.up());
      await check(1024, 312, 392);
      await saved(() => grip.press('ArrowRight'));
      await check(1024, 332, 372);
      await page.reload();
      await page.waitForFunction(() => window.nuri?.shape);
      await check(1600, 332, 550);
      await setAreas(original);
      await page.setViewportSize(viewport);
    });
    await step('화면 바꾸기 패널에서 모양, 색, 이름을 바꾼다', async () => {
      await saved(() => page.getByRole('button', { name: '화면 바꾸기', exact: true }).click());
      const original = page.viewportSize();
      await page.setViewportSize({ width: 800, height: 540 });
      const size = panel('look').getByLabel('왼쪽 너비 (px)');
      await size.fill('290');
      await saved(() => panel('look').getByRole('button', { name: '크기 적용' }).click());
      const box = await panel('look').boundingBox();
      assert.ok(box.x >= 0 && box.y >= 0 && box.x + box.width <= 800 && box.y + box.height <= 540);
      await page.setViewportSize(original);
      await page.waitForFunction(() => window.nuri.layout.areas.left.offsetWidth === 290);
      await panel('look').getByRole('button', { name: '색과 글자', exact: true }).click();
      assert.equal(await page.evaluate(() => document.activeElement.textContent), '색과 글자');
      await saved(() => panel('look').getByRole('button', { name: '어둡게', exact: true }).click());
      await page.waitForFunction(() => getComputedStyle(document.body).backgroundColor === 'rgb(20, 24, 29)');
      assert.equal(await areaOf('selection'), 'bottom');
      await panel('look').getByLabel('고른 면', { exact: true }).fill('#ff00ff');
      await saved(() => page.keyboard.press('Enter'));
      await panel('look').getByLabel('면 목록 패널의 이름').fill('표면들');
      await saved(() => page.keyboard.press('Enter'));
      await panel('faces').getByRole('heading', { name: '표면들' }).waitFor();
      await panel('look').getByLabel('저장할 이름').fill('내 모양');
      await saved(() => page.keyboard.press('Enter'));
      await panel('look').getByRole('button', { name: '내 모양', exact: true }).waitFor();
      const remove = panel('look').getByRole('button', { name: '저장한 모양 내 모양 지우기' });
      const question = page.getByRole('dialog');
      await remove.focus();
      await remove.press('Enter');
      await question.waitFor();
      assert.equal(await page.evaluate(() => document.activeElement.textContent), '취소');
      await page.keyboard.press('Escape');
      await question.waitFor({ state: 'hidden' });
      assert.equal(await remove.evaluate((element) => document.activeElement === element), true);
      const name = panel('look').getByLabel('저장할 이름');
      await name.fill('내 모양');
      await name.press('Enter');
      await question.getByRole('button', { name: '취소' }).click();
      await question.waitFor({ state: 'hidden' });
      assert.equal(await name.inputValue(), '내 모양');
      assert.ok(await panel('look').getByRole('button', { name: '내 모양', exact: true }).isVisible());
      await picture(page, 'look');
      await saved(() => panel('look').getByRole('button', { name: '처음 모양으로', exact: true }).click());
      await page.waitForFunction(() => getComputedStyle(document.body).backgroundColor === 'rgb(233, 236, 239)');
      assert.equal(await areaOf('selection'), 'left');
    });
    await step('에이전트가 명령줄로 바꾸면 열린 화면이 따라 바뀐다', async () => {
      operation('ui', 'edit', '--theme', '{"background": "#0000ff"}', '--layout', '{"panels": {"faces": {"area": "bottom"}}}', '--author', 'claude');
      await page.waitForFunction(() => getComputedStyle(document.body).backgroundColor === 'rgb(0, 0, 255)');
      assert.equal(await areaOf('faces'), 'bottom');
    });
    await step('형상 파일이 바뀌면 다시 그린다', async () => {
      copy('plate_hole.step', 'stepped_plate.step');
      await page.waitForFunction(() => window.nuri.shape.shapes[0].faces.length === 7);
    });
    await step('CAD가 붙인 면 이름을 케이스에 쓴다', async () => {
      copy('bracket.step');
      await page.reload();
      await page.waitForFunction(() => window.nuri?.look);
      await page.evaluate(() => window.nuri.open('parts/bracket.step'));
      const named = await page.evaluate(() => { const face = window.nuri.shape.shapes[0].faces.find((other) => other.name); window.nuri.select([{ shape: 0, number: face.number }]); return face.name; });
      assert.ok(named);
      await panel('selection').getByText(`"${named}"`).waitFor();
      await picture(page, 'bracket');
    });
    await step('화면이 망가져도 처음 모양으로 연다', async () => {
      operation('ui', 'edit', '--css', 'body { display: none; }');
      const safe = await open({ viewport: { width: 1200, height: 800 } }, '?look=default');
      assert.equal(await safe.locator('body').isVisible(), true);
      await safe.getByRole('button', { name: '처음 모양으로 바꾸기' }).click();
      await safe.waitForFunction(() => window.nuri?.look && !location.search.includes('look'));
      assert.equal(await safe.locator('body').isVisible(), true);
      assert.equal(operation('ui', 'read').css, '');
    });
    await step('휴대폰에서 면을 고른다', async () => {
      operation('ui', 'edit', '--layout', '{"panels": {"faces": {"area": "float", "width": 900}}}');
      const phone = await open(devices['iPhone 13'], '?file=parts/stepped_plate.step');
      await phone.waitForFunction(() => window.nuri.shape);
      const box = await phone.locator('.view canvas').boundingBox();
      await phone.evaluate(() => window.nuri.view.look('top'));
      await phone.waitForTimeout(200);
      await phone.touchscreen.tap(box.x + box.width * 0.2, box.y + box.height / 2);
      await phone.waitForFunction(() => window.nuri.selected.length === 1);
      assert.equal(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
      assert.equal(await phone.evaluate(() => Math.round(document.getElementById('panel-faces').getBoundingClientRect().width) === document.documentElement.clientWidth), true);
      await picture(phone, 'phone');
      // 한 손가락으로 돌리고, 두 손가락을 비틀어 기울인다.
      const touch = await phone.context().newCDPSession(phone);
      const send = (type, ...points) => touch.send('Input.dispatchTouchEvent', { type, touchPoints: points.map(([x, y], id) => ({ x: box.x + x, y: box.y + y, id })) });
      const axes = () => phone.evaluate(() => window.nuri.view.axesNow);
      await send('touchStart', [100, 100]);
      for (let down = 20; down <= 220; down += 20) await send('touchMove', [100, 100 + down]);
      await send('touchEnd');
      const turned = await axes();
      assert.ok(turned.up[2] < -0.9, `위에서 본 뒤 더 끌면 윗면 너머로 돈다: ${JSON.stringify(turned)}`);
      await send('touchStart', [100, 150], [250, 150]);
      for (let part = 1; part <= 10; part++) await send('touchMove', [100, 150], [100 + 150 * Math.cos(part * 0.1), 150 + 150 * Math.sin(part * 0.1)]);
      await send('touchEnd');
      const tilted = await axes(), along = (one, other) => one.reduce((sum, value, at) => sum + value * other[at], 0);
      assert.ok(Math.abs(along(tilted.back, turned.back) - 1) < 1e-9);
      assert.ok(Math.abs(Math.acos(along(tilted.up, turned.up)) - 1) < 0.12);
    });
    // 없는 부품을 열면 화면에 이유가 나온다. 그때의 콘솔 오류는 위의 목록에 넣지 않는다.
    assert.deepEqual(problems, []);
    await step('없는 파일은 이유를 보인다', async () => {
      const wrong = await open({}, '?file=parts/none.step');
      await wrong.getByText('파일이 없습니다').waitFor();
    });
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('화면 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
