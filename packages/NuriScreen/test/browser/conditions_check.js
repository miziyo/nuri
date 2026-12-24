// 화면에서만 구조 해석 케이스를 만들어 본다: 재질, 고정, 하중, 자동 설정, 에이전트와 함께 고치기, 되돌리기.
// 사용: node packages/NuriScreen/test/browser/conditions_check.js [화면 사진을 둘 폴더]

const { spawn, execFile } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { promisify } = require('node:util');
const { chromium, devices } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-conditions-'));
const nuri = (...args) => ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), ...args];
const casePath = 'cases/판 당기기.toml';

async function main() {
  fs.mkdirSync(path.join(project, 'parts'));
  for (const name of ['stepped_plate', 'bracket', 'lap_joint']) fs.copyFileSync(path.join(root, `examples/step/${name}.step`), path.join(project, `parts/${name}.step`));
  const server = spawn('julia', nuri('gui', project, '--port', '8745', '--no-browser'), { stdio: ['ignore', 'pipe', 'inherit'] });
  const address = await new Promise((found, failed) => {
    let text = '';
    server.stdout.on('data', (part) => { text += part; const line = text.match(/http:\S+/); if (line) found(line[0]); });
    server.on('exit', () => failed(new Error('서버가 켜지지 않았습니다')));
  });
  const browser = await chromium.launch();
  const problems = [];
  const listen = (page) => {
    page.on('console', (message) => message.type() === 'error' && problems.push(message.text()));
    page.on('pageerror', (error) => problems.push(error.stack));
  };
  const step = async (name, work) => { await work(); console.log('통과:', name); };
  try {
    const page = await browser.newPage({ viewport: { width: 1360, height: 900 } });
    listen(page);
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);
    const panel = (name) => page.locator(`#panel-${name}`), conditions = panel('conditions'), settings = panel('settings');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    const read = async () => (await operation('case_read', { path: casePath })).data;
    const written = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test(await read())) return; await page.waitForTimeout(50); } assert.fail(`${test}: ${JSON.stringify(await read())}`); };
    const select = (test) => page.evaluate((source) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)).map((face) => ({ shape: 0, number: face.number }))), test);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const labels = () => page.locator('.view .label:visible').allTextContents();

    await step('형상에서 구조 해석 케이스를 만든다', async () => {
      await page.click('[data-path="parts/stepped_plate.step"]');
      await conditions.getByLabel('해석의 이름').fill('판 당기기');
      await conditions.getByRole('button', { name: '구조 해석 만들기' }).click();
      await conditions.getByText('재질을 고르십시오.').first().waitFor();
      assert.deepEqual(await read(), { case: { name: '판 당기기', solver: 'solid3d_static' }, geometry: { step: 'parts/stepped_plate.step' } });
      await page.locator(`[data-path="${casePath}"]`).waitFor();
    });
    await step('재질을 고르고 값을 고친다', async () => {
      await conditions.getByLabel('재질', { exact: true }).selectOption('S235');
      await written((data) => data.material?.yield_strength === 235e6 && data.material.name === 'S235');
      await conditions.getByText('값 보기와 고치기').click();
      await conditions.getByLabel('영률').fill('200');
      await page.keyboard.press('Enter');
      await written((data) => data.material.youngs_modulus === 200e9 && data.material.name === undefined);
    });
    await step('면을 골라 고정하고 하중을 준다', async () => {
      await select('face.normal && face.normal[0] < -0.9');
      await conditions.getByRole('button', { name: /고정하기/ }).click();
      await written((data) => data.fixed?.length === 1);
      await select('face.normal && face.normal[0] > 0.9 && face.center_m[0] > window.nuri.shape.shapes[0].upper_m[0] - 1e-6');
      await conditions.getByLabel('하중의 종류').selectOption('pressure');
      await conditions.getByLabel('하중의 크기').fill('-100');
      await picture('new-load');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.[0].pressure === -100e6);
      await conditions.getByText('빠진 조건이 없습니다.').waitFor();
      assert.deepEqual((await labels()).sort(), ['고정', '당김 100 MPa']);
      await picture('conditions');
    });
    await step('케이스가 예제와 같은 뜻이다', async () => {
      const [data, faces] = [await read(), await page.evaluate(() => window.nuri.shape.shapes[0].faces)];
      const ends = [data.fixed[0], data.load[0]].map((entry) => entry.faces.map((number) => faces[number - 1].center_m[0]));
      const [lower, upper] = await page.evaluate(() => [window.nuri.shape.shapes[0].lower_m[0], window.nuri.shape.shapes[0].upper_m[0]]);
      assert.deepEqual(ends.map((places) => places.length), [1, 1]);
      assert.ok(Math.abs(ends[0][0] - lower) < 1e-9 && Math.abs(ends[1][0] - upper) < 1e-9);
      assert.equal((await operation('case_check', { path: casePath })).ok, true);
    });
    await step('자동 설정의 값과 이유를 보고, 끄고, 다시 켠다', async () => {
      await settings.getByText('6 mm', { exact: true }).waitFor();
      await settings.getByText('가장 긴 변 0.12 m에 20개 이상').first().waitFor();
      await settings.getByLabel('자동: 요소의 크기').uncheck();
      await written((data) => data.mesh?.element_size === 0.006);
      await settings.getByLabel('요소의 크기', { exact: true }).fill('4');
      await page.keyboard.press('Enter');
      await written((data) => data.mesh.element_size === 0.004);
      await settings.getByText('자동이면 6 mm').waitFor();
      await settings.getByText('사용자가 정한 요소 크기를 그대로 씀').waitFor();
      await picture('settings');
      await settings.getByLabel('자동: 요소의 크기').check();
      await written((data) => data.mesh.element_size === 'auto');
      await settings.getByLabel('자동: 좌굴 하중 계수를 구한다').uncheck();
      await written((data) => data.analysis?.buckling_check === 'off');
    });
    await step('칸을 고른 뒤 화면이 다시 그려져도 새 숫자가 앞의 숫자에 이어 붙지 않는다', async () => {
      await page.evaluate(async () => {
        const [{ make, refill }, { numberInput }] = [await import('/dom.js'), await import('/condition_cards.js')];
        const box = make('div', { id: 'redrawn' }), field = () => numberInput('시험 칸', 1, {}, () => {});
        document.body.append(box);
        refill(box, field());
        box.firstChild.focus();
        box.firstChild.select();
        refill(box, field());
      });
      await page.keyboard.type('10');
      assert.equal(await page.locator('#redrawn input').inputValue(), '10');
      // 적을 때마다 글을 기억하는 칸: 적는 도중에 다시 그려도 적은 글자가 지워지지 않는다.
      for (const [type, letters] of [['search', 'abc'], ['number', '123']]) {
        await page.evaluate(async (type) => {
          const { make, refill } = await import('/dom.js');
          const box = document.getElementById('redrawn');
          let text = '';
          window.redraw = () => refill(box, make('input', { type, 'aria-label': `시험 ${type}`, value: text, oninput: (event) => { text = event.target.value; } }));
          window.redraw();
          box.firstChild.focus();
        }, type);
        for (const letter of letters) {
          await page.keyboard.type(letter);
          await page.evaluate(() => { window.redraw(); window.redraw(); });
        }
        assert.equal(await page.locator('#redrawn input').inputValue(), letters);
      }
      await page.evaluate(() => { document.getElementById('redrawn').remove(); delete window.redraw; });
    });
    await step('하중의 값을 고치고, 고정의 방향을 바꾸고, 지우고, 되돌린다', async () => {
      await conditions.getByLabel('하중 1의 압력').fill('-50');
      await page.keyboard.press('Enter');
      await written((data) => data.load[0].pressure === -50e6);
      await conditions.getByLabel('고정 1의 y 방향').uncheck();
      await written((data) => data.fixed[0].components?.join() === 'x,z');
      await conditions.getByRole('button', { name: '하중 1 지우기' }).click();
      await written((data) => !data.load?.length);
      await conditions.getByText('하중을 정하십시오.').waitFor();
      await conditions.getByRole('button', { name: '되돌리기', exact: true }).click();
      await written((data) => data.load?.[0].pressure === -50e6);
    });
    await step('힘의 방향을 고르고 무게를 넣는다', async () => {
      await select('face.normal && face.normal[2] > 0.9');
      await conditions.getByLabel('하중의 종류').selectOption('force');
      await conditions.getByLabel('힘의 방향').selectOption({ label: '면을 누르는 방향' });
      await conditions.getByLabel('하중의 크기').fill('1500');
      await page.keyboard.press('Enter');
      await written((data) => data.load.length === 2 && data.load[1].force.every((value, axis) => Math.abs(value - [0, 0, -1500][axis]) < 1e-6));
      await conditions.getByLabel('부품의 무게').check();
      await written((data) => data.body?.gravity.join() === '0,0,-9.81');
      assert.ok((await labels()).includes('힘 1.5 kN'));
    });
    await step('에이전트가 고치면 알리고, 되돌릴 수 있다', async () => {
      const { revision } = await operation('case_read', { path: casePath });
      await promisify(execFile)('julia', nuri('case', 'edit', '--path', casePath, '--revision', revision, '--edits', '[{"set": "load[1].pressure", "value": 2e6}]', '--author', 'claude', '--project', project));
      await page.locator('#notice').getByText('claude이(가) 케이스를 고쳤습니다: pressure = 2.0e6').waitFor();
      assert.equal(await conditions.getByLabel('하중 1의 압력').inputValue(), '2');
      await page.getByRole('button', { name: '고친 기록 열기' }).click();
      await panel('history').getByText('claude', { exact: true }).waitFor();
      await picture('agent');
      await page.locator('#notice').getByRole('button', { name: '되돌리기' }).click();
      await written((data) => data.load[0].pressure === -50e6);
    });
    await step('그사이 바뀐 파일은 덮어쓰지 않는다', async () => {
      const kept = await page.evaluate(async () => { const file = window.nuri.case; await file.waiting; file.revision = '0000000000000000'; return file.edit({ set: 'load[1].pressure', value: 1 }); });
      assert.equal(kept, false);
      await page.locator('#notice').getByText('방금 다른 프로그램이').waitFor();
      assert.equal((await read()).load[0].pressure, -50e6);
      problems.splice(0, problems.length, ...problems.filter((text) => !text.includes('409')));
    });
    await step('이어서 고친 값과 늦게 온 답이 다른 내용을 지우지 않는다', async () => {
      const { revision } = await operation('case_read', { path: casePath });
      await operation('case_edit', { path: casePath, revision, edits: [{ append: 'load', value: { faces: [1], force: [0, 0, 0] } }], author: 'gui' });
      const force = (axis) => conditions.getByLabel(`하중 3의 ${axis} 방향 힘`);
      await force('x').waitFor();
      // 첫 고치기가 끝나기 전에 두 번째 값을 적는다.
      await page.evaluate(() => { for (const [axis, value] of [['x', 100], ['y', 200]]) { const box = document.querySelector(`[aria-label="하중 3의 ${axis} 방향 힘"]`); box.value = value; box.dispatchEvent(new Event('change', { bubbles: true })); } });
      await written((data) => data.load[2].force[1] === 200);
      assert.deepEqual((await read()).load[2].force, [100, 200, 0]);
      // 지우기를 두 번 이어서 눌러도 하나만 지운다.
      await page.evaluate(async () => { await window.nuri.case.waiting; const button = document.querySelector('[aria-label="하중 1 지우기"]'); button.click(); button.click(); await window.nuri.case.waiting; });
      assert.equal((await read()).load.length, 2);
      assert.deepEqual((await read()).load[1].force, [100, 200, 0]);
      // 고치는 사이에 다른 파일을 열면 그 파일이 열린 채로 있다.
      await page.evaluate(async () => { const { nuri } = window; const edit = nuri.case.edit({ set: 'load[2].force', value: [1, 2, 3] }); const open = nuri.open('parts/bracket.step'); await Promise.all([edit, open]); await nuri.case.waiting; });
      assert.deepEqual(await page.evaluate(() => [window.nuri.shape.path, window.nuri.case.path]), ['parts/bracket.step', '']);
      assert.deepEqual((await read()).load[1].force, [1, 2, 3]);
    });
    await step('이름이 있는 면은 이름으로 적는다', async () => {
      await page.click('[data-path="parts/bracket.step"]');
      await conditions.getByRole('button', { name: '구조 해석 만들기' }).click();
      await page.waitForFunction(() => window.nuri.case.path === 'cases/bracket_해석.toml');
      await page.evaluate(() => window.nuri.select([{ shape: 0, number: window.nuri.shape.shapes[0].faces.find((face) => face.name).number }]));
      const name = await page.evaluate(() => window.nuri.face(window.nuri.selected[0]).name);
      await conditions.getByRole('button', { name: /고정하기/ }).click();
      await page.waitForFunction((wanted) => window.nuri.case.data.fixed?.[0].faces[0] === wanted, name);
    });
    await step('입체가 여럿이면 접촉 해석만 만들 수 있다', async () => {
      await page.click('[data-path="parts/lap_joint.step"]');
      await conditions.getByRole('button', { name: '접촉 해석 만들기' }).waitFor();
      assert.equal(await conditions.getByRole('button', { name: '구조 해석 만들기' }).count(), 0);
    });
    await step('휴대폰에서도 조건을 본다', async () => {
      const context = await browser.newContext(devices['iPhone 13']), phone = await context.newPage();
      listen(phone);
      await phone.goto(`${address}?file=${encodeURIComponent(casePath)}`);
      await phone.locator('#panel-conditions').getByText('빠진 조건이 없습니다.').waitFor();
      assert.equal(await phone.evaluate(() => document.documentElement.scrollWidth <= innerWidth), true);
      await phone.locator('#panel-conditions').scrollIntoViewIfNeeded();
      await picture('phone-conditions', phone);
    });
    assert.deepEqual(problems, []);
  } finally {
    await browser.close();
    server.removeAllListeners('exit');
    server.kill('SIGKILL');
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().then(() => console.log('조건 시험을 모두 통과했습니다.'), (error) => { console.error(error); process.exitCode = 1; });
