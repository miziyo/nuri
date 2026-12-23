// 돌기와 구멍이 있는 보로 작은 특징을 지우고 풀기, 목록 보기, 하나씩 되살리고 다시 풀기를 화면에서 눌러 본다.
// 사용: node packages/NuriScreen/test/browser/features_check.js [화면 사진을 둘 폴더]. 풀이가 세 번이라 1~2분 걸린다.

const { spawn } = require('node:child_process');
const fs = require('node:fs');
const os = require('node:os');
const path = require('node:path');
const assert = require('node:assert/strict');
const { chromium } = require('playwright');

const root = path.resolve(__dirname, '../../../..');
const pictures = process.argv[2];
const project = fs.mkdtempSync(path.join(os.tmpdir(), 'nuri-features-'));
const casePath = 'cases/보 휘기.toml';

async function main() {
  fs.copyFileSync(path.join(root, 'examples/step/beam_tabs.step'), path.join(project, 'beam.step'));
  const server = spawn('julia', ['--startup-file=no', `--project=${root}`, path.join(root, 'bin/nuri.jl'), 'gui', project, '--port', '8755', '--no-browser'], { stdio: ['ignore', 'pipe', 'inherit'] });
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
    const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
    listen(page);
    await page.goto(address);
    await page.waitForFunction(() => window.nuri?.look);
    const conditions = page.locator('#panel-conditions'), results = page.locator('#panel-results'), notice = page.locator('#notice');
    const operation = (name, input) => page.evaluate(async ([name, input]) => { const reply = await fetch(`/api/${name}`, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(input) }); return reply.json(); }, [name, input]);
    const read = async () => (await operation('case_read', { path: casePath })).data;
    const written = async (test) => { for (let turn = 0; turn < 100; turn++) { if (test(await read())) return; await page.waitForTimeout(50); } assert.fail(`${test}: ${JSON.stringify(await read())}`); };
    const select = (test) => page.evaluate((source) => window.nuri.select(window.nuri.shape.shapes[0].faces.filter(new Function('face', `return ${source}`)).map((face) => ({ shape: 0, number: face.number }))), test);
    const picture = (name, from = page) => pictures && from.screenshot({ path: path.join(pictures, `${name}.png`) });
    const add = conditions.getByRole('button', { name: '열 조건 더하기' });

    const run = async () => {
      const { runs: before } = await operation('run_list', { path: casePath });
      await results.getByRole('button', { name: /풀기$/ }).first().click();
      for (let turn = 0; turn < 600; turn++) {
        const { runs } = await operation('run_list', { path: casePath });
        if (runs.length > before.length && ['done', 'failed', 'stopped'].includes(runs[0].state)) {
          assert.equal(runs[0].state, 'done');
          return operation('result_read', { run_id: runs[0].run_id });
        }
        await page.waitForTimeout(400);
      }
      assert.fail('풀이가 끝나지 않았습니다');
    };
    const displacement = (result) => result.quantities.find((entry) => entry.name === 'max_displacement').value;
    const states = (result) => result.features.map((feature) => feature.state);
    const mode = conditions.getByLabel('작은 특징 지우기');
    const row = (name) => results.locator('.card.feature', { hasText: name });

    await step('보에 고정과 하중을 정한다', async () => {
      await page.click('[data-path="beam.step"]');
      await conditions.getByLabel('해석의 이름').fill('보 휘기');
      await conditions.getByRole('button', { name: '구조 해석 만들기' }).click();
      await conditions.getByLabel('재질', { exact: true }).selectOption('S355');
      await written((data) => data.material?.name === 'S355');
      await select('face.normal && face.normal[0] < -0.9 && face.center_m[0] < 1e-6');
      await conditions.getByRole('button', { name: /고정하기/ }).click();
      await written((data) => data.fixed?.length === 1);
      const { revision } = await operation('case_read', { path: casePath });
      await operation('case_edit', { path: casePath, revision, author: 'test', edits: [{ set: 'mesh.element_size', value: 0.01 }] });
      // 화면이 바깥에서 고친 것을 읽은 뒤에 누른다. 그 전에 누르면 화면이 겹친 고치기를 거절한다.
      await page.waitForFunction(() => window.nuri.case.data.mesh?.element_size === 0.01);
    });
    await step('볼 값을 정할 수 없으면 켜지 않고 알린다', async () => {
      await page.evaluate(() => window.nuri.select([]));
      await mode.selectOption('auto');
      await notice.getByText('변위를 볼 면을 먼저 고르십시오').waitFor();
      assert.equal(await mode.inputValue(), 'off');
      assert.equal((await read()).defeaturing, undefined);
    });
    let whole, removed;
    await step('지우지 않고 푼다', async () => {
      await select('face.normal && face.normal[0] > 0.9 && face.center_m[0] > 0.199');
      await conditions.getByLabel('하중의 종류').selectOption('force');
      await conditions.getByLabel('하중의 크기').fill('1000');
      await conditions.getByRole('button', { name: '하중 더하기' }).click();
      await written((data) => data.load?.length === 1);
      const { revision } = await operation('case_read', { path: casePath });
      await operation('case_edit', { path: casePath, revision, author: 'test', edits: [{ set: 'load[1].force', value: [0, 0, -1000] }] });
      await page.waitForFunction(() => window.nuri.case.data.load[0].force[2] === -1000);
      whole = await run();
      assert.deepEqual(whole.features, []);
    });
    await step('지우고 풀면 지운 것의 목록이 나온다', async () => {
      await mode.selectOption('auto');
      await written((data) => data.defeaturing?.mode === 'auto' && data.goal?.type === 'displacement');
      await picture('features-settings');
      removed = await run();
      assert.deepEqual(states(removed), ['removed', 'removed', 'removed']);
      const change = Math.abs(displacement(removed) / displacement(whole) - 1);
      console.log('  변위가 바뀐 비율:', change.toExponential(2), '/ 추정:', removed.features.map((feature) => feature.change.toExponential(2)).join(', '));
      assert.ok(change > 0 && change < 0.01);
      await results.getByRole('heading', { name: '작은 특징 3개' }).waitFor();
      assert.equal(await results.getByText('지우고 풀었음').count(), 3);
      const hole = page.locator('.view .label:visible', { hasText: '지운 구멍이나 홈 3' }), look = row('구멍이나 홈').getByRole('button', { name: /3D에 표시/ });
      await hole.waitFor();
      await look.click();
      await hole.waitFor({ state: 'detached' });
      await look.click();
      await hole.waitFor();
      await picture('features-list');
    });
    await step('하나를 되살리고, 취소하고, 다시 되살린다', async () => {
      await row('돌기 1').getByRole('button', { name: '돌기 1 되살리기', exact: true }).click();
      await written((data) => data.protect?.length === 1 && data.protect[0].name === '되살린 특징 1');
      await row('돌기 1').getByText('다시 풀면 들어갑니다').waitFor();
      await results.getByRole('button', { name: '돌기 1 되살리기 취소' }).click();
      await written((data) => !data.protect?.length);
      await results.getByRole('button', { name: '돌기 1 되살리기', exact: true }).click();
      await written((data) => data.protect?.length === 1);
      await conditions.getByRole('button', { name: '되살린 특징 1 빼기' }).waitFor();
      await picture('features-restored');
    });
    await step('모두 되살리고 풀면 지우지 않은 답과 같다', async () => {
      await results.getByRole('button', { name: '지운 2개 모두 되살리기' }).click();
      await written((data) => data.protect?.length === 3);
      const restored = await run();
      assert.deepEqual(states(restored), ['kept', 'kept', 'kept']);
      assert.equal(displacement(restored), displacement(whole));
      await results.getByText('되살려서 풀었음').first().waitFor();
      assert.equal(await results.getByText('되살려서 풀었음').count(), 3);
      await picture('features-kept');
    });
    await step('끄면 화면이 적은 설정을 지운다', async () => {
      await mode.selectOption('off');
      await written((data) => data.defeaturing === undefined && data.goal === undefined);
    });
    assert.deepEqual(problems, []);
    console.log('작은 특징 시험을 모두 통과했습니다.');
  } catch (error) {
    if (problems.length) console.error(problems);
    if (pictures) await browser.contexts()[0]?.pages()[0]?.screenshot({ path: path.join(pictures, 'features-failed.png') });
    throw error;
  } finally {
    await browser.close();
    server.kill();
    fs.rmSync(project, { recursive: true, force: true });
  }
}

main().catch((error) => { console.error(error); process.exit(1); });
