// 패널 "고른 면": 고른 면의 값과, 케이스 파일에 적을 글을 보인다.

import { facts, make, short } from '../dom.js';
import { areaText, directionText, kindText, pointText } from '../face_text.js';

export function show(body, app) {
  const content = make('div', { className: 'group' });
  const adds = make('input', { type: 'checkbox', id: 'adds-faces', onchange: () => { app.addsFaces = adds.checked; } });
  body.append(make('div', { className: 'row' }, adds, make('label', { htmlFor: 'adds-faces' }, '여러 면 고르기 (또는 Shift)')), content);

  function draw() {
    if (!app.selected.length) {
      content.replaceChildren(make('p', { className: 'weak' }, app.shape ? '3D나 면 목록에서 면을 누르십시오.' : '먼저 부품을 여십시오.'));
      return;
    }
    const faces = app.selected.map((place) => app.face(place));
    const parts = [];
    if (faces.length === 1) {
      const [face] = faces;
      parts.push(facts([['면', face.name ? `${face.number} ${face.name}` : String(face.number)], ['종류', kindText(face)], ['넓이', areaText(face)], ['가운데', pointText(face.center_m)],
        ...(face.normal ? [['바깥 방향', directionText(face.normal)]] : []), ...(face.axis ? [['축', directionText(face.axis)]] : []), ...(face.solid ? [['입체', face.solid]] : [])]));
    } else {
      parts.push(facts([['고른 면', `${faces.length}개`], ['넓이의 합', `${short(faces.reduce((sum, face) => sum + face.area_m2, 0) * 1e6)} mm²`]]));
    }
    // 부품이 여럿이면 면 번호가 부품마다 따로다. 부품마다 한 줄씩 쓴다.
    const lines = [...new Set(app.selected.map((place) => place.shape))].map((shape) => {
      const labels = app.selected.filter((place) => place.shape === shape).map((place) => app.faceLabel(place));
      return { name: app.shape.shapes.length > 1 ? app.shape.shapes[shape].name.replace(/^part /, '') : '', text: `faces = [${labels.join(', ')}]` };
    });
    for (const { name, text } of lines) {
      const copy = make('button', { type: 'button', textContent: '복사', onclick: async () => {
        await navigator.clipboard.writeText(text).then(() => { copy.textContent = '복사됨'; }, () => app.notice(text));
        setTimeout(() => { copy.textContent = '복사'; }, 1500);
      } });
      parts.push(make('div', { className: 'row' }, make('code', { className: 'grow' }, [name, text].filter(Boolean).join(': ')), copy));
    }
    parts.push(make('div', { className: 'row' }, make('button', { type: 'button', textContent: '고르기 지우기', onclick: () => app.select([]) })));
    content.replaceChildren(...parts);
  }

  app.on('shape', draw);
  app.on('selection', draw);
  draw();
}
