// 24 × 24 그림은 옆에 적힌 이름을 보충한다. 테마의 글자색을 그대로 쓰고 읽는 도구에서는 제외한다.
const STROKES = {
  fit: 'M8 3H3v5m13-5h5v5M3 16v5h5m8 0h5v-5M7 8h10v8H7z',
  cube: 'M12 2 3 7v10l9 5 9-5V7zM3 7l9 5 9-5M12 12v10',
  edges: 'M5 7v10m2 2h10m2-2V7M17 5H7m0 2 10 10M3 3h4v4H3zM17 3h4v4h-4zM3 17h4v4H3zM17 17h4v4h-4z',
  labels: 'M3 4h9l9 9-8 8-10-10zM7 8a1 1 0 1 0 2 0 1 1 0 1 0-2 0',
  look: 'M3 6h4m4 0h10M3 12h10m4 0h4M3 18h4m4 0h10M7 4h4v4H7zM13 10h4v4h-4zM7 16h4v4H7z',
  panel: 'M3 4h18v16H3zM9 4v16m4-11 3 3-3 3',
  focus: 'M4 9V4h5M15 4h5v5M20 15v5h-5M9 20H4v-5M4 4l5 5M20 4l-5 5M4 20l5-5M20 20l-5-5',
  restore: 'M3 4h18v16H3zM8 4v16M16 4v16',
  larger: 'M16 16l5 5M3 10a7 7 0 1 0 14 0 7 7 0 1 0-14 0M7 10h6m-3-3v6',
  smaller: 'M16 16l5 5M3 10a7 7 0 1 0 14 0 7 7 0 1 0-14 0M7 10h6',
  undo: 'M9 4 3 10l6 6M3 10h11a6 6 0 0 1 6 6v3',
  solid3d_static: 'M3 14v5m18-5v5M3 14q9 6 18 0M12 2v9m-4-4 4 4 4-4',
  solid3d_contact: 'M2 5h8v14H2zM14 5h8v14h-8zM5 9l3 3-3 3m14-6-3 3 3 3',
  heat3d_steady: 'M4 20c7-6-4-9 3-16m4 16c7-6-4-9 3-16m4 16c7-6-4-9 3-16',
  heat3d_transient: 'M3 12a9 9 0 1 0 18 0 9 9 0 1 0-18 0M12 6v6l4 2',
  solid3d_modal: 'M2 12h3c3-13 4-13 7 0s4 13 7 0h3',
  solid3d_harmonic: 'M2 18h20M3 15q5 0 7-5t4-5q2 0 3 5t4 5',
  solid3d_random: 'M2 12h3l2-5 3 12 3-16 2 12 3-7 2 4h2',
  flow3d: 'M2 5h20M2 19h20M4 12h15m-4-4 4 4-4 4',
};

// 앞·오른쪽·위는 같은 입방체에서 보는 면만 채운다.
const FACES = { front: 'M3 7l9 5v10l-9-5z', right: 'M12 12l9-5v10l-9 5z', top: 'M3 7l9-5 9 5-9 5z' };

export function icon(name) {
  const face = FACES[name];
  const svg = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  svg.setAttribute('viewBox', '0 0 24 24');
  svg.setAttribute('class', 'tool-icon');
  svg.setAttribute('aria-hidden', 'true');
  const path = document.createElementNS(svg.namespaceURI, 'path');
  path.setAttribute('d', face || name === 'corner' ? STROKES.cube : STROKES[name] ?? STROKES.panel);
  svg.append(path);
  if (face) {
    const side = document.createElementNS(svg.namespaceURI, 'path');
    side.setAttribute('d', face);
    side.setAttribute('fill', 'currentColor');
    svg.append(side);
  }
  return svg;
}
