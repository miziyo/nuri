// 블록의 크기와 단자의 자리. 단자는 모두 격자점에 놓인다. 단위는 그림의 px다.
// 왼쪽: 포트의 앞 절반과 신호 입력. 오른쪽: 나머지 포트와 신호 출력. 그 뒤에 블록을 돌린다.

export const GRID = 20;
const HALF_WIDTH = 40;

// 단자 count개의 세로 자리. 짝수면 가운데를 비워 위아래가 대칭이다.
function spread(count) {
  const half = Math.floor(count / 2), rows = [];
  for (let row = -half; row <= half; row++) if (row !== 0 || count % 2 === 1) rows.push(row * GRID);
  return rows;
}

const turned = ([x, y], turn) => ({ 0: [x, y], 90: [-y, x], 180: [-x, -y], 270: [y, -x] })[turn];

// { halfWidth, halfHeight, terminals: [{ side, index, name, domain, unit, x, y, out: [방향], }] }. x, y는 블록의 가운데에서 잰다.
export function shapeOf(block, turn = 0) {
  const named = (side) => block[`${side}s`].map((terminal, index) => ({ ...terminal, side, index: index + 1, domain: side === 'port' ? terminal.domain : 'signal' }));
  const ports = named('port'), split = Math.ceil(ports.length / 2);
  const left = [...ports.slice(0, split), ...named('input')], right = [...ports.slice(split), ...named('output')];
  const half = Math.max(0, ...spread(left.length), ...spread(right.length)) + GRID;
  const place = (list, sign) => spread(list.length).map((y, index) => {
    const [px, py] = turned([sign * HALF_WIDTH, y], turn), [dx, dy] = turned([sign, 0], turn);
    return { ...list[index], x: px, y: py, out: [dx, dy] };
  });
  const isUpright = turn % 180 !== 0;
  return { halfWidth: isUpright ? half : HALF_WIDTH, halfHeight: isUpright ? HALF_WIDTH : half, terminals: [...place(left, -1), ...place(right, 1)] };
}
