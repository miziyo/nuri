// 3D 보기. 해석 화면과 CAD 화면이 함께 쓴다. WebGL2만 쓰고 다른 라이브러리는 없다.
// 형상은 조작 shape_mesh의 배열 그대로다. 면은 { shape: 형상의 차례, number: 면 번호 }로 가리킨다.

const VERTEX = `#version 300 es
precision highp float;
in vec3 place; in vec4 normal; in uint face; in vec3 travel; in float amount;
uniform vec3 right, up, back, target, middle, offset; uniform vec2 scale, shift, grow; uniform float reach, swell;
flat out uint faceNumber; out vec3 direction; out float level;
void main() {
  vec3 at = place + offset + travel * swell;
  vec3 seen = at - target;
  gl_Position = vec4((vec2(dot(right, seen), dot(up, seen)) * scale - shift) * grow, -dot(back, at - middle) / reach, 1.);
  faceNumber = face; direction = normal.xyz; level = amount;
}`;
const FRAGMENT = `#version 300 es
precision highp float; precision highp int; precision mediump sampler2D;
flat in uint faceNumber; in vec3 direction; in float level;
uniform vec3 right, up, back; uniform int mode; uniform uint firstId; uniform vec4 lineColor; uniform sampler2D faceColors, ramp; uniform float limit;
out vec4 color;
void main() {
  int cell = int(faceNumber);
  if (texelFetch(faceColors, ivec2(cell % 1024, cell / 1024), 0).a == 0.) discard; // 숨긴 면은 그리지도, 고르지도 않는다.
  if (mode == 1) { uint id = firstId + faceNumber; color = vec4(uvec4(id & 255u, (id >> 8) & 255u, (id >> 16) & 255u, 255u)) / 255.; return; }
  if (mode == 2) { color = lineColor; return; }
  // ramp의 마지막 칸은 한계를 넘은 값의 색이다. 점 사이를 이어서 생기는 1% 차이는 한계로 본다.
  // 값이 없는 점은 -1이다. 0인 점과 이은 값은 계산 오차로 0보다 조금 작을 수 있다.
  vec3 base = mode == 3 && level > -min(.5, .001 * limit) ? texelFetch(ramp, ivec2(level > limit * 1.01 ? 256 : int(clamp(level / limit, 0., 1.) * 255.), 0), 0).rgb : texelFetch(faceColors, ivec2(cell % 1024, cell / 1024), 0).rgb;
  vec3 facing = normalize(direction);
  float light = .62 + .30 * abs(dot(facing, normalize(back + .5 * up - .35 * right))) + .10 * max(dot(facing, up), 0.);
  color = vec4(base * (mode == 3 ? .75 + .25 * light : light), 1.); // 결과의 색은 색 막대와 같아 보이게 덜 어둡게 한다.
}`;

const ARROW_LENGTH = 60; // 화면을 보는 방향에 수직일 때의 길이 (px)
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const moved = (point, direction, amount) => point.map((value, axis) => value + direction[axis] * amount);
// 보는 자리의 [가로 각, 세로 각] (rad).
export const DIRECTIONS = { corner: [-0.9, 0.55], front: [-Math.PI / 2, 0], right: [0, 0], top: [-Math.PI / 2, Math.PI / 2], back: [Math.PI / 2, 0], left: [Math.PI, 0], bottom: [-Math.PI / 2, -Math.PI / 2] };
const RESULT_COLORS = ['--result-1', '--result-2', '--result-3', '--result-4', '--result-5']; // 0에서 한계까지
// 가로 각과 세로 각에서 보는 방향의 세 축을 구한다: 화면의 오른쪽, 위, 사용자 쪽.
export function axesOf([yaw, pitch]) {
  const cosYaw = Math.cos(yaw);
  const sinYaw = Math.sin(yaw);
  const cosPitch = Math.cos(pitch);
  const sinPitch = Math.sin(pitch);
  return {
    right: [-sinYaw, cosYaw, 0],
    up: [-sinPitch * cosYaw, -sinPitch * sinYaw, cosPitch],
    back: [cosPitch * cosYaw, cosPitch * sinYaw, sinPitch],
  };
}

function cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function unit(vector) {
  const length = Math.hypot(...vector);
  return vector.map((value) => value / length);
}

// 벡터 v를 길이 1인 축 k를 중심으로 각 θ만큼 돌린다 (Rodrigues 회전 식).
//   v cosθ + (k × v) sinθ + k (k·v)(1 − cosθ)
// 축에 나란한 성분은 그대로 있고, 축에 수직인 성분만 원을 그리며 돈다.
function rotated(vector, axis, angle) {
  const cosine = Math.cos(angle);
  const sine = Math.sin(angle);
  const sideways = cross(axis, vector);
  const alongAxis = dot(axis, vector);
  return vector.map((value, at) => {
    const turning = value * cosine + sideways[at] * sine;
    const kept = axis[at] * alongAxis * (1 - cosine);
    return turning + kept;
  });
}

const TURN_SPEED = 0.008; // rad/px
const FACE_ATTRIBUTES = [['place', 'positions'], ['normal', 'normals'], ['face', 'vertex_face'], ['travel', 'displacement'], ['amount', 'values']];
const ARRAY_TYPES = { float32: Float32Array, int8: Int8Array, uint32: Uint32Array };

// 이진 파일 하나를 이름마다의 배열로 나눈다.
export const readArrays = (arrays, buffer) => Object.fromEntries(arrays.map(({ name, type, offset, length }) => [name, new ARRAY_TYPES[type](buffer, offset, length)]));

// 면 번호마다 면을 담는 상자 [아래, 위] (m).
function faceBoxes({ origin_m: origin, faces }, { positions, vertex_face: owners }) {
  const boxes = Array.from({ length: faces.length + 1 }, () => [[Infinity, Infinity, Infinity], [-Infinity, -Infinity, -Infinity]]);
  owners.forEach((number, vertex) => {
    const [lower, upper] = boxes[number];
    for (let axis = 0; axis < 3; axis++) {
      const value = positions[3 * vertex + axis] + origin[axis];
      lower[axis] = Math.min(lower[axis], value);
      upper[axis] = Math.max(upper[axis], value);
    }
  });
  return boxes;
}

export class View3D {
  // events: pick(face 또는 null, 마우스 사건, 보기 안의 자리 [x, y]), hover(face 또는 null)
  constructor(container, events = {}) {
    this.container = container;
    this.events = events;
    this.meshes = [];
    this.result = null;
    this.hovered = null;
    this.faceColor = () => null;
    this.isHidden = () => false;
    this.shown = { edges: true, axes: true };
    this.labels = [];
    this.overlays = []; // 그릴 때마다 부르는 함수. 3D 위에 겹쳐 그리는 것이 쓴다.
    this.flat = null; // 스케치를 그리는 동안의 처리기 { press, drag, release, click, hover, draw }. 있으면 돌지 않는다.
    this.axesNow = axesOf(DIRECTIONS.corner);
    this.zoom = 1;
    this.fitSize = null;
    this.target = [0, 0, 0];
    this.middle = [0, 0, 0];
    this.reach = 1;
    this.canvas = document.createElement('canvas');
    this.canvas.tabIndex = 0;
    this.canvas.setAttribute('aria-label', '형상. 끌면 어느 방향으로든 돌고, 화살표 키로도 돈다. +와 -는 크기, 0은 맞추기다.');
    this.axes = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    this.axes.setAttribute('class', 'axes');
    this.axes.setAttribute('viewBox', '-36 -36 72 72');
    this.arrows = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
    this.arrows.setAttribute('class', 'arrows');
    container.append(this.canvas, this.arrows, this.axes);
    this.prepare();
    this.listen();
    this.sizes = new ResizeObserver(() => this.redraw());
    this.sizes.observe(container);
  }

  prepare() {
    const gl = this.gl = this.canvas.getContext('webgl2', { antialias: true, alpha: true, preserveDrawingBuffer: true });
    if (!gl) throw new Error('이 브라우저는 3D (WebGL2)를 그리지 못합니다.');
    const program = this.program = gl.createProgram();
    for (const [type, source] of [[gl.VERTEX_SHADER, VERTEX], [gl.FRAGMENT_SHADER, FRAGMENT]]) {
      const shader = gl.createShader(type);
      gl.shaderSource(shader, source);
      gl.compileShader(shader);
      gl.attachShader(program, shader);
    }
    gl.linkProgram(program);
    if (!gl.getProgramParameter(program, gl.LINK_STATUS) && !gl.isContextLost()) throw new Error(gl.getProgramInfoLog(program));
    this.uniforms = Object.fromEntries(['right', 'up', 'back', 'target', 'middle', 'offset', 'scale', 'shift', 'grow', 'reach', 'mode', 'firstId', 'lineColor', 'faceColors', 'swell', 'ramp', 'limit'].map((name) => [name, gl.getUniformLocation(program, name)]));
    // 면 고르기: 마우스 아래 한 점만 면 번호의 색으로 그려 읽는다.
    this.pickBuffer = gl.createFramebuffer();
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.pickBuffer);
    for (const [place, format] of [[gl.COLOR_ATTACHMENT0, gl.RGBA8], [gl.DEPTH_ATTACHMENT, gl.DEPTH_COMPONENT24]]) {
      const store = gl.createRenderbuffer();
      gl.bindRenderbuffer(gl.RENDERBUFFER, store);
      gl.renderbufferStorage(gl.RENDERBUFFER, format, 1, 1);
      gl.framebufferRenderbuffer(gl.FRAMEBUFFER, place, gl.RENDERBUFFER, store);
    }
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
  }

  // shapes: [{ mesh: shape_mesh의 형상 하나, buffer: data_file의 내용 }]. keepCamera이면 보던 자리를 지킨다.
  setShapes(shapes, keepCamera = false) {
    this.meshes.forEach((mesh) => this.drop(mesh));
    this.setResult(null);
    let firstId = 1;
    this.shapes = shapes.map(({ mesh }) => mesh);
    this.bound(this.shapes);
    this.meshes = shapes.map(({ mesh, buffer }, shape) => {
      const made = this.upload(readArrays(mesh.arrays, buffer), { shape, firstId, faceCount: mesh.faces.length, offset: mesh.origin_m });
      made.boxes = faceBoxes(mesh, readArrays(mesh.arrays, buffer));
      firstId += made.faceCount + 1;
      return made;
    });
    this.hovered = null;
    this.recolor();
    if (!keepCamera) this.fit();
    this.redraw();
  }

  // 형상 하나의 배열을 그래픽 메모리에 올린다.
  upload(arrays, made) {
    const gl = this.gl;
    Object.assign(made, { buffers: [], triangles: arrays.triangles.length, edges: arrays.edges.length, vertexArray: gl.createVertexArray() });
    const store = (kind, values) => {
      const stored = gl.createBuffer();
      gl.bindBuffer(kind, stored);
      gl.bufferData(kind, values, gl.STATIC_DRAW);
      made.buffers.push(stored);
      return stored;
    };
    gl.bindVertexArray(made.vertexArray);
    for (const [attribute, name] of FACE_ATTRIBUTES) {
      if (!arrays[name]) continue; // 결과가 없는 형상의 변위와 값은 0이다.
      const place = gl.getAttribLocation(this.program, attribute);
      store(gl.ARRAY_BUFFER, arrays[name]);
      gl.enableVertexAttribArray(place);
      if (name === 'vertex_face') gl.vertexAttribIPointer(place, 1, gl.UNSIGNED_INT, 0, 0);
      else if (name === 'normals') gl.vertexAttribPointer(place, 4, gl.BYTE, true, 0, 0);
      else gl.vertexAttribPointer(place, arrays[name].length / arrays.vertex_face.length, gl.FLOAT, false, 0, 0);
    }
    gl.bindVertexArray(null);
    made.triangleBuffer = store(gl.ELEMENT_ARRAY_BUFFER, arrays.triangles);
    made.edgeBuffer = store(gl.ELEMENT_ARRAY_BUFFER, arrays.edges);
    made.colors = gl.createTexture();
    made.colorCells = new Uint8Array(4 * 1024 * Math.ceil((made.faceCount + 1) / 1024));
    return made;
  }

  drop(mesh) {
    this.gl.deleteVertexArray(mesh.vertexArray);
    mesh.buffers.forEach((buffer) => this.gl.deleteBuffer(buffer));
    this.gl.deleteTexture(mesh.colors);
  }

  // 형상 대신 결과를 그린다. field: { arrays: 조작 result_field의 배열 (readArrays로 읽음), origin_m, values: 점마다의 값 (색 막대의 처음이 0), limit: 색 막대의 끝, swell: 변형을 키우는 배수 }.
  // null이면 형상으로 돌아간다. 한계를 넘는 값은 --result-over 색, 0보다 작은 값 (잰 값이 없음)은 면의 색이다.
  setResult(field) {
    if (this.result) this.drop(this.result.mesh);
    this.result = null;
    if (field) {
      const { arrays, origin_m: offset, values, limit, swell } = field;
      const travel = arrays.displacement ?? new Float32Array(arrays.positions.length); // 열전도에는 변위가 없다.
      let largest = 0, faceCount = 0;
      for (let at = 0; at < travel.length; at += 3) largest = Math.max(largest, Math.hypot(travel[at], travel[at + 1], travel[at + 2]));
      for (const number of arrays.vertex_face) faceCount = Math.max(faceCount, number);
      this.result = { mesh: this.upload({ ...arrays, displacement: travel, values }, { shape: 0, firstId: 1, faceCount, offset }), limit, swell, largest };
    }
    this.recolor(); // 잰 값이 없는 자리는 면의 색으로 그린다.
    this.redraw();
  }

  // 면 하나를 담는 상자 [아래, 위] (m).
  faceBox({ shape, number }) { return this.meshes.find((mesh) => mesh.shape === shape).boxes[number]; }

  setSwell(swell) {
    if (this.result) this.result.swell = swell;
    this.redraw();
  }

  bound(shapes) {
    const lower = [0, 1, 2].map((axis) => Math.min(...shapes.map((shape) => shape.lower_m[axis])));
    const upper = [0, 1, 2].map((axis) => Math.max(...shapes.map((shape) => shape.upper_m[axis])));
    if (shapes.length) this.setBox(lower, upper);
    else this.setBox([-1, -1, -1], [1, 1, 1]);
  }

  // 화면에 담을 자리 (m)
  setBox(lower, upper) {
    this.box = [lower, upper];
    this.middle = this.box[0].map((value, axis) => (value + this.box[1][axis]) / 2);
    this.reach = Math.hypot(...this.box[0].map((value, axis) => this.box[1][axis] - value)) / 2 * 1.02 || 1;
  }

  fit() {
    if (this.flat) return this.flat.fit();
    if (!this.box) return;
    this.measure();
    this.fitBox();
    this.redraw();
  }

  // 마지막으로 맞춘 창 크기(px)를 기억한다. 창만 바뀌면 보던 방향으로 다시 맞춘다.
  fitBox() {
    const { right, up } = this.axesNow;
    const spread = (direction) => direction.reduce((sum, value, axis) => sum + Math.abs(value) * (this.box[1][axis] - this.box[0][axis]), 0);
    this.zoom = 0.82 * Math.min(this.width / (spread(right) || 1), this.height / (spread(up) || 1));
    this.target = [...this.middle];
    this.fitSize = { width: this.width, height: this.height };
  }

  look(name) {
    if (this.flat) return this.flat.fit();
    this.axesNow = axesOf(DIRECTIONS[name]);
    this.fit();
  }

  show(settings) {
    Object.assign(this.shown, settings);
    this.redraw();
  }

  // colorOf(face): 면의 색을 CSS 이름 (--face 등)으로 돌려주는 함수. null이면 기본 색이다.
  colorFaces(colorOf) {
    this.faceColor = colorOf;
    this.recolor();
    this.redraw();
  }

  // isHidden(face)이 참인 면은 그리지 않고, 그 뒤의 면을 고를 수 있다.
  hideFaces(isHidden) {
    this.isHidden = isHidden;
    this.recolor();
    this.redraw();
  }

  // 색은 CSS 변수에서 읽는다. 그래서 화면의 색을 바꾸면 3D도 바뀐다.
  themeColor(name) {
    const value = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
    this.known ??= new Map();
    if (!this.known.has(value)) {
      const pen = document.createElement('canvas').getContext('2d', { willReadFrequently: true });
      pen.fillStyle = value;
      pen.fillRect(0, 0, 1, 1);
      this.known.set(value, [...pen.getImageData(0, 0, 1, 1).data]);
    }
    return this.known.get(value);
  }

  // 색 막대 256칸과, 한계를 넘은 값의 색 한 칸.
  colorRamp() {
    const gl = this.gl, stops = RESULT_COLORS.map((name) => this.themeColor(name)), cells = new Uint8Array(4 * 257);
    for (let at = 0; at < 256; at++) {
      const place = at / 255 * (stops.length - 1), below = Math.min(Math.floor(place), stops.length - 2);
      cells.set(stops[below].map((value, part) => value + (stops[below + 1][part] - value) * (place - below)), 4 * at);
    }
    cells.set(this.themeColor('--result-over'), 4 * 256);
    this.ramp ??= gl.createTexture();
    gl.bindTexture(gl.TEXTURE_2D, this.ramp);
    gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, 257, 1, 0, gl.RGBA, gl.UNSIGNED_BYTE, cells);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
    gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
  }

  recolor() {
    const gl = this.gl, colors = new Map();
    this.colorRamp();
    const read = (name) => colors.get(name) ?? colors.set(name, this.themeColor(name)).get(name);
    for (const mesh of this.result ? [...this.meshes, this.result.mesh] : this.meshes) {
      mesh.colorCells[3] = 255; // 면 번호가 없는 점 (0)도 그린다.
      for (let number = 1; number <= mesh.faceCount; number++) {
        const face = { shape: mesh.shape, number };
        const hovered = this.hovered && this.hovered.shape === face.shape && this.hovered.number === number;
        mesh.colorCells.set(read(this.faceColor(face) ?? (hovered ? '--face-hover' : '--face')), 4 * number);
        mesh.colorCells[4 * number + 3] = this.isHidden(face) ? 0 : 255;
      }
      gl.bindTexture(gl.TEXTURE_2D, mesh.colors);
      gl.texImage2D(gl.TEXTURE_2D, 0, gl.RGBA8, 1024, mesh.colorCells.length / 4096, 0, gl.RGBA, gl.UNSIGNED_BYTE, mesh.colorCells);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MIN_FILTER, gl.NEAREST);
      gl.texParameteri(gl.TEXTURE_2D, gl.TEXTURE_MAG_FILTER, gl.NEAREST);
    }
  }

  refreshTheme() {
    this.recolor();
    this.redraw();
  }

  // labels: [{ point: [x, y, z] (m), text, direction: 평면의 바깥 방향, arrow: 힘의 방향 (단위 벡터), color: CSS 이름 }]. 뒤의 셋은 있을 때만 적는다.
  // 뒤를 보는 평면의 이름표는 흐리게 보인다. 화살표는 미는 힘이면 바깥에서 면으로, 당기는 힘이면 면에서 바깥으로 그린다. text가 비면 화살표만 그린다. move (변위, m)가 있으면 변형과 함께 움직인다. isPin이면 점을 찍고 글은 그 위에 둔다.
  setLabels(labels) {
    this.labels.forEach((label) => [label.element, label.line].forEach((element) => element?.remove()));
    this.labels = labels.map((label) => {
      const element = document.createElement('div');
      element.className = label.isPin ? 'label pin' : 'label';
      element.textContent = label.text;
      this.container.append(element);
      let line;
      if (label.arrow) {
        line = document.createElementNS('http://www.w3.org/2000/svg', 'path');
        line.style.stroke = `var(${label.color})`;
        this.arrows.append(line);
      }
      return { ...label, element, line };
    });
    this.redraw();
  }

  redraw() {
    this.waiting ??= requestAnimationFrame(() => { this.waiting = undefined; this.draw(); });
  }

  camera(mode) {
    const gl = this.gl, u = this.uniforms, { right, up, back } = this.axesNow;
    gl.useProgram(this.program);
    gl.uniform3fv(u.right, right);
    gl.uniform3fv(u.up, up);
    gl.uniform3fv(u.back, back);
    // 큰 좌표에서도 떨리지 않게 가운데를 뺀 값만 보낸다.
    gl.uniform3fv(u.target, this.target.map((value, axis) => value - this.middle[axis]));
    gl.uniform3fv(u.middle, [0, 0, 0]);
    gl.uniform2f(u.scale, 2 * this.zoom / this.width, 2 * this.zoom / this.height);
    gl.uniform2f(u.shift, 0, 0);
    gl.uniform2f(u.grow, 1, 1);
    const { swell, limit, largest } = this.result ?? { swell: 0, limit: 1, largest: 0 };
    gl.uniform1f(u.reach, this.reach + Math.abs(swell) * largest);
    gl.uniform1f(u.swell, swell);
    gl.uniform1f(u.limit, limit);
    gl.uniform1i(u.ramp, 1);
    gl.activeTexture(gl.TEXTURE1);
    gl.bindTexture(gl.TEXTURE_2D, this.ramp);
    gl.activeTexture(gl.TEXTURE0);
    gl.uniform1i(u.mode, mode);
    gl.uniform1i(u.faceColors, 0);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
  }

  get drawn() { return this.result ? [this.result.mesh] : this.meshes; }

  measure() {
    const { width, height } = this.container.getBoundingClientRect();
    this.width = Math.max(width, 1);
    this.height = Math.max(height, 1);
  }

  draw() {
    const gl = this.gl, ratio = Math.min(devicePixelRatio || 1, 2);
    this.measure();
    if (!this.flat && this.fitSize && (this.fitSize.width !== this.width || this.fitSize.height !== this.height)) {
      this.fitBox();
    }
    const [across, down] = [Math.round(this.width * ratio), Math.round(this.height * ratio)];
    if (this.canvas.width !== across || this.canvas.height !== down) Object.assign(this.canvas, { width: across, height: down });
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    gl.viewport(0, 0, across, down);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    this.camera(this.result ? 3 : 0);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1, 2);
    this.drawn.forEach((mesh) => this.drawMesh(mesh, gl.TRIANGLES));
    gl.disable(gl.POLYGON_OFFSET_FILL);
    if (this.shown.edges) {
      gl.uniform1i(this.uniforms.mode, 2);
      gl.uniform4fv(this.uniforms.lineColor, this.themeColor('--edge').map((value) => value / 255));
      this.drawn.forEach((mesh) => this.drawMesh(mesh, gl.LINES));
    }
    this.placeLabels();
    this.drawAxes();
    this.flat?.draw();
    this.overlays.forEach((draw) => draw());
  }

  drawMesh(mesh, kind) {
    const gl = this.gl;
    gl.bindVertexArray(mesh.vertexArray);
    gl.uniform3fv(this.uniforms.offset, mesh.offset.map((value, axis) => value - this.middle[axis]));
    gl.uniform1ui(this.uniforms.firstId, mesh.firstId);
    gl.bindTexture(gl.TEXTURE_2D, mesh.colors);
    gl.bindBuffer(gl.ELEMENT_ARRAY_BUFFER, kind === gl.LINES ? mesh.edgeBuffer : mesh.triangleBuffer);
    gl.drawElements(kind, kind === gl.LINES ? mesh.edges : mesh.triangles, gl.UNSIGNED_INT, 0);
    gl.bindVertexArray(null);
  }

  // 점 (m)이 화면의 어디에 보이는지 (px).
  project(point) {
    const { right, up } = this.axesNow, seen = point.map((value, axis) => value - this.target[axis]);
    return [this.width / 2 + dot(right, seen) * this.zoom, this.height / 2 - dot(up, seen) * this.zoom];
  }

  // 화면의 한 점 (px)을 지나는 점 (m). 화면에 수직인 방향의 자리는 정해지지 않는다.
  placeAt(x, y) {
    const { right, up } = this.axesNow;
    return moved(moved(this.target, right, (x - this.width / 2) / this.zoom), up, (this.height / 2 - y) / this.zoom);
  }

  placeLabels() {
    const { right, up, back } = this.axesNow;
    for (const { point, element, direction, arrow, line, text, move, isPin } of this.labels) {
      const isBehind = Boolean(direction) && dot(direction, back) < 0;
      element.classList.toggle('behind', isBehind);
      let [x, y] = this.project(move ? point.map((value, axis) => value + move[axis] * (this.result?.swell ?? 0)) : point);
      const isOutside = x < 0 || y < 0 || x > this.width || y > this.height;
      element.hidden = isOutside || !text;
      if (line) {
        const [across, down] = [dot(right, arrow) * ARROW_LENGTH, -dot(up, arrow) * ARROW_LENGTH], length = Math.hypot(across, down) || 1;
        const pushes = Boolean(direction) && dot(direction, arrow) < 0;
        const tip = pushes ? [x, y] : [x + across, y + down], tail = pushes ? [x - across, y - down] : [x, y];
        const head = Math.min(9, length / 2), [ux, uy] = [across / length * head, down / length * head];
        line.setAttribute('d', `M${tail} L${tip} M${tip[0] - ux - uy / 2},${tip[1] - uy + ux / 2} L${tip} L${tip[0] - ux + uy / 2},${tip[1] - uy - ux / 2}`);
        line.classList.toggle('behind', isBehind);
        line.style.display = isOutside ? 'none' : '';
        const far = pushes ? tail : tip, beyond = pushes ? -14 : 14;
        [x, y] = [far[0] + across / length * beyond, far[1] + down / length * beyond];
      }
      element.style.transform = `translate(${x}px, ${y}px) translate(-50%, ${isPin ? 'calc(-100% - 9px)' : '-50%'})`;
    }
  }

  drawAxes() {
    this.axes.style.display = this.shown.axes ? '' : 'none';
    const { right, up } = this.axesNow;
    this.axes.replaceChildren(...['x', 'y', 'z'].flatMap((name, axis) => {
      const [x, y] = [right[axis] * 24, -up[axis] * 24], color = ['#c0392b', '#2e8b57', '#2f6fd0'][axis];
      const add = (tag, settings, text = '') => {
        const element = document.createElementNS('http://www.w3.org/2000/svg', tag);
        Object.entries(settings).forEach(([key, value]) => element.setAttribute(key, value));
        element.textContent = text;
        return element;
      };
      return [add('line', { x1: 0, y1: 0, x2: x, y2: y, stroke: color, 'stroke-width': 2 }),
        add('text', { x: x * 1.3, y: y * 1.3 + 4, fill: color, 'text-anchor': 'middle' }, name)];
    }));
  }

  // 화면의 한 점 (px, 보기의 왼쪽 위에서)에 보이는 면.
  faceAt(x, y) {
    const gl = this.gl;
    this.measure();
    gl.bindFramebuffer(gl.FRAMEBUFFER, this.pickBuffer);
    gl.viewport(0, 0, 1, 1);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    this.camera(1);
    gl.uniform2f(this.uniforms.shift, 2 * x / this.width - 1, 1 - 2 * y / this.height);
    gl.uniform2f(this.uniforms.grow, this.width, this.height);
    this.drawn.forEach((mesh) => this.drawMesh(mesh, gl.TRIANGLES));
    const pixel = new Uint8Array(4);
    gl.readPixels(0, 0, 1, 1, gl.RGBA, gl.UNSIGNED_BYTE, pixel);
    gl.bindFramebuffer(gl.FRAMEBUFFER, null);
    const id = pixel[0] + 256 * pixel[1] + 65536 * pixel[2];
    const mesh = id ? this.drawn.findLast((candidate) => id >= candidate.firstId) : null;
    return mesh && id > mesh.firstId ? { shape: mesh.shape, number: id - mesh.firstId } : null;
  }

  setHover(face) {
    if (face?.shape === this.hovered?.shape && face?.number === this.hovered?.number) return;
    this.hovered = face;
    this.recolor();
    this.redraw();
    this.events.hover?.(face);
  }

  // 화면의 축으로 돌린다. 부품의 앞쪽이 끄는 쪽으로 따라온다. 위아래의 끝이 없어서 어느 방향으로든 계속 돈다.
  turn(across, down) {
    if (this.flat) return this.slide(across, down);
    const distance = Math.hypot(across, down);
    if (distance === 0) return;
    const { right, up } = this.axesNow;
    // 부품은 끄는 방향에 수직인 화면 안의 축으로 돈다.
    // 옆으로 끌면 화면의 위 방향, 아래로 끌면 화면의 오른쪽 방향이 축이다.
    const axis = unit([
      right[0] * down + up[0] * across,
      right[1] * down + up[1] * across,
      right[2] * down + up[2] * across,
    ]);
    // 부품은 그대로 두고 보는 축을 반대쪽으로 돌린다. 화면에는 부품이 도는 것으로 보인다.
    this.turnAxes(axis, -distance * TURN_SPEED);
  }

  // 부품을 화면 안에서 시계 방향으로 angle (rad)만큼 돌린다. 축은 사용자 쪽 방향이다.
  roll(angle) {
    if (this.flat) return;
    this.turnAxes(this.axesNow.back, angle);
  }

  // 보는 세 축을 axis를 중심으로 angle (rad)만큼 돌린다.
  turnAxes(axis, angle) {
    const turnedRight = rotated(this.axesNow.right, axis, angle);
    const turnedUp = rotated(this.axesNow.up, axis, angle);
    // 반올림 오차가 쌓이면 세 축이 비뚤어진다. 외적으로 다시 서로 수직이고 길이가 1인 축을 만든다.
    const back = unit(cross(turnedRight, turnedUp));
    const right = unit(cross(turnedUp, back));
    const up = cross(back, right);
    this.axesNow = { right, up, back };
    this.redraw();
  }

  slide(across, down) {
    // 확대·축소도 이곳을 거친다. 직접 고른 자리는 다음 맞추기까지 유지한다.
    if (!this.flat) this.fitSize = null;
    const { right, up } = this.axesNow;
    this.target = moved(moved(this.target, right, -across / this.zoom), up, down / this.zoom);
    this.redraw();
  }

  // (x, y)에 보이는 점을 그 자리에 두고 크기를 바꾼다.
  zoomAt(factor, x, y) {
    const limited = Math.min(1e4, Math.max(0.05, this.zoom * factor * this.reach / 200)) * 200 / this.reach / this.zoom;
    this.slide(x - this.width / 2, y - this.height / 2);
    this.zoom *= limited;
    this.slide(this.width / 2 - x, this.height / 2 - y);
  }

  listen() {
    const canvas = this.canvas, pointers = new Map();
    let travelled = 0, hoverWaiting = false, grabbed = null; // grabbed: 스케치의 점을 끌고 있는 손가락
    const at = (event) => { const box = canvas.getBoundingClientRect(); return [event.clientX - box.left, event.clientY - box.top]; };
    canvas.addEventListener('contextmenu', (event) => event.preventDefault());
    canvas.addEventListener('pointerdown', (event) => {
      event.preventDefault(); // 브라우저의 글 고르기, 끌어 놓기, 가운데 단추 스크롤이 돌리기를 가로채지 않게 한다.
      canvas.focus({ preventScroll: true });
      canvas.setPointerCapture(event.pointerId);
      if (!pointers.size) travelled = 0;
      pointers.set(event.pointerId, at(event));
      this.setHover(null);
      if (grabbed !== null) { // 두 번째 손가락은 크기를 바꾼다.
        this.flat?.release();
        grabbed = null;
      } else if (pointers.size === 1 && event.button === 0 && this.flat?.press(at(event), event)) grabbed = event.pointerId;
    });
    canvas.addEventListener('pointermove', (event) => {
      const now = at(event), before = pointers.get(event.pointerId);
      if (!before) {
        if (event.pointerType === 'mouse' && !hoverWaiting) {
          hoverWaiting = true;
          requestAnimationFrame(() => {
            hoverWaiting = false;
            if (pointers.size) return;
            if (this.flat) this.flat.hover(now);
            else this.setHover(this.faceAt(...now));
          });
        }
        return;
      }
      const [across, down] = [now[0] - before[0], now[1] - before[1]];
      travelled += Math.abs(across) + Math.abs(down);
      if (pointers.size === 2) {
        const other = [...pointers].find(([id]) => id !== event.pointerId)[1];
        const apart = (point) => Math.hypot(point[0] - other[0], point[1] - other[1]) || 1;
        const tilt = (point) => Math.atan2(point[1] - other[1], point[0] - other[0]);
        this.slide(across / 2, down / 2);
        this.roll(tilt(now) - tilt(before));
        this.zoomAt(apart(now) / apart(before), (now[0] + other[0]) / 2, (now[1] + other[1]) / 2);
      } else if (grabbed === event.pointerId) {
        if (travelled > 4) this.flat?.drag(now, event);
      } else if (pointers.size === 1 && travelled > 4) {
        if (event.buttons & 2 || event.shiftKey) this.slide(across, down);
        else if (event.altKey || event.ctrlKey) this.roll(across * TURN_SPEED);
        else this.turn(across, down);
      }
      pointers.set(event.pointerId, now);
    });
    const release = (event) => {
      const alone = pointers.size === 1 && pointers.delete(event.pointerId);
      pointers.delete(event.pointerId);
      const isClick = alone && travelled <= 4 && event.type === 'pointerup' && event.button === 0;
      if (grabbed === event.pointerId) {
        grabbed = null;
        this.flat?.release(at(event));
      }
      if (isClick && this.flat) this.flat.click(at(event), event);
      else if (isClick) this.events.pick?.(this.faceAt(...at(event)), event, at(event));
    };
    canvas.addEventListener('pointerup', release);
    canvas.addEventListener('pointercancel', release);
    canvas.addEventListener('pointerleave', () => {
      if (pointers.size) return;
      this.setHover(null);
      this.flat?.hover(null);
    });
    canvas.addEventListener('wheel', (event) => {
      event.preventDefault();
      this.zoomAt(Math.exp(-Math.sign(event.deltaY) * Math.min(Math.abs(event.deltaY), 100) * 0.0018), ...at(event));
    }, { passive: false });
    canvas.addEventListener('keydown', (event) => {
      const turns = { ArrowLeft: [-12, 0], ArrowRight: [12, 0], ArrowUp: [0, -12], ArrowDown: [0, 12] }[event.key];
      if (turns) event.shiftKey ? this.slide(...turns) : this.turn(...turns);
      else if (event.key === '+' || event.key === '=') this.zoomAt(1.2, this.width / 2, this.height / 2);
      else if (event.key === '-') this.zoomAt(1 / 1.2, this.width / 2, this.height / 2);
      else if (event.key === '0') this.fit();
      else return;
      event.preventDefault();
    });
    canvas.addEventListener('mousedown', (event) => event.preventDefault());
    canvas.addEventListener('webglcontextlost', (event) => event.preventDefault());
    canvas.addEventListener('webglcontextrestored', () => { this.meshes = []; this.result = null; this.ramp = undefined; this.prepare(); this.events.restored?.(); });
  }
}
