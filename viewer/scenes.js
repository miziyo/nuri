// Nuri 결과 뷰어의 3D 장면. 이미 계산된 1D 결과로 단순한 기구 모형을 움직인다.
// 기준해는 진한 색, Simscape는 반투명 주황색으로 겹쳐 그린다. 두 모형이 어긋나 보이면 결과가 다르다.

import * as THREE from "./vendor/three-lite.min.js";

const COLORS = { reference: 0x2563eb, simscape: 0xea580c, data: 0x16a34a };

// ---------- 공통 ----------

function lookup(xs, ys, x) {
  let low = 0;
  let high = xs.length - 1;
  if (x <= xs[low]) return ys[low];
  if (x >= xs[high]) return ys[high];
  while (high - low > 1) {
    const middle = (low + high) >> 1;
    if (xs[middle] <= x) low = middle;
    else high = middle;
  }
  const weight = (x - xs[low]) / (xs[high] - xs[low]);
  return ys[low] + weight * (ys[high] - ys[low]);
}

function column(table, name) {
  const index = table.columns.indexOf(name);
  if (index < 0) throw new Error(`열 ${name}이 없습니다 (${table.path})`);
  return table.data[index];
}

function material(source, opacity = 1) {
  const transparent = source === "simscape";
  return new THREE.MeshStandardMaterial({
    color: COLORS[source],
    metalness: 0.1,
    roughness: 0.6,
    transparent,
    opacity: transparent ? 0.45 * opacity : opacity,
    depthWrite: !transparent,
  });
}

const GREY = new THREE.MeshStandardMaterial({ color: 0x98a2b3, roughness: 0.8 });

function box(width, height, depth, mat) {
  return new THREE.Mesh(new THREE.BoxGeometry(width, height, depth), mat);
}

// a에서 b로 가는 막대 (XY 평면)를 놓는다.
function placeBar(mesh, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  mesh.position.set((ax + bx) / 2, (ay + by) / 2, mesh.position.z);
  mesh.scale.x = Math.hypot(dx, dy);
  mesh.rotation.z = Math.atan2(dy, dx);
}

// 길이 1의 막대 (x 방향). placeBar가 길이와 방향을 맞춘다.
function bar(thickness, mat) {
  return box(1, thickness, thickness, mat);
}

// y 방향 지그재그 스프링 선. update(bottom, top)로 양 끝을 옮긴다.
function spring(x, z, color) {
  const turns = 10;
  const points = new Float32Array((turns * 2 + 2) * 3);
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.Float32BufferAttribute(points, 3));
  const line = new THREE.Line(geometry, new THREE.LineBasicMaterial({ color }));
  line.update = (bottom, top, halfWidth = 0.015) => {
    const position = geometry.attributes.position;
    const count = turns * 2 + 2;
    for (let i = 0; i < count; i++) {
      const fraction = i / (count - 1);
      const offset = i === 0 || i === count - 1 ? 0 : (i % 2 === 0 ? halfWidth : -halfWidth);
      position.setXYZ(i, x + offset, bottom + fraction * (top - bottom), z);
    }
    position.needsUpdate = true;
    geometry.computeBoundingSphere();
  };
  return line;
}

// ---------- Slider-Crank (SC1, SC2) ----------
// 매개변수는 benchmarks/slider_crank_fixtures.jl과 같다: r = 0.1 m, L = 0.25 m, θ0 = π/2.
// 크랭크 각 θ = θ0 + angle (센서는 시작 각에서 0). 슬라이더 위치 X = X(θ0) + x,
// X(θ) = r cosθ + √(L² − r² sin²θ)이다 (NuriNetwork SliderCrank의 ratio = dX/dθ).

function sliderCrank(scene, tables) {
  const r = 0.1;
  const L = 0.25;
  const theta0 = Math.PI / 2;
  const x0 = r * Math.cos(theta0) + Math.sqrt(L * L - r * r * Math.sin(theta0) ** 2);
  const rail = box(0.55, 0.008, 0.04, GREY);
  rail.position.set(0.17, -0.025, -0.03);
  scene.add(rail);
  const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.06, 24), GREY);
  hub.rotation.x = Math.PI / 2;
  hub.position.z = -0.03;
  scene.add(hub);
  const updaters = tables.map((table, layer) => {
    const t = column(table, "t_s");
    const angle = column(table, "angle");
    const x = column(table, "x");
    const z = layer * 0.02;
    const mat = material(table.source);
    const crank = bar(0.018, mat);
    const rod = bar(0.012, mat);
    const slider = box(0.06, 0.04, 0.04, mat);
    for (const part of [crank, rod, slider]) {
      part.position.z = z;
      scene.add(part);
    }
    return (time) => {
      const theta = theta0 + lookup(t, angle, time);
      const pinX = r * Math.cos(theta);
      const pinY = r * Math.sin(theta);
      const sliderX = x0 + lookup(t, x, time);
      placeBar(crank, 0, 0, pinX, pinY);
      placeBar(rod, pinX, pinY, sliderX, 0);
      slider.position.set(sliderX, 0, z);
    };
  });
  return {
    duration: maxTime(tables),
    center: new THREE.Vector3(0.12, 0, 0),
    distance: 0.75,
    note: "크랭크 r = 0.1 m, 연결봉 L = 0.25 m. 각도와 슬라이더 위치는 CSV의 angle, x 열이다.",
    update: (time) => updaters.forEach((update) => update(time)),
  };
}

// ---------- Cam and Follower (C1, C2) ----------
// C1: L(θ) = 0.25 + 0.1 sinθ, θ(t) = θ0 + b t + A/(2πν)·(cos φ − cos(2πνt + φ)) (축 각속도 입력의 적분).
// C2: L(θ) ≈ 0.1 + 0.03 cosθ + 0.01 sin2θ (표 점의 원래 식), θ는 CSV의 theta1 열.
// 종동절 끝은 CSV의 x1 (절대 위치)이다. 캠 윤곽은 모양을 보이기 위한 것이고 운동은 CSV 값이다.

const CAM_INPUTS = {
  C1: { amplitude: 2.0, bias: 3.0, frequency: 0.5, phase: 0.0, theta0: 0.0, profile: (q) => 0.25 + 0.1 * Math.sin(q) },
  C2: { theta0: 0.4, profile: (q) => 0.1 + 0.03 * Math.cos(q) + 0.01 * Math.sin(2 * q) },
};

function camShape(profile) {
  const shape = new THREE.Shape();
  const count = 120;
  for (let i = 0; i <= count; i++) {
    const q = (2 * Math.PI * i) / count;
    const radius = profile(q);
    const px = radius * Math.cos(q);
    const py = radius * Math.sin(q);
    if (i === 0) shape.moveTo(px, py);
    else shape.lineTo(px, py);
  }
  return shape;
}

function camFollower(scene, tables, caseName) {
  const model = caseName.endsWith("C2") ? "C2" : "C1";
  const input = CAM_INPUTS[model];
  const geometry = new THREE.ExtrudeGeometry(camShape(input.profile), { depth: 0.03, bevelEnabled: false });
  geometry.translate(0, 0, -0.015);
  let top = 0;
  for (const table of tables) {
    for (const value of column(table, "x1")) top = Math.max(top, value);
  }
  top += 0.15;
  const ceiling = box(0.16, 0.01, 0.06, GREY);
  ceiling.position.set(0, top, 0);
  scene.add(ceiling);
  const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.008, 0.008, 0.08, 16), GREY);
  shaft.rotation.x = Math.PI / 2;
  scene.add(shaft);
  const updaters = tables.map((table, layer) => {
    const t = column(table, "t_s");
    const tip = column(table, "x1");
    const hasMass = table.columns.includes("x2");
    const mass = hasMass ? column(table, "x2") : null;
    const hasAngle = table.columns.includes("theta1");
    const angleColumn = hasAngle ? column(table, "theta1") : null;
    const z = layer * 0.035;
    const mat = material(table.source);
    const cam = new THREE.Mesh(geometry, mat);
    cam.position.z = z;
    scene.add(cam);
    const rod = box(0.012, 1, 0.012, mat);
    rod.position.z = z;
    scene.add(rod);
    const block = hasMass ? box(0.06, 0.03, 0.04, mat) : null;
    if (block) scene.add(block);
    const coil = spring(0, z, COLORS[table.source]);
    scene.add(coil);
    return (time) => {
      let theta;
      if (hasAngle) {
        theta = lookup(t, angleColumn, time);
      } else {
        const omega = 2 * Math.PI * input.frequency;
        theta = input.theta0 + input.bias * time + (input.amplitude / omega) * (Math.cos(input.phase) - Math.cos(omega * time + input.phase));
      }
      // 윤곽의 각 θ 점이 위 (+y)를 향하게 돌린다.
      cam.rotation.z = Math.PI / 2 - theta;
      const tipY = lookup(t, tip, time);
      const rodTop = hasMass ? lookup(t, mass, time) : tipY + 0.06;
      rod.position.set(0, (tipY + rodTop) / 2, z);
      rod.scale.y = Math.max(1e-3, rodTop - tipY);
      if (block) block.position.set(0, rodTop + 0.015, z);
      coil.update(rodTop + (hasMass ? 0.03 : 0), top - 0.005);
    };
  });
  return {
    duration: maxTime(tables),
    center: new THREE.Vector3(0, (top - 0.35) / 2, 0),
    distance: (top + 0.35) * 2.2,
    note:
      model === "C1"
        ? "캠 L(θ) = 0.25 + 0.1 sinθ. 종동절 끝 = x1, 질량 = x2. 캠 각은 입력 각속도를 적분한 값이다."
        : "캠 표 L(θ) ≈ 0.1 + 0.03 cosθ + 0.01 sin2θ. 종동절 끝 = x1, 캠 각 = theta1.",
    update: (time) => updaters.forEach((update) => update(time)),
  };
}

// ---------- 튀는 공 (ARGESIM C21, 저항 없음) ----------
// 공기 저항이 없으면 튐 사이는 포물선이다. 튐 시각 tᵢ (CSV)로부터
// 튐 직후 속도 vᵢ = g (tᵢ₊₁ − tᵢ)/2, 높이 x(τ) = vᵢ τ − g τ²/2 (τ = t − tᵢ)를 얻는다.
// 첫 튐 전은 x = x0 − g t²/2 (x0 = 10 m)다.

function bouncingBall(scene, tables, caseName) {
  const g = 9.81;
  const x0 = 10;
  const times = column(tables[0], "time_s");
  const ground = box(3, 0.1, 3, GREY);
  ground.position.y = -0.05;
  scene.add(ground);
  const ball = new THREE.Mesh(new THREE.SphereGeometry(0.25, 32, 16), material("reference"));
  scene.add(ball);
  const height = (time) => {
    if (time < times[0]) return x0 - 0.5 * g * time * time;
    let low = 0;
    let high = times.length - 1;
    if (time >= times[high]) return 0;
    while (high - low > 1) {
      const middle = (low + high) >> 1;
      if (times[middle] <= time) low = middle;
      else high = middle;
    }
    const tau = time - times[low];
    const velocity = (0.5 * g * (times[low + 1] - times[low]));
    return Math.max(0, velocity * tau - 0.5 * g * tau * tau);
  };
  const drag = caseName.includes("drag");
  return {
    duration: times[times.length - 1] + 1,
    center: new THREE.Vector3(0, 5, 0),
    distance: 16,
    note: drag
      ? "주의: 저항 있는 경우도 튐 시각 사이를 저항 없는 포물선으로 근사해 그린다. 튐 시각만 정확하다."
      : "ARGESIM C21, 저항 없는 순간 충돌. 튐 시각은 BigFloat 기준해 (c21_reference_info.txt).",
    update: (time) => ball.position.set(0, 0.25 + height(time), 0),
  };
}

function maxTime(tables) {
  let end = 0;
  for (const table of tables) {
    const t = table.data[0];
    end = Math.max(end, t[t.length - 1]);
  }
  return end;
}

const BUILDERS = { slider_crank: sliderCrank, cam_follower: camFollower, bouncing_ball: bouncingBall };

// ---------- 장면 열기 ----------

export function openScene(caseEntry, allTables) {
  const container = document.getElementById("scene-canvas");
  const note = document.getElementById("scene-note");
  const playButton = document.getElementById("play");
  const slider = document.getElementById("time");
  const label = document.getElementById("time-label");
  const speed = document.getElementById("speed");
  const tables = allTables.filter((table) => table.numeric);

  const renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  container.innerHTML = "";
  container.appendChild(renderer.domElement);
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xf5f7fa);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x8899aa, 1.6));
  const sun = new THREE.DirectionalLight(0xffffff, 1.4);
  sun.position.set(1, 2, 3);
  scene.add(sun);
  const camera = new THREE.PerspectiveCamera(40, 1, 0.01, 200);
  const controls = new THREE.OrbitControls(camera, renderer.domElement);

  const model = BUILDERS[caseEntry.scene](scene, tables, caseEntry.case);
  note.textContent = model.note;
  camera.position.copy(model.center).add(new THREE.Vector3(0.3 * model.distance, 0.2 * model.distance, model.distance));
  controls.target.copy(model.center);
  controls.update();

  let time = 0;
  let playing = true;
  let last = performance.now();
  let frame = 0;

  const resize = () => {
    const width = container.clientWidth;
    const height = container.clientHeight;
    renderer.setSize(width, height);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
  };
  const draw = () => {
    model.update(time);
    slider.value = String(Math.round((1000 * time) / model.duration));
    label.textContent = `${time.toFixed(2)} s`;
    renderer.render(scene, camera);
  };
  const loop = (now) => {
    const elapsed = (now - last) / 1000;
    last = now;
    if (playing) {
      time += elapsed * Number(speed.value);
      if (time > model.duration) time = 0;
    }
    draw();
    frame = requestAnimationFrame(loop);
  };
  const onPlay = () => {
    playing = !playing;
    playButton.textContent = playing ? "❚❚" : "▶";
  };
  const onSlide = () => {
    time = (Number(slider.value) / 1000) * model.duration;
    playing = false;
    playButton.textContent = "▶";
  };
  playButton.textContent = "❚❚";
  playButton.addEventListener("click", onPlay);
  slider.addEventListener("input", onSlide);
  window.addEventListener("resize", resize);
  resize();
  frame = requestAnimationFrame(loop);

  return {
    dispose() {
      cancelAnimationFrame(frame);
      playButton.removeEventListener("click", onPlay);
      slider.removeEventListener("input", onSlide);
      window.removeEventListener("resize", resize);
      controls.dispose();
      renderer.dispose();
      container.innerHTML = "";
    },
    // 시험용: 재생을 멈추고 시각 time에서 한 장을 그린다.
    renderAt(value) {
      playing = false;
      time = value;
      draw();
    },
  };
}
