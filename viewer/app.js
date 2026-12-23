// Nuri 결과 뷰어: 사례 고르기, 비교 그래프, 3D 장면 불러오기.
// 빌드 단계가 없다. uPlot은 index.html에서 전역으로, three.js는 3D 탭을 열 때만 불러온다.

const DATA_ROOT = "../";
const SOURCE_LABEL = { reference: "기준해", simscape: "Simscape", data: "데이터" };
const SOURCE_COLOR = { reference: "#2563eb", simscape: "#ea580c", data: "#16a34a" };

const elements = {
  family: document.getElementById("family"),
  case: document.getElementById("case"),
  tabGraph: document.getElementById("tab-graph"),
  tabScene: document.getElementById("tab-scene"),
  graphView: document.getElementById("graph-view"),
  sceneView: document.getElementById("scene-view"),
  columns: document.getElementById("columns"),
  summary: document.getElementById("summary"),
  plotValues: document.getElementById("plot-values"),
  plotDiff: document.getElementById("plot-diff"),
  tableView: document.getElementById("table-view"),
  status: document.getElementById("status"),
};

const state = {
  manifest: null,
  caseEntry: null,
  tables: [],      // [{source, columns, rows: Float64Array[] (열마다), text}]
  column: null,
  tab: "graph",
  plots: [],
  scene: null,
};

// ---------- CSV ----------

async function loadCsv(path) {
  const response = await fetch(DATA_ROOT + path);
  if (!response.ok) {
    throw new Error(`${path}: HTTP ${response.status}`);
  }
  return response.text();
}

// 숫자 CSV를 열 배열로 바꾼다. 숫자가 아닌 칸은 NaN이 된다.
function parseNumericCsv(text) {
  const lines = text.split(/\r?\n/).filter((line) => line.trim() !== "");
  const columns = lines[0].split(",").map((name) => name.trim());
  const rowCount = lines.length - 1;
  const data = columns.map(() => new Float64Array(rowCount));
  for (let row = 0; row < rowCount; row++) {
    const cells = lines[row + 1].split(",");
    for (let col = 0; col < columns.length; col++) {
      data[col][row] = Number(cells[col]);
    }
  }
  return { columns, data };
}

// ---------- 고르기 ----------

function fillFamilies() {
  const families = [...new Set(state.manifest.cases.map((entry) => entry.family))].sort();
  elements.family.innerHTML = families
    .map((name) => {
      const count = state.manifest.cases.filter((entry) => entry.family === name).length;
      const has3d = state.manifest.cases.some((entry) => entry.family === name && entry.scene);
      return `<option value="${name}">${has3d ? "◆ " : ""}${name} (${count})</option>`;
    })
    .join("");
}

function fillCases(family) {
  const entries = state.manifest.cases.filter((entry) => entry.family === family);
  elements.case.innerHTML = entries
    .map((entry) => {
      const sources = entry.files.map((file) => SOURCE_LABEL[file.source]).join(" + ");
      return `<option value="${entry.case}">${entry.scene ? "◆ " : ""}${entry.case} · ${sources}</option>`;
    })
    .join("");
}

function readHash() {
  const params = new URLSearchParams(location.hash.slice(1));
  return { caseName: params.get("case"), column: params.get("col"), tab: params.get("tab") };
}

function writeHash() {
  const params = new URLSearchParams();
  params.set("case", state.caseEntry.case);
  if (state.column) {
    params.set("col", state.column);
  }
  if (state.tab === "scene") {
    params.set("tab", "3d");
  }
  history.replaceState(null, "", "#" + params.toString());
}

async function selectCase(caseName, preferredColumn) {
  const entry = state.manifest.cases.find((item) => item.case === caseName) ?? state.manifest.cases[0];
  state.caseEntry = entry;
  elements.family.value = entry.family;
  fillCases(entry.family);
  elements.case.value = entry.case;
  elements.tabScene.disabled = !entry.scene;
  setStatus("불러오는 중…");
  try {
    state.tables = await Promise.all(
      entry.files.map(async (file) => {
        const text = await loadCsv(file.path);
        const parsed = file.numeric ? parseNumericCsv(text) : null;
        return { source: file.source, path: file.path, numeric: file.numeric, text, ...parsed };
      }),
    );
  } catch (error) {
    setStatus(`파일을 읽지 못했습니다: ${error.message}. viewer/README.md의 "PC에서 열기"를 보세요.`);
    return;
  }
  setStatus("");
  const numericTables = state.tables.filter((table) => table.numeric);
  const columns = numericTables.length > 0 ? numericTables[0].columns.slice(1) : [];
  state.column = columns.includes(preferredColumn) ? preferredColumn : columns[0] ?? null;
  renderColumns(columns);
  renderGraph();
  if (state.tab === "scene" && entry.scene) {
    await showScene();
  } else {
    showTab("graph");
  }
  writeHash();
}

function setStatus(message) {
  elements.status.textContent = message;
}

// ---------- 그래프 ----------

function renderColumns(columns) {
  elements.columns.innerHTML = "";
  for (const name of columns) {
    const button = document.createElement("button");
    button.type = "button";
    button.textContent = name;
    button.className = name === state.column ? "active" : "";
    button.addEventListener("click", () => {
      state.column = name;
      renderColumns(columns);
      renderGraph();
      writeHash();
    });
    elements.columns.appendChild(button);
  }
}

function clearPlots() {
  for (const plot of state.plots) {
    plot.destroy();
  }
  state.plots = [];
  elements.plotValues.innerHTML = "";
  elements.plotDiff.innerHTML = "";
  elements.tableView.innerHTML = "";
  elements.summary.textContent = "";
}

// 단조 증가하는 xs 위에서 ys를 선형 보간한다.
function interpolate(xs, ys, x) {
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

function plotWidth() {
  return Math.max(280, elements.graphView.clientWidth);
}

function renderGraph() {
  clearPlots();
  const numericTables = state.tables.filter((table) => table.numeric);
  if (numericTables.length === 0) {
    renderTextTables();
    return;
  }
  const xName = numericTables[0].columns[0];
  const base = numericTables[0];
  const xs = base.data[0];
  const series = [{ label: xName }];
  const columnsData = [xs];
  for (const table of numericTables) {
    const index = table.columns.indexOf(state.column);
    if (index < 0) continue;
    const values = table === base ? table.data[index] : Float64Array.from(xs, (x) => interpolate(table.data[0], table.data[index], x));
    columnsData.push(values);
    series.push({
      label: SOURCE_LABEL[table.source],
      stroke: SOURCE_COLOR[table.source],
      width: table.source === "simscape" ? 2 : 1.5,
      dash: table.source === "simscape" ? [6, 4] : undefined,
    });
  }
  const height = Math.round(Math.min(320, Math.max(200, window.innerHeight * 0.32)));
  state.plots.push(
    new uPlot(
      { width: plotWidth(), height, series, scales: { x: { time: false } }, axes: [{ label: xName }, { label: state.column }] },
      columnsData,
      elements.plotValues,
    ),
  );
  // 두 출처가 있으면 상대 차이 = (Simscape − 기준해) / max|기준해|를 그린다.
  if (columnsData.length >= 3) {
    const reference = columnsData[1];
    const other = columnsData[2];
    let scale = 0;
    for (const value of reference) scale = Math.max(scale, Math.abs(value));
    if (scale === 0) scale = 1;
    const difference = Float64Array.from(other, (value, i) => (value - reference[i]) / scale);
    let worst = 0;
    for (const value of difference) worst = Math.max(worst, Math.abs(value));
    elements.summary.innerHTML =
      `${series[2].label} − ${series[1].label} 최대 상대 차이: <b>${worst.toExponential(2)}</b> ` +
      `(기준: max|${series[1].label}| = ${scale.toPrecision(4)})`;
    state.plots.push(
      new uPlot(
        {
          width: plotWidth(),
          height: Math.round(height * 0.6),
          series: [{ label: xName }, { label: "상대 차이", stroke: "#7c3aed", width: 1.5 }],
          scales: { x: { time: false } },
          axes: [{ label: xName }, { label: "상대 차이", size: 70, values: (u, ticks) => ticks.map((v) => (v === 0 ? "0" : v.toExponential(1))) }],
        },
        [xs, difference],
        elements.plotDiff,
      ),
    );
  } else {
    elements.summary.textContent = `출처 1개: ${SOURCE_LABEL[numericTables[0].source]}. 비교 대상이 없습니다.`;
  }
}

// 사건 목록처럼 숫자가 아닌 표는 앞 100줄을 표로 보여 준다.
function renderTextTables() {
  elements.summary.textContent = "시간 이력이 아닌 표입니다. 앞 100줄을 보여 줍니다.";
  for (const table of state.tables) {
    const lines = table.text.split(/\r?\n/).filter((line) => line.trim() !== "").slice(0, 101);
    const [head, ...rows] = lines.map((line) => line.split(","));
    const html =
      `<p class="summary">${SOURCE_LABEL[table.source]} · ${table.path}</p><table><thead><tr>` +
      head.map((cell) => `<th>${cell}</th>`).join("") +
      "</tr></thead><tbody>" +
      rows.map((row) => "<tr>" + row.map((cell) => `<td>${formatCell(cell)}</td>`).join("") + "</tr>").join("") +
      "</tbody></table>";
    elements.tableView.insertAdjacentHTML("beforeend", html);
  }
}

function formatCell(cell) {
  const value = Number(cell);
  if (cell.trim() === "" || Number.isNaN(value)) return cell;
  return Number.isInteger(value) ? String(value) : value.toPrecision(8);
}

// ---------- 탭과 3D ----------

function showTab(tab) {
  state.tab = tab;
  elements.tabGraph.classList.toggle("active", tab === "graph");
  elements.tabScene.classList.toggle("active", tab === "scene");
  elements.graphView.hidden = tab !== "graph";
  elements.sceneView.hidden = tab !== "scene";
  if (tab !== "scene" && state.scene) {
    state.scene.dispose();
    state.scene = null;
  }
}

async function showScene() {
  showTab("scene");
  setStatus("3D 불러오는 중…");
  const { openScene } = await import("./scenes.js");
  if (state.scene) state.scene.dispose();
  state.scene = openScene(state.caseEntry, state.tables);
  setStatus("");
}

// ---------- 시작 ----------

async function start() {
  const response = await fetch("manifest.json");
  if (!response.ok) {
    setStatus("manifest.json을 읽지 못했습니다. viewer/README.md를 보세요.");
    return;
  }
  state.manifest = await response.json();
  fillFamilies();
  const wanted = readHash();
  state.tab = wanted.tab === "3d" ? "scene" : "graph";
  elements.family.addEventListener("change", () => {
    const first = state.manifest.cases.find((entry) => entry.family === elements.family.value);
    selectCase(first.case, state.column);
  });
  elements.case.addEventListener("change", () => selectCase(elements.case.value, state.column));
  elements.tabGraph.addEventListener("click", () => {
    showTab("graph");
    renderGraph();
    writeHash();
  });
  elements.tabScene.addEventListener("click", async () => {
    await showScene();
    writeHash();
  });
  let resizeTimer = 0;
  window.addEventListener("resize", () => {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(() => state.tab === "graph" && renderGraph(), 150);
  });
  await selectCase(wanted.caseName ?? "slider_crank_SC1", wanted.column);
}

start().catch((error) => setStatus(`오류: ${error.message}`));
