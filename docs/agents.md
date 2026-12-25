# 에이전트로 Nuri 쓰기

Codex, Claude, agy 같은 에이전트가 Nuri를 조작하는 방법이다. 저장소의 코드를 읽을 필요가 없다. 사람이 명령줄에서 써도 된다.

## 연결하기 (MCP)

1. 명령줄에서 프로젝트 폴더 (형상 파일과 케이스를 둘 폴더)로 간다.
2. 다음을 친다. 처음에는 미리 컴파일하느라 몇 분 걸린다.

   ```
   julia --project=<Nuri 폴더> <Nuri 폴더>/bin/nuri.jl connect
   ```

3. 그 폴더에서 에이전트를 새로 켠다. 폴더와 `nuri` 서버를 허락할지 물으면 허락한다.
4. 부탁한다. 예: "plate.step의 왼쪽 면을 잡고 오른쪽 면을 100 MPa로 당길 때 최대 응력을 알려 줘."

| 에이전트 | `connect`가 쓰는 파일 |
|---|---|
| Claude Code | `.mcp.json` |
| Codex | `.codex/config.toml` |
| agy (Antigravity) | `.agents/mcp_config.json` |

- 한 에이전트만 연결하려면 `--agents codex`처럼 적는다. 이미 있는 설정 파일의 다른 내용은 바꾸지 않는다.
- 설정 파일에는 이 컴퓨터의 경로가 들어간다. Nuri 폴더나 프로젝트 폴더를 옮기거나 Julia의 판을 바꾸면 `connect`를 다시 친다. 다른 사람과 함께 쓰는 저장소에는 넣지 않는다.
- Nuri를 새로 받은 뒤에도 `connect`를 한 번 친다. 에이전트가 켜지기 전에 미리 컴파일이 끝난다.
- 바깥 프로그램의 자리 (`NURI_CAD_PYTHON`, `NURI_GMSH_PATH`, `NURI_OPENCOURANT_PATH`)와 `JULIA_DEPOT_PATH`가 정해져 있으면 설정 파일에 함께 적는다. Codex는 다른 환경 변수를 서버에 넘기지 않기 때문이다. 이 값을 바꾸면 `connect`를 다시 친다.
- 다른 MCP 프로그램에서는 `julia --startup-file=no --project=<Nuri 폴더> <Nuri 폴더>/bin/nuri.jl mcp --project <프로젝트 폴더>`를 stdio 서버로 적는다.

## 차례

MCP에서는 이름이 `solver_list`처럼 붙는다. 명령줄에서는 `solver list`처럼 띄어 쓴다.

형상부터 만들려면 `docs/cad.md`의 차례를 먼저 따른다.

1. `solver list`로 풀 수 있는 해석을 본다.
2. `solver describe <솔버>`로 케이스에 적을 키, 단위, 기본값, 예제를 본다.
3. `shape inspect <파일>`로 형상의 크기와 면 번호, 면 이름을 본다.
4. `case create`로 케이스 파일을 쓴다. 답에 검사 결과 (`check`)가 들어 있다.
5. 문제가 있으면 `case edit`로 고친다.
6. `run start`로 풀이를 시작한다. 바로 실행 번호를 받는다.
7. `run status <번호> --wait-s 30`을 되풀이해 끝나기를 기다린다.
8. `result read <번호>`로 값과 단위, 경고, 툴이 정한 설정과 이유를 읽는다. 경고는 사용자에게 꼭 알린다.

```
julia --project=<Nuri 폴더> <Nuri 폴더>/bin/nuri.jl solver describe solid3d_static
julia --project=<Nuri 폴더> <Nuri 폴더>/bin/nuri.jl shape inspect plate.step
julia --project=<Nuri 폴더> <Nuri 폴더>/bin/nuri.jl run start plate.toml
```

명령을 친 폴더가 프로젝트 폴더다. 다른 폴더를 쓰려면 `--project <폴더>`를 붙인다. 조작은 이 폴더 안의 파일만 읽고 쓴다.

## 조작

`nuri.jl operations`가 모든 조작을 보이고, `nuri.jl <대상> <동작> --help`가 입력 칸을 보인다.

| 조작 | 하는 일 | 바꾸는 것 |
|---|---|---|
| `solver_list`, `solver_describe` | 솔버와 케이스 키 | 없음 |
| `block_list`, `block_describe` | 1D 블록과 회로망 부품 | 없음 |
| `block_catalog` | 1D 그림에 놓을 수 있는 모든 블록: 단자, 값, 기본값, 단위 | 없음 |
| `diagram_create`, `diagram_edit` | 1D 회로를 만들고, 블록을 놓고 잇고 값을 바꾼다. 절점의 이름과 신호 번호를 직접 적지 않아도 된다 | 케이스 파일 |
| `diagram_read` | 1D 회로의 블록, 선, 접지, 풀 수 없는 까닭 | 없음 |
| `shape_inspect` | STEP, STL, 케이스의 형상: 크기, 부피, 면 | 없음 |
| `feature_describe` | CAD 모델에 쓸 수 있는 작업과 예제 (`docs/cad.md`) | 없음 |
| `model_create`, `parameter_set`, `feature_set`, `feature_remove` | CAD 모델을 쓰고, 치수와 작업을 고친다 | 모델 파일 |
| `feature_switch`, `feature_move`, `model_rewind` | CAD 작업을 끄고 켜고, 차례를 바꾸고, 고른 작업까지만 만든다 | 모델 파일 |
| `model_read` | CAD 모델의 치수와 작업 순서 | 없음 |
| `model_build` | CAD 모델로 STEP을 만든다 (OpenCASCADE 필요) | STEP 파일 |
| `assembly_describe`, `assembly_create`, `assembly_read` | 조립품 파일의 키와 예제를 보고, 만들고, 부품의 자리를 읽는다 | 만들 때 파일 |
| `part_set`, `mate_set`, `assembly_remove` | 부품과 맞춤을 넣고, 바꾸고, 지운다 | 조립품 파일 |
| `assembly_build` | 맞춤을 풀어 STEP을 만들고, 겹친 부품을 찾는다 (OpenCASCADE 필요) | STEP 파일 |
| `contact_find` | 조립품의 STEP이나 케이스에서 맞닿거나, 겹치거나, 가까운 부품의 쌍과 그 면을 찾는다. `[[contact]]`를 적기 전에 본다 | 없음 |
| `shape_image` | 형상을 면 번호가 적힌 그림 (PNG)으로 그린다. MCP에서는 그림이 답에 함께 온다 | 없음 |
| `case_create`, `case_edit`, `case_undo`, `case_redo` | 케이스 파일을 쓰고, 고치고, 되돌리고, 다시 한다 | 케이스 파일 |
| `case_read`, `case_check` | 케이스를 읽고 검사한다. 형상이 CAD 모델보다 오래되면 경고 `old_shape`와, 차례로 부를 조작 (`old_shapes`)을 준다 | 없음 |
| `material_list` | 재질 표: 영률, 푸아송 비, 밀도, 항복 강도, 인장 강도, 피로의 재질 묶음, 열전도율, 비열, 선팽창 계수와 출처 | 없음 |
| `fluid_list` | 유체 표: 밀도, 동점성 계수, 열전도율, 비열과 출처 | 없음 |
| `case_settings` | 자동으로 둘 수 있는 설정: 툴이 고른 값, 이유, 사용자가 정했는지 | 없음 |
| `case_history` | 케이스를 누가 언제 어떻게 고쳤는지 | 없음 |
| `case_watch` | 케이스나 형상 파일이 바뀔 때까지 기다린다 (화면용) | 없음 |
| `run_start`, `run_stop` | 풀이를 켜고 멈춘다 | `runs/` |
| `run_status`, `run_list` | 풀이의 상태. `run_list`에 `path`를 주면 지금 내용을 푼 것인지 (`is_current`)도 준다 | 없음 |
| `result_read` | 결과: 판정 (`judgement`), 믿을 근거 (`checks`), 값, 경고, 자동으로 지운 작은 특징 (`features`) | 없음 |
| `result_field` | 화면에 그릴 표면의 값 (응력과 변위, 온도, 진동 모양, 관 속 흐름의 3D 표본). 숫자가 필요하면 `result_read`를 쓴다 | 없음 |
| `result_probe` | 정한 자리 (`points`의 `point_m`, m)의 값: 응력과 변위, 온도, 관 속 흐름의 속도와 압력. 이름이 `_inside`로 끝나면 부품 안쪽의 값이다. 나머지 고체의 값은 가장 가까운 표면의 점에서 읽고 거리 (`surface_distance_m`)를 알린다. 풀 때마다 읽을 자리는 케이스의 `[[point]]`에 적는다. 구조와 접촉 해석의 결과에 `<점>_point_von_mises`처럼 나온다 | 없음 |
| `ui_read`, `ui_edit` | 사용자가 보는 화면의 배치, 색, 글자를 읽고 바꾼다 | `ui/` |
| `file_list` | 프로젝트 폴더의 형상 파일과 케이스 파일을 찾는다 | 없음 |
| `file_watch`, `shape_mesh` | 화면이 쓰는 조작: 파일이 바뀌기를 기다리고, 형상을 삼각형으로 바꾼다 | 없음 (`.nuri/view/`에 사본) |

- 답은 JSON이다. 실패하면 표준 오류에 `{"error": {"code", "message", "where", "hint"}}`가 나오고 종료 코드가 1이다. `code`는 바뀌지 않는 이름이다.
- 복잡한 입력은 `--input '{"path": …}'`나 `--input -` (표준 입력)로 준다.

## 자동으로 지운 특징 되살리기

`[defeaturing]`과 `[goal]`이 있는 케이스는 작은 특징을 지우고 푼다. `result_read`의 `features`에 특징마다 상태 (`removed`, `candidate`, `kept`), 이유, 관심 값이 바뀌는 비율의 상한 (`change`)이 있다. 되살리려면 그 상자를 `[[protect]]`에 더하고 다시 푼다.

```json
{"append": "protect", "value": {"name": "되살린 특징 1", "type": "box", "center": [0.1, 0.062, 0.026], "size": [0.012, 0.024, 0.008]}}
```

- `center`는 `lower_m + size_m / 2`, `size`는 `size_m`이다.
- 지운 특징이 있으면 판정은 `unknown`이다. 지운 자리의 응력과 온도를 모르기 때문이다. 사용자에게 무엇을 지웠는지 알린다.

## 1D 회로 만들기

블록을 놓고 단자끼리 잇는다. 사용자가 화면에서 그림을 열어 두었으면 바로 따라 바뀐다.

```json
{"path": "cases/rc.toml", "revision": "…", "changes": [
  {"add": "dc_voltage_source", "name": "V", "values": {"v0": 5}},
  {"add": "resistor", "name": "R", "values": {"R": 1000}},
  {"connect": [{"block": "net/V", "side": "port", "index": 1}, {"block": "net/R", "side": "port", "index": 1}]},
  {"connect": [{"block": "net/V", "side": "port", "index": 2}, "ground"]},
  {"simulation": {"t_end": 0.005}}
]}
```

- 차례: `diagram create`, `block catalog` (단자의 번호와 값), `diagram edit`, 답의 `problems`가 비었는지 확인, `run start`, `result read`.
- 센서와 신호 블록의 출력은 결과의 `series`에 `블록 id:출력 번호` (`net/S:1`)로 나온다.
- 바꾸기의 목록은 `docs/tasks/170-diagram-screen.md`에 있다.

## 화면 바꾸기

사용자는 `nuri.jl gui`로 화면을 연다. 사용자가 "면 목록을 오른쪽으로 옮겨 줘"나 "글자를 키워 줘"라고 하면 `ui_edit`을 부른다. 열린 화면이 바로 따라 바뀐다.

```
nuri.jl ui read
nuri.jl ui edit --layout '{"panels": {"faces": {"area": "right"}}}' --author claude
nuri.jl ui edit --theme '{"font-size": "16px", "accent": "#0a7a55"}' --author claude
nuri.jl ui edit --undo
```

자세한 것은 `docs/screen.md`에 있다.

## 케이스 파일이 원본이다

- 케이스 파일은 TOML이고 단위는 모두 SI다. 사람이 편집기로 고쳐도 된다.
- `revision`은 내용의 지문이다. `case_edit`에는 읽었을 때의 `revision`을 준다. 그 뒤에 다른 쪽이 고쳤으면 `conflict` 오류가 나고 파일은 그대로다.
- 고치기는 주석과 순서를 지킨다. 경로의 목록 번호는 1부터다.

```json
[
  {"set": "mesh.element_size", "value": 0.002},
  {"append": "load", "value": {"faces": [6], "pressure": -1e8}},
  {"remove": "load[1]"}
]
```

- 여러 에이전트가 함께 고쳐도 된다. 고치는 동안 다른 조작을 막는다 (`.nuri/change.lock`). 같은 내용을 읽고 함께 고치면 하나만 되고 나머지는 `conflict`를 받는다.
- 고치기 전의 내용은 `.nuri/history/`에 남는다 (케이스마다 200개까지). `case_undo`가 하나씩 되돌리고 `case_redo`가 다시 한다. 되돌린 뒤 새로 고치면 다시 할 것은 없어진다. 마지막 고치기 뒤에 다른 프로그램이 파일을 바꿨으면 되돌리지 않는다.

## 케이스 검사

- 잡는 것: 모르는 키 (맞는 이름을 알려 준다), 빠진 키, 함께 쓸 수 없는 키, 값의 종류·개수·범위, 고를 수 없는 값, 없는 형상 파일, 없는 면 번호와 이름.
- 키 표가 있는 솔버: `solid3d_static`, `solid3d_modal`, `solid3d_harmonic`, `solid3d_random`, `solid3d_contact`, `heat3d_steady`, `heat3d_transient`, `flow3d`. 다른 솔버는 `keys_checked`가 `false`다. 틀린 키를 솔버가 조용히 무시할 수 있다.
- 검사를 통과해도 풀이가 실패할 수 있다. 예를 들어 고정이 모자란 구조는 풀이를 시작한 뒤에 안다.

## 풀이

- 풀이는 따로 켠 프로세스에서 돈다. 에이전트가 꺼져도 계속 돈다.
- 실행 폴더 `runs/<번호>/`에 `case.toml` (풀 때의 사본), `status.json`, `result.json`, `log.txt`, `fields/`가 있다. `[output]`과 `[export]`에 적은 파일은 이름만 지켜 `fields/`에 쓴다.
- 여러 개를 함께 돌릴 수 있지만 서로 느려진다.
- 아직 없는 것: 풀이가 얼마나 남았는지. `run_status`는 걸린 시간만 보인다.

## 조작 더하기

다른 패키지는 `NuriOperations.register_operation!`으로 조작을 더한다. 이름은 `대상_동작`이다. 명령줄과 MCP는 등록표를 읽어 저절로 만들어진다. 솔버에 새 케이스 키를 더하면 `packages/NuriOperations/src/schema_*.jl`에도 더한다. 빠뜨리면 시험 "솔버가 읽는 키가 키 표에 모두 있다"가 알려 준다.
