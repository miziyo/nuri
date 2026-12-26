# 에이전트 연결과 솔버 추가 이어서 하기

MCP, CLI, 솔버를 더하는 틀을 다룬다. 쓰는 법은 [agents.md](../agents.md)에 있다.
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다 (2026-12-26). 경로는 저장소 폴더를 기준으로 적었다.

## 에이전트 연결 이어서 하기 (작업 141 다음, 2026-12-26 고침)

먼저 읽을 것: `docs/agents.md` (쓰는 법), `docs/reports/140-agent-operations.md`, `docs/reports/141-mcp-server.md`. 설계는 사용자가 2026-12-23에 승인했다: 조작 목록 하나를 MCP, CLI, 화면이 함께 부른다. 케이스 파일이 원본이다. 기본 솔버는 사용자가 확인할 때만 바꾼다.

1. **3단계: 부품 바꾸기와 비교표. 하다가 멈췄다.** 아래 "멈춘 3단계"를 읽는다. 합격 기준: 논문의 대류 식 하나를 폴더만 더해 넣고 비교표가 나온다.
2. **4단계: 솔버 전체와 바깥 프로그램 바꾸기.** OpenCourant를 같은 틀에 넣어 지금과 같은 답을 얻는다. 나머지 솔버의 키 표도 만든다.

설계 전체는 [design/platform.md](../design/platform.md) 1절에 있다.

### 멈춘 3단계 (PR 226)

- 2026-12-23에 사용자가 다른 일을 먼저 하자고 해서 멈췄다. 코드는 초안 [PR 226](https://github.com/miziyo/nuri/pull/226)의 브랜치 `claude/project-thread-ro9tcx`에 있다. main에는 없다. main과 충돌한다.
- **된 것 (그 브랜치 안):**
  - `packages/NuriCore/src/solver_methods.jl`: 바꿀 수 있는 자리, `solvers/<이름>/` 폴더 읽기, 케이스의 `[method]` 표, 기본값 `solvers/defaults.toml`.
  - `packages/NuriCore/src/method_compare.jl`: 비교표 만들기.
  - `packages/NuriFlow3D/src/convection_slot.jl`: 대류 식의 자리. 케이스에 `[method] convection = "이름"`을 적는다.
  - `packages/NuriFlow3D/src/convection_problems.jl`: 정답이 있는 비교 문제 4개.
  - `solvers/cubista/`: 논문의 대류 식 CUBISTA (Alves, Oliveira, Pinho 2003).
- **확인한 것:** `compare_methods("convection", "cubista")`가 표를 낸다 (약 6분). CUBISTA는 계단에서 가짜 진동이 0이다 (QUICK은 0.066). 같은 정확도를 얻는 시간은 QUICK의 1.05 ~ 2.37배다. 기본값을 바꿀 까닭이 없다. 표 전체는 [experiments/new-solver/cubista-comparison.md](experiments/new-solver/cubista-comparison.md)에 있다.
- **확인하지 않은 것:** NuriCore 시험은 통과했다. NuriFlow3D와 NuriOperations의 시험은 돌리지 않았다. 형상 안쪽 흐름의 옥트리에서는 돌려 보지 않았다.
- **남은 것 (이 순서):**
  1. main을 합친다. `Manifest.toml`도 함께 받는다.
  2. `packages/NuriOperations/src/schema_flow3d.jl`에 `[method]` 표를 더한다. `case_check`에서 `NuriCore.check_methods`를 부른다.
  3. 조작 `method_list`, `method_compare`, `method_set_default`를 만든다. 기본값을 바꾸는 조작은 통과한 비교의 `run_id`와 사용자가 확인한 글을 요구한다. 이름, 코드의 지문 (fingerprint), 확인한 글을 기록한다.
  4. `run_worker.jl`의 `method` 칸에 실제로 쓴 방법을 적는다. `ComparisonResult`를 `result_record`로 바꾼다.
  5. 시험을 쓴다: 없는 이름, 풀 수 있는 범위 밖, 바뀐 기본값, 틀리게 쓴 폴더.
  6. 보고서와 `docs/agents.md`를 쓴다.
- **함정:** Kovasznay 문제의 24칸은 두 방법 모두 정상 판정 한계에 닿지 않는다. 사인 문제의 관측 차수는 2.48이다 (논문 2.7 ± 0.3 안).

주의:

- 솔버에 케이스 키를 더하면 `packages/NuriOperations/src/schema_*.jl`에도 더한다. 빠뜨리면 `run_start`가 맞는 케이스를 막는다. 시험이 솔버 파일을 읽어 빠진 키를 알려 준다. 케이스를 읽는 파일을 새로 만들면 그 시험의 파일 목록에도 더한다.
- 조작 하나는 45초 안에 답해야 한다. 오래 걸리는 일은 `run_start`처럼 따로 켠 프로세스로 돌린다.
- MCP 서버에서는 `println`이 표준 오류로 간다. 조작은 값을 돌려주는 것으로만 답한다. MCP 규격이 바뀌면 `packages/NuriOperations/src/mcp.jl`의 `MCP_VERSION`과 `is_modern_request`를 고친다.
- 조작이 새 환경 변수를 읽으면 `packages/NuriOperations/src/agent_config.jl`의 `PASSED_VARIABLES`에 더한다.
- 파일을 읽고 고치는 조작은 `one_at_a_time`으로 감싸 등록한다. 다른 에이전트가 사이에 끼어들지 못한다.
- 저장소에 `.mcp.json`을 넣지 않는다. 저장소를 여는 개발용 에이전트마다 서버가 켜진다. `nuri.jl connect`가 프로젝트 폴더에 쓴다.
- 화면 조작은 `NuriScreen`이 더한다 (`shape_mesh`, `file_list`, `file_watch`, `ui_read`, `ui_edit`). CAD는 `model_*`를 `register_operation!`으로 더한다.
