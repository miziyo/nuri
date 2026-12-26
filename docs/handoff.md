# 인수인계 (2026-12-26)

Nuri를 이어서 만들 AI나 사람이 처음 읽는 문서다. 이 저장소만 있으면 다음 작업을 시작할 수 있게 썼다.
**하던 일을 이어받으려면 3절 다음의 "지금 하고 있는 일"부터 읽는다.**
차례: 이 문서 → 맡을 분야의 문서 (3절) → [`AGENTS.md`](../AGENTS.md) (코드 규칙).

## 1. Nuri가 무엇인가

- 순수 Julia로 만드는 CAD, CAE, CFD 프로그램이다. 저장소는 **공개**다. "Nuri"는 임시 이름이다.
- **3D의 목표:** 해석 지식이 없는 사람도 쓴다. 설정마다 "자동" 체크가 있다. 켜면 툴이 값과 이유를 보여 준다. 격자는 사용자에게 숨긴다 (옥트리 배경 격자와 잘린 경계).
- **1D의 목표:** Simscape의 1D 블록 전체를 Simulink보다 빠르고 정확하게 푼다.
- **에이전트:** Codex, Claude Code, agy가 MCP와 명령줄로 Nuri를 조작한다. 논문의 솔버를 더해 비교하고, 좋으면 기본 솔버로 바꾼다.
- 사용자는 한국어를 쓴다. Windows 11 PC의 Firefox로 화면을 본다.

| 패키지 (`packages/`) | 하는 일 |
|---|---|
| NuriCore, NuriODE, NuriSystem | 케이스 파일과 솔버 등록, 시간 적분, 신호 블록과 1D 시스템 |
| NuriNetwork, NuriHeat | Simscape의 1D 블록, 1D 열 |
| NuriGeometry, NuriGrid3D | 형상 (거리 함수, STEP, STL), 옥트리와 잘린 칸 |
| NuriHeat3D, NuriSolid3D, NuriThin3D | 3D 열전도, 구조, 막대와 껍질 |
| NuriFlow3D, NuriCoupling3D | 유동 (난류, 자유 수면, 압축성), 유체와 고체와 1D 회로 잇기 |
| NuriMultibody, NuriCrash | 3D 기구 동역학, 충돌 (바깥 솔버 OpenCourant) |
| NuriCAD | CAD 모델 파일에서 STEP 만들기 |
| NuriOperations, NuriScreen, NuriDiagram | 에이전트용 조작과 MCP 서버, 브라우저 화면, 1D 블록 연결 화면 |

## 2. 시작하기

```sh
julia --project=. -e 'using Pkg; Pkg.instantiate(); Pkg.precompile()'   # 처음 한 번
julia --project=. bin/nuri.jl solvers        # 풀 수 있는 해석
julia --project=. bin/nuri.jl run examples/heat1d_steady/rod.toml
julia --project=. bin/nuri.jl gui            # 화면
julia --project=. bin/nuri.jl connect <폴더>  # 에이전트 연결 (MCP)
julia --project=. test/run_changed.jl        # 바뀐 부분의 시험
```

Julia를 설치하는 법, 함께 쓰는 프로그램, 시험을 나눠 돌리는 법, 비교하는 법은 [handoff/environment-and-testing.md](handoff/environment-and-testing.md)에 있다. **시험을 돌리기 전에 읽는다.** 전체 시험을 한 번에 돌리면 2시간이 넘는다.

## 3. 지금 상태와 분야별 문서

| 분야 | 상태 (2026-12-26) | 이어서 할 일 | 쓰는 법 |
|---|---|---|---|
| 1D 블록 | Simscape 블록 1,096개 가운데 1,095개. 1,067개를 Simscape와 비교했고 69개가 아직 다르다 | [lanes/](lanes/README.md)의 `lib_*.md` | [screen.md](screen.md) |
| Simscape 공식 예제 | 추가 제품이 없는 128개: 맞음 117, 다름 10, 못 풂 1. 추가 제품의 예제를 푸는 중 | [simscape-examples.md](simscape-examples.md) | |
| 유동, 자유 수면 | OpenFOAM 튜토리얼 41개: 맞음 37, 맞지 않음 1, OpenFOAM을 기준으로 못 씀 3 | [handoff/flow.md](handoff/flow.md) | [openfoam-tutorials.md](openfoam-tutorials.md) |
| 난류 | Realizable k-ε과 벽 법칙. 불합격 1개 (방의 옆벽 복사열 −19 %) | [turbulence.md](turbulence.md) | |
| STEP, 관 속 흐름, 1D와 3D 잇기 | 층류의 정상과 시간 변화, 난류의 정상 | [handoff/step-and-coupling.md](handoff/step-and-coupling.md) | |
| 구조 | 기본 예제 64개 모두 맞음. 진동, 접촉, 마찰, 볼트, 소성, 피로가 된다 | [handoff/structure.md](handoff/structure.md) | [structural-tutorials.md](structural-tutorials.md) |
| 충돌 | OpenCourant를 불러 푼다. 솔리드끼리의 충돌이 3~7 % 다르다 | [handoff/crash.md](handoff/crash.md) | [crash.md](crash.md) |
| CAD | 다른 CAD의 튜토리얼 115개 모두 만들었다. 조립품이 된다 | [handoff/cad.md](handoff/cad.md) | [cad.md](cad.md) |
| 화면 | 3D 해석 화면, CAD 화면, 1D 블록 화면이 된다 | [handoff/screen.md](handoff/screen.md) | [screen.md](screen.md) |
| 에이전트, 솔버 추가 | MCP와 명령줄은 끝났다. 솔버를 폴더로 더하는 일은 중간에 멈췄다 | [handoff/agents.md](handoff/agents.md) | [agents.md](agents.md) |

함께 보는 문서:

- [accuracy.md](accuracy.md): 다른 툴보다 느리거나 덜 정확한 것의 목록. 숫자가 다른 문서와 다르면 이 문서가 맞다.
- [handoff/known-limits.md](handoff/known-limits.md): 공통 풀이기와 1D의 알려진 한계.
- [handoff/finished-3d.md](handoff/finished-3d.md): 끝난 3D 작업의 표.
- [design/platform.md](design/platform.md), [design/3d-auto-analysis-plan.md](design/3d-auto-analysis-plan.md): 사용자가 승인한 설계.
- [plan.md](plan.md) (계획표), [progress.md](progress.md) (진행 기록), [`ROADMAP.md`](../ROADMAP.md) (전체 단계, 옵션 목록, 개선 목록).
- `docs/tasks/`, `docs/problems/`, `docs/reports/`: 작업마다의 명세, 문제, 결과. 번호로 찾는다.

옛 보고서가 이 문서의 절을 가리키면 다음에서 찾는다: "자유 수면", "OpenFOAM 튜토리얼" → `handoff/flow.md`. "STEP CAD" → `handoff/step-and-coupling.md`. "구조" → `handoff/structure.md`. "충돌 해석" → `handoff/crash.md`. "에이전트 연결" → `handoff/agents.md`. "해석 화면", "1D 블록 화면" → `handoff/screen.md`. "CAD 만들기" → `handoff/cad.md`.

## 지금 하고 있는 일 (2026-12-26 14:30 KST에 적음)

아래 일은 아직 main에 없다. 코드는 가지에 올려 두었다. 이어받기 전에 GitHub에서 PR의 상태를 먼저 본다. 병합되었으면 이 절은 옛 상태다.

| 일 | 가지와 PR | 끝난 것 | 남은 것 |
|---|---|---|---|
| Simscape의 Driveline 예제 풀기 | `claude/project-thread-15e2gi`, [PR 494](https://github.com/miziyo/nuri/pull/494) (초안) | 정답이 있는 76개 가운데 맞음 41, 다시 확인할 것 2, 다름 4, 못 풂 5, 변환 안 됨 24 | 못 푸는 예제 고치기, 모두 다시 풀기, 전체 시험, 보고서 245 |
| Simscape와 다르던 밸브 27개 고치기 (작업 175b) | `claude/project-thread-mwx580`, [PR 493](https://github.com/miziyo/nuri/pull/493) (초안) | 27개 모두 Simscape와 1e-5 안에서 맞음. 비교 114개 통과. 보고서와 문서도 가지에 있다 | 전체 1D 시험의 결과 확인, 병합 |
| 미분 회로가 조용히 틀리는 문제 (작업 251b) | 위의 PR 493에 두 번째 커밋으로 있다 | 7배 틀리던 출력이 5.5e-7 안으로 맞는다. 코드, 새 시험, 보고서가 가지에 있다 | **예제 `HydraulicFluidWarmingDueToLosses`의 차이 0.21이 이 고침 때문인지 확인**, 전체 1D 시험, 병합 |

### Driveline 예제 (PR 494)

- **자세한 인수인계는 그 가지의 `docs/simscape-examples.md` 맨 아래 "인수인계" 절에 있다.** 예제마다 아는 원인, 푸는 명령, 자료를 다시 만드는 법, 함정이 있다: `git show origin/claude/project-thread-15e2gi:docs/simscape-examples.md`
- 맞음 41개의 많은 수는 앞의 소스로 푼 값이다. 병합하기 전에 Driveline과 추가 제품이 없는 128개를 모두 다시 푼다.
- 막힌 것: 정상 상태에서 시작하는 예제 3개 (`TransmissionFaultDetection`, `FixedCaliperDiskBrake`, `RavigneauxFourSpeedTransmission`)가 시작하지 못한다. 코드는 `packages/NuriSystem/src/steady_start.jl`이다.
- 시험: 정리 규칙 시험만 통과했다. 전체 시험은 돌리는 중이다. NuriDiagram 시험은 아직 돌리지 않았다.
- 시작하지 않은 것: Battery, Fluids, Electrical 예제. 이 차례로 한다.

### 밸브 (175b)와 미분 회로 (251b) (PR 493)

- **자세한 인수인계는 그 가지의 `docs/handoff/accuracy-fixes.md`에 있다.** 남은 단계, 남은 후보, 요령, 함정이 있다: `git show origin/claude/project-thread-mwx580:docs/handoff/accuracy-fixes.md`
- 보고서도 그 가지에 있다: `docs/reports/175b-valve-equations.md`, `docs/reports/251b-stiff-recorded-outputs.md`. 솔레노이드 밸브의 키워드 이름과 2상 밸브의 기본값이 바뀌었다.
- **병합하기 전에 확인할 것:** 예제 `HydraulicFluidWarmingDueToLosses`가 251b의 코드에서 0.21 다르다 (표의 값은 4.6e-6). 251b 때문인지 아직 모른다. 고치기 전 코드로 같은 예제를 풀어 견준다. 251b 때문이면 고친 뒤에 병합한다.
- 통과한 시험: 밸브 비교 114개, 밸브와 유체와 전기 시험, NuriODE, NuriDiagram, Simscape 예제 약 100개.
- 남은 시험 (두 커밋을 합친 코드, 약 3시간): NuriSystem, NuriNetwork 전체, NuriDiagram의 `catalog_tests.jl`, NuriMultibody, NuriCoupling3D, NuriOperations, 1D 벤치마크 251개.
- 251b는 기록하는 출력만 바로잡는다. 사건 시각의 출력, 감시 함수, 1D와 3D 잇기 (`SystemStepper`)는 그대로다.
- 병합하면 3절의 "69개가 아직 다르다"가 줄어든다. `benchmarks/compare/comparison_coverage.jl`로 다시 센다.
- PR 493과 494를 합치면 두 파일에서 충돌한다: `benchmarks/simscape_examples/compare.jl`, `docs/simscape-examples.md`. 나중에 병합하는 쪽이 맞추고, 합친 코드로 시험을 다시 돌린다.

### 이어받는 법

1. `git fetch origin <가지>`로 받는다. 원래 가지에 push하지 말고 새 가지를 만든다. 원래 작업이 아직 그 가지에서 돌고 있을 수 있다.
2. main을 합치고 미리 컴파일한다.
3. 위의 "남은 것"을 차례로 한다. 돌리는 중이라고 적은 시험의 결과는 저장소에 없다. 이어받으면 다시 돌린다.
4. 병합한 뒤 이 절에서 그 일을 지우고 3절과 4절의 숫자를 고친다.

## 4. 다음 할 일

사용자가 정한 순서는 "솔버를 다 완성한 뒤, 다른 툴과 비교해 문제가 있던 것의 원인을 찾아 고친다"다 (2026-12-24). 솔버는 거의 다 만들었다. 그래서 지금은 고치는 단계다.
아래 순서는 AI의 제안이다. 사용자가 확인한 순서가 아니다.

1. **전체 시험을 한 번 돌린다.** 마지막 전체 시험에서 떨어진 벤치마크 4개를 PR 476이 고쳤다. 고친 뒤의 전체 시험은 아직 없다 ([환경 문서](handoff/environment-and-testing.md) 2절).
2. **"지금 하고 있는 일" 세 가지를 끝내고 병합한다.** main의 코드에서는 미분 회로 (Simscape 예제 `OpAmpCircuitDifferentiator`)가 기본 허용 오차 1e-8에서 7배 틀리고 오류를 내지 않는다.
3. **Simscape의 추가 제품 예제를 이어서 푼다.** 차례: Driveline, Battery, Fluids, Electrical. 자료는 저장소 밖에 있다 (6절).
4. **[accuracy.md](accuracy.md)의 "고칠 것"을 하나씩 고친다.** 1D의 후보: Accelerometer, 이젝터 (G). 밸브는 PR 493에서 고쳤다. 밸브 블록 132개는 케이스 파일에 등록되지 않아서 Julia 코드로만 쓸 수 있다. 이것도 남은 일이다. 3D의 후보: 접촉 자리의 요소 나누기, 자연 대류의 속도.
5. **솔버를 폴더로 더하는 틀을 끝낸다** (PR 226, [handoff/agents.md](handoff/agents.md)). 사용자가 원하는 핵심 기능이다.
6. **CAD와 화면을 Windows에서 써 본다.** 에이전트가 글만 보고 부품을 만들고 해석하는지도 본다 ([handoff/cad.md](handoff/cad.md)).

사용자에게 먼저 물어야 하는 것:

- **늘인 칸** (얇은 부품의 칸을 길게 늘여 3.5~4.9배 빠르게 풀기). 시제품만 있다. 첫 질문은 "자동으로 쓸까요, 켤 때만 쓸까요?"다. 자료: [handoff/experiments/stretched-cells/notes.md](handoff/experiments/stretched-cells/notes.md).

아직 시작하지 않은 큰 일: 흐름과 구조를 함께 푸는 연성 (FSI), 형상에 맞춘 격자 (Gmsh), 대리 모델, 자체 Julia CAD 엔진, OpenModelica (DASSL)와의 1D 비교, 1D 블록의 빠진 선택지 (`lanes/lib_electrical.md`의 "남은 선택지", ROADMAP의 "옵션 목록").

## 5. 하다가 멈춘 일과 남은 브랜치

| 자리 | 상태 |
|---|---|
| [PR 226](https://github.com/miziyo/nuri/pull/226) (초안), 브랜치 `claude/project-thread-ro9tcx` | 솔버를 폴더로 더하는 틀. main과 충돌한다. 남은 순서는 [handoff/agents.md](handoff/agents.md) |
| 브랜치 `claude/project-thread-3vghyk` | Simscape의 비교 기록 (CSV). **지우지 않는다.** main에 넣지 않은 기록은 여기에만 있다. 고친 뒤에 그 파일만 main에 넣는다 |
| 충돌: 육면체 요소와 얇은 껍질의 실험 | 결론이 나지 않았다. [handoff/crash.md](handoff/crash.md)와 `handoff/experiments/crash/` |
| 그 밖의 브랜치 | 대부분 병합된 작업의 것이다. 지워도 되는지는 하나씩 확인하지 않았다 |

## 6. 저장소에 없는 자료

아래 자료는 공개 저장소에 넣을 수 없거나 커서 넣지 않았다. **이 자료가 없어도 시험과 이미 있는 비교는 돈다.** 새 비교를 만들 때만 필요하다. 필요하면 사용자에게 받는다.

| 자료 | 있는 곳 | 쓰는 일 |
|---|---|---|
| Simscape `.ssc` 원본, 블록의 매개변수 표 | 사용자 PC의 `julia` 폴더 아래 `local/ssc/` | 1D 블록의 식 확인, 예제 변환 |
| Simscape 예제의 회로와 정답 (`simscape-examples-<제품>.zip`) | PC의 `local/`, Claude 프로젝트 폴더의 `simscape-examples/` | 추가 제품의 예제 풀기 |
| 예제 모델 `.slx`, 변속기 탐침 | PC의 `local/ex-work/`, `local/probes_sdl/` | 버스 신호와 상태 기계 읽기 |
| 난류 튜토리얼의 OpenFOAM 풀이 | Claude 프로젝트 폴더의 `turbulence-wip/` | 다시 만들 수 있다. 명령은 [turbulence.md](turbulence.md) |
| OpenCourant, Gmsh, OpenCASCADE | 각 배포처 | [환경 문서](handoff/environment-and-testing.md) 1절 |

## 7. 사용자 결정 (유효)

| 결정 | 날짜 | 내용 |
|---|---|---|
| 기본 형태 먼저 | 12-13 | 블록의 기본 형태를 먼저 만든다. 선택 사양은 ROADMAP의 옵션 목록으로 미룬다. |
| 묻지 않고 진행 | 12-17, 12-18 | 시험을 통과하면 묻지 않고 병합과 다음 작업까지 한다. 문제는 고치고 다시 확인한다. 고칠 수 없을 때만 묻는다. |
| 큰 방향만 묻기 | 12-17 | "크게 엇나가지 않으면 예". 세부는 추천대로 한다. 큰 방향을 바꿀 때만 묻는다. |
| 손일을 넘기지 않기 | 12-17 | AI가 할 수 있는 일을 사용자에게 시키지 않는다. |
| 구현 담당 | 12-17 | 맡은 AI가 직접 구현하고 확인한다. `AGENTS.md`에 있는 "Codex가 구현하고 Claude가 검수하는" 절차는 쓰지 않는다. 그 문서의 코드 규칙은 지킨다. |
| 만들고 나서 최적화 | 12-17 | "일단 만들고 최적화". 작업마다 바뀐 부분만 시험하고, 전체 시험은 하루 한 번 한다. |
| 자동 설정 | 12-17 | 설정마다 "자동" 체크를 둔다. 켜면 고른 값과 이유를 보인다. 끄면 사용자가 정한다. 모두 숨기지 않는다. |
| 3D 해석 방식 | 12-17 | 자동 배경 격자와 잘린 경계. 기준은 정확한 답, 공개 벤치마크, OpenFOAM과 CalculiX의 차례다. |
| 작은 특징 지우기 | 12-17, 12-18, 12-23 | 영향은 목표값이 바뀌는 비율로 잰다. 함정 벤치마크를 통과해야 자동으로 지운다. 유동은 추천만 한다. 지운 것은 되살릴 수 있어야 한다. |
| 기구 동역학 | 12-17 | Simscape Multibody의 블록을 하나씩 따라 만든다. 비교 한계는 열마다 상대 1e-6이다. |
| 유압 기본 유체 | 12-18 | Simscape의 기본값 Skydrol LD-4 (961.9 kg/m³). |
| 계획표 | 12-18 | `docs/plan.md`를 GitHub에 둔다. |
| 인수인계 | 12-23 | 작업이 끝날 때마다 인수인계를 고친다. 다음 AI가 그것만 읽고 시작할 수 있어야 한다. |
| 정확도 | 12-23 | 다른 툴과 비슷한 정확도를 보여야 믿을 수 있다. 기능마다 다른 툴과 비교한다. |
| 에이전트와 솔버 | 12-23 | 에이전트가 MCP와 명령줄로 조작한다. 기본 솔버는 비교표를 본 사용자가 바꾼다. |
| CAD 엔진 | 12-23 | OpenCASCADE로 시작하고 나중에 자체 Julia 엔진으로 바꾼다. |
| 화면 | 12-23 | 가볍고, 사용자가 자유롭게 바꿀 수 있어야 한다. 써 보고 불편하면 고친다. |
| 난류 모형 | 12-23 | Realizable k-ε과 벽 법칙이 기본이다. |
| 충돌 | 12-23 | 따로 설치하는 바깥 솔버 OpenCourant를 쓴다. |
| 비교는 빠짐없이 | 12-24 | 빠진 비교까지 모두 한다. 비교에 필요한 설치는 묻지 않는다. |
| 나빠진 것 기록 | 12-24 | 다른 툴보다 느리거나 덜 정확한 것을 모두 적는다 (`docs/accuracy.md`). |
| 기본 예제 | 12-24 | 1D, 구조, CAD, 유동마다 다른 툴의 기본 예제 표를 만들고 안 되는 것을 채운다. 어느 예제가 "기본"인지는 AI가 정했다. |
| 값이 다를 때 | 12-24 | 먼저 만든다. 튜토리얼은 우리에게 없는 솔버를 쓸 수 있고, 격자의 원리도 툴마다 다르다. |
| 조립품 | 12-24 | 먼저 "맞춰 놓고 해석하기"에 쓴다. 움직임은 나중이다. |
| 방의 판정 기준 | 12-26 | 끝까지 푼 풀이 `radiation_room_settled`를 기준으로 쓴다. |

날짜는 모두 2026년, 한국 시간이다.

## 8. 작업 하나의 절차

1. main에서 새 브랜치를 만든다. 분야 문서와 [accuracy.md](accuracy.md)에서 할 일을 고른다.
2. 기준을 먼저 정한다: 정확한 답, 공개 벤치마크, 다른 툴. 합격 한계도 먼저 적는다.
3. 구현하고 시험과 벤치마크를 더한다. 1D 블록의 자세한 절차는 [lanes/README.md](lanes/README.md)에 있다.
4. `test/run_changed.jl`과 정리 규칙 시험 (`test/cleanup.jl`)을 돌린다. [환경 문서](handoff/environment-and-testing.md) 2절의 표에서 더 돌릴 것을 본다.
5. `docs/reports/NNN-*.md`에 결과를 쓴다: 바꾼 것, 비교 값, 돌린 시험, 돌리지 않은 시험, 남은 문제. 불합격은 불합격으로 적는다.
6. 분야 문서와 [accuracy.md](accuracy.md)를 고친다. 상태가 바뀌면 이 문서의 3절과 4절도 고친다.
7. PR을 만든다. 자동 검토의 지적을 읽고, 시험이 통과하면 병합한다.

## 9. 지켜야 할 규칙

- 저장소는 **공개**다. 개인 이메일, 사용자의 절대 경로, API 키를 커밋하지 않는다. 커밋 이메일은 GitHub의 noreply 주소를 쓴다.
- MathWorks의 파일, `.ssc` 본문, 예제 모델과 그 회로, 정답 CSV를 저장소에 넣지 않는다. 식은 우리 기호로 다시 쓴다.
- OpenCourant, hm_reader, h3d, Gmsh의 파일도 넣지 않는다.
- `docs/tasks/`의 명세와 이미 있는 기준값을 결과에 맞춰 고치지 않는다. 기준이 틀렸으면 새 파일로 더하고 까닭을 적는다.
- 합격 한계를 넓혀서 통과시키지 않는다.
- 코드 규칙은 [`AGENTS.md`](../AGENTS.md)에 있다. 주석과 문서는 한국어, 식별자는 영어다. 공개 함수의 설명에는 식을 적는다.
- 정리 규칙 (`test/cleanup.jl`): 모든 `.jl`의 첫 줄은 `#` 주석이다. `if !(`, `== false`, `== true`를 쓰지 않는다. docstring의 첫 줄은 서명이고 `Type{D}`를 쓰지 않는다.
- 사용자에게 보이는 글은 한국어의 짧은 문장으로 쓴다. 사용자는 휴대폰으로도 읽는다.

## 10. 열린 질문

- 사용자가 화면을 써 보고 불편한 점을 아직 말하지 않았다 (2026-12-25에 부탁했다).
- 해석 판정의 안전 기준 1.5는 AI가 고른 처음 값이다. 사용자가 확인하지 않았다.
