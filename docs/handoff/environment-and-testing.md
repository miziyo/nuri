# 환경, 시험, 비교 방법

컴퓨터를 준비하는 법, 시험을 돌리는 법, 다른 툴과 비교하는 법을 모았다 (2026-12-26).
[인수인계 첫 문서](../handoff.md)에서 나눈 문서다. 경로는 저장소 폴더를 기준으로 적었다.

## 1. 컴퓨터 준비

### Julia

- Julia 1.12 이상이 필요하다. main의 `Manifest.toml`은 1.13.4로 만들었다. 1.13.3으로도 돈다.
- 의존성은 Julia 표준 라이브러리뿐이다.
- julialang.org가 막힌 클라우드에서는 conda-forge에서 받는다: `micromamba create -p /tmp/jl -c conda-forge julia`. micromamba는 conda.anaconda.org에서 받는다.

```sh
julia --project=. -e 'using Pkg; Pkg.instantiate()'
julia --project=. -e 'using Pkg; Pkg.precompile()'   # 처음 한 번, 1~9분
julia --project=. bin/nuri.jl solvers                # 확인
```

- main을 합치거나 `packages/NuriGeometry`, `packages/NuriNetwork`를 고친 뒤에는 미리 컴파일을 먼저 끝낸다. 하지 않으면 시험이 멈춘 것처럼 보인다.
- 자주 고치며 돌릴 때는 `julia --pkgimages=no`가 빠르다. 단, 이 옵션으로는 NuriOperations의 "멈추기" 시험이 20초를 넘어 떨어진다.
- 메모리가 15 GB인 컴퓨터에서는 Julia를 4개까지만 함께 돌린다. 넘으면 도는 Julia가 죽는다 (종료 코드 137). 3D 풀이 하나가 6 GB까지 쓴다.

### 함께 쓰는 프로그램 (저장소에 넣지 않는다)

| 프로그램 | 쓰는 곳 | 설치 |
|---|---|---|
| OpenCASCADE | CAD 만들기 | [cad.md](../cad.md) 1절. `NURI_CAD_PYTHON`을 정한다. 판은 `cadquery-ocp-novtk==7.9.3.1.1`이어야 한다 |
| OpenFOAM 1912 | 유동 비교 | Ubuntu: `apt-get install --no-install-recommends openfoam`. `WM_PROJECT_DIR=/usr/share/openfoam` |
| CalculiX | 구조, 열전도 비교 | apt `calculix-ccx` (2.21) 또는 conda-forge `calculix` (2.24) |
| Gmsh | 충돌의 격자, 비교용 격자 | 충돌: `apt-get install gmsh`. 비교용 격자: pip |
| OpenCourant | 충돌 | [crash.md](../crash.md). `NURI_OPENCOURANT_PATH`를 정한다 |
| Firefox와 geckodriver | 화면 시험 | conda-forge. `libegl1`을 넣고 `xvfb-run`으로 돌린다. `-headless`에서는 3D (WebGL)가 되지 않는다 |
| MATLAB과 Simscape | 1D 비교 | 사용자의 PC에만 있다 (4절) |

### 긴 계산

- 클라우드 컨테이너는 쉬는 동안 다시 시작될 수 있다. 그때 배경 계산이 죽는다. 90초~2분마다 상태를 저장하고 이어 푼다.
- 한 명령의 시간이 제한된 환경에서는 `nohup … &`로 띄운다.
- 멈춘 듯하면 `kill -USR1 <PID>`를 보낸다. Julia가 지금 도는 줄을 적는다.
- 끝낼 때는 PID를 적어 `kill`한다. `pkill -f`는 자기 명령줄에도 맞아 자기를 띄운 셸까지 죽인다.

## 2. 시험

### 작업마다 (수 분)

```sh
julia --project=. test/run_changed.jl          # 바뀐 부분만
julia --project=. test/run_changed.jl --plan   # 고른 목록만
julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'   # 정리 규칙. run_changed.jl이 고르지 않는다
```

바뀐 것에 따라 더 돌린다:

| 바꾼 것 | 더 돌릴 것 |
|---|---|
| 1D 블록 등록, 케이스 키 | `julia --project=. -e 'using Pkg; Pkg.test("NuriDiagram")'`. 빠뜨리면 화면이 켜지지 않을 수 있다 |
| 새 1D 블록 | `docs/simscape-inventory.csv`의 `benchmark` 칸을 채운다. Simscape와 1e-5 넘게 다르면 `benchmarks/compare/comparison_coverage.jl`의 `STILL_DIFFERENT`에 더한다 |
| 솔버의 케이스 키 | `packages/NuriOperations/src/schema_*.jl`, NuriOperations 시험 |
| 유동, 구조의 솔버 | 관련된 `benchmarks/long_*.jl` 모두. 단위 시험이 통과해도 긴 벤치마크에서 떨어진 적이 있다 |
| 1D의 선형 풀이 (`linearized_solve.jl`) | Simscape 예제 가운데 유체 예제의 시간도 잰다 ([simscape-examples.md](../simscape-examples.md)) |
| CAD | `benchmarks/bench_cad_tool_tutorials.jl`, `bench_cad_tutorials.jl`, `bench_cad_assembly.jl` |
| 화면 | Firefox로도 시험한다. 사용자가 Windows 11의 Firefox를 쓴다 |

### 전체 시험

전체 시험과 벤치마크는 CPU 4개에서 약 3시간 걸린다. 지금까지는 이 프로젝트의 예약 작업이 매일 새벽 2시 43분 (한국 시간)에 돌렸다. 프로젝트 밖에서 이어서 하는 AI는 직접 돌려야 한다.

`test/runtests.jl`을 한 번에 돌리면 2시간이 넘는다. 17~18갈래로 나누고 `xargs -P 4`로 4개씩 돌린다:

1. NuriNetwork가 아닌 패키지. NuriSystem은 `using NuriNetwork`를 먼저 한다. NuriFlow3D는 `using NuriNetwork` 없이 돌린다.
2. NuriNetwork의 공통 시험. `two_phase_pipe_converters.jl`까지와 `pipe_il.jl`부터의 둘로 나눈다. 파일들이 도움 함수를 나눠 쓴다. 다른 자리에서 자르면 `UndefVarError`가 난다.
   - `sparse_network.jl`은 `assembly.jl`, `dependent_states.jl`, `mechanisms.jl` 뒤에 돌린다. 혼자 45분~1시간 반 걸린다.
   - `magnetic.jl`은 `sparse_network.jl` 뒤에 돌린다.
   - `gear_backlash.jl`은 `gear_losses.jl`, `gear_load_efficiency.jl` 뒤에, `recording.jl`은 `synchronizer.jl` 뒤에 돌린다.
3. 1D 작업 폴더 4개 (`lib_driveline`, `lib_electrical`, `lib_fluid_valves`, `lib_fluid_systems`). `lib_fluid_systems`가 54분으로 가장 길다.
4. `test/runtests.jl`의 나머지 (명령행, 정리 규칙).
5. `benchmarks/run.jl`이 도는 벤치마크. `bench_solid3d_*`의 볼트와 흔들기는 1시간까지 걸린다.

요령:

- 오래 걸리는 갈래를 먼저 시작한다.
- 판정은 기록에서 `Test Failed`와 `Error During Test`를 찾아서 한다.
- 갈래의 스크립트는 저장소 밖에 두고 끝에 `exit(0)`을 적는다. 적지 않으면 요약을 낸 뒤에 끝나지 않을 때가 있다.
- NuriHeat의 명령행 시험은 `JULIA_LOAD_PATH`에 `packages/*`를 넣어야 통과한다.
- CAD 시험은 `NURI_CAD_PYTHON`이 있어야 돈다. 충돌 벤치마크는 OpenCourant와 Gmsh가 없으면 건너뛴다.
- 1D 벤치마크 하나를 따로 돌릴 때는 `using NuriCore`와 `benchmarks/integrated_cubic_loop.jl`을 먼저 읽는다.
- 시험이 도는 폴더의 소스, `bin/`, `Project.toml`을 고치지 않는다. `git worktree`로 폴더를 따로 만든다.
- 실패의 원인이 된 커밋은 `git worktree`로 앞뒤 커밋을 받아 그 벤치마크만 돌려 찾는다.

**마지막 전체 시험 (2026-12-26, 커밋 `f9bf680`):** 시험은 모두 통과했다. 벤치마크 286개 파일 가운데 4개가 떨어졌다: `bench_system_level_two_phase`, `bench_system_level_moist_air`, `bench_heat_exchanger_tl_ma`, `bench_moist_air_pipe_converters`. PR 476이 고쳤고, 네 개 모두 커밋 `b88de809`에서 다시 돌려 통과했다. 그 뒤 PR 493은 1D 벤치마크 251개와 1D 시험을, PR 494는 1D 시험을 통과했다. 3D까지 넣은 전체 시험은 `f9bf680` 뒤로 돌리지 않았다.

## 3. 다른 툴과 비교하기

- 기준의 차례: 정확한 답, 공개된 벤치마크, 그다음 OpenFOAM, CalculiX, Simscape.
- 값이 다르면 경계 조건, 모형, 칸이 같은지 먼저 본다. 어느 쪽이 틀렸는지는 정확한 답이 있는 문제로 가린다. 다른 툴이 틀린 적이 여러 번 있었다.
- 시간은 최신 main과 번갈아 잰다 ([timing-method.md](../timing-method.md)). 다른 계산과 함께 돌린 값은 그렇게 적는다.
- 사건이 있는 1D 풀이는 허용 오차를 2e-16만 바꿔도 오차가 몇 배 바뀔 수 있다. 허용 오차를 조금씩 바꾼 풀이 수백 개의 가운데 값으로 비교한다.
- 합격 한계를 넓히는 것은 고침이 아니다.
- 결과는 [accuracy.md](../accuracy.md) 한곳에 모은다. 새로 느려지거나 덜 정확해진 것도 여기에 적는다.

OpenFOAM:

- **conda-forge의 2412를 쓰지 않는다.** `simpleFoam`, `pisoFoam`, `interFoam`의 점성력이 틀렸다 (`interFoam`은 약 34 % 크다). `floatingObject`만 2412로 풀었다.
- Ubuntu의 1912는 function object를 켜면 멈춘다. `benchmarks/openfoam/patch_values.jl`로 결과를 뽑는다. `wallHeatFlux`도 1912에서 죽는다.
- 튜토리얼 파일은 `apt-get download openfoam-examples`로 받고 `dpkg-deb -x`로 푼다.
- `buoyantSimpleFoam`은 2D 관에서 발산한다. `rhoSimpleFoam`을 쓴다. 이 풀이는 온도가 정해지기 전에 멈출 수 있다. 열의 균형과 난류 에너지의 평균이 정해졌는지 본다.
- 벽 법칙을 쓰면 칸을 줄여도 한 값으로 모이지 않는다. 벽 옆 칸의 y+를 30쯤에 두고 나머지만 나눈다.

CalculiX:

- 비정상 열전도에서는 `*AMPLITUDE`를 준다. 없으면 하중을 서서히 올린다.
- 도는 물체는 `OMP_NUM_THREADS=1`로 푼다.
- 소성은 C3D20R 요소와 0.01의 하중 단계를 쓴다.
- `*DLOAD`는 면과 함께 돈다. Nuri의 압력은 돌지 않는다. 견줄 때는 `*CLOAD`를 쓴다.

## 4. MATLAB과 Simscape (사용자의 PC)

- 1D 블록의 비교 기록 (CSV)은 `benchmarks/data/`에 있다. 그래서 이미 있는 비교는 MATLAB 없이 돈다.
- 새 기록은 MATLAB과 Simscape가 있는 PC에서만 만든다. 돌릴 식을 `benchmarks/matlab/queue/<작업 폴더>.txt`에 한 줄씩 넣고, PC에서 `benchmarks/matlab/run_queue.m`을 한 번 돌린다.
- `lib_*` 벤치마크는 기록이 없으면 비교를 건너뛰고 통과한다. 출력에 `simscape=` 숫자가 찍히는지 본다.
- PC의 작업 폴더 이름은 `julia`다. MathWorks 자료는 그 안의 `local/`에만 둔다. git이 무시한다.
- MATLAB 규칙:
  - `sim(model, 'TimeOut', 60)`처럼 시간 제한을 60~120초로 준다.
  - Simscape 풀이기 설정에서 RelTol × 일관성 계수를 1e-14 이상으로 둔다.
  - MATLAB을 닫으면 그 세션이 임시 폴더에 남긴 `.dmr` 파일을 지운다 (2026-12-15 사용자 요청. 230 GB가 쌓인 적이 있다).
- 원본을 읽을 수 없는 블록 (`.sscp`, 암호화): Electrical, Driveline의 변속기, Torque Converter, Air Spring, Bearing, 잡음 원천, Belt Pulley, Piston, Motor & Drive, Dog Clutch, Fluids의 관 다수. MathWorks의 블록 문서에 있는 식으로 만들고 기록과 비교해 확인한다.
- 문서에 없는 식은 기록의 값에서 거꾸로 셈해 찾는다. 예: 유량에서 면적, 열림, 지연을 차례로 구한다. 열교환기는 C_r, NTU, ε를 하나씩 구한다 (`docs/reports/256-*.md`).
- PC 브랜치의 `benchmarks/matlab` 폴더를 통째로 checkout하지 않는다. 다른 파일이 옛것으로 돌아간다. 파일 이름을 적어 가져온다.

## 5. git

- 커밋을 합칠 때 `git reset --soft origin/main`을 쓰지 않는다. main이 나아갔으면 남의 문서가 되돌아간다. rebase를 쓴다.
- 보고서 번호는 병합 직전에 main의 `docs/reports/`에서 다시 본다. 여러 작업의 번호가 겹친 적이 있다.
- 저장소의 파일은 모두 LF 줄 끝이다. Windows의 git은 받을 때 CRLF로 바꿀 수 있다. 커밋에 CRLF를 넣지 않는다.
- 이 저장소에는 자동 검토 (Codex)가 있다. PR을 검토 준비로 바꾸면 2~3분 뒤 지적이 달린다. 읽고 나서 병합한다.
