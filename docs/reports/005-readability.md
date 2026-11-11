# 005 보고서

## 구현한 것

세 패키지의 주 파일을 `include`와 `export` 중심으로 정리하고, 구현을 명세의 주제별 파일 16개로 분리했다. 각 파일에 한국어 설명을 붙였다.

- NuriCore: 오차·수렴 차수, TOML 케이스, 솔버 등록·요약을 분리했다.
- NuriHeat: 격자, Thomas 풀이, 정상 조립, 시간 적분법, 비정상 풀이, 케이스 연결을 분리했다. 전진 소거·후진 대입, 경계 계수 `3k/dx`, θ 기법 좌변·우변을 설명했다.
- NuriSystem: 인터페이스, 개별 블록, 조립, 실행 순서, ODE 적분법, 시뮬레이션, 케이스 등록을 분리했다. 블록별 메서드를 타입 바로 아래에 배치했다. 중첩 방문 함수와 시뮬레이션 클로저는 명시적 인자와 이름 있는 함수·호출 객체로 바꿨다.
- 테스트·벤치마크: 튜플 사례 반복문을 명시적 사례와 이름 있는 검증 함수로 바꿨다. 격자·시간 단계 반복문, 기준값, 허용 오차를 유지했다. 블록 선도 조립을 `build_first_order_lag`와 `build_mass_spring_damper`로 분리했다.
- 기타: `.gitignore`의 바이너리 확장자 3줄을 제거했다. 미등록 솔버에 대한 `result_summary`의 `ArgumentError`와 정확한 메시지를 검증하는 테스트 1개를 추가했다.

아래 줄 수는 빈 줄과 주석을 포함하며, 새 파일의 정리 전 줄 수는 0이다. 기존 주 파일의 구현은 새 주제 파일로 이동했다.

| 파일 | 정리 전 줄 수 → 정리 후 줄 수 |
| --- | ---: |
| `benchmarks/bench_core_selfcheck.jl` | 8 → 11 |
| `benchmarks/bench_heat1d_steady.jl` | 40 → 65 |
| `benchmarks/bench_heat1d_transient.jl` | 45 → 66 |
| `benchmarks/bench_system_blocks.jl` | 59 → 86 |
| `benchmarks/run.jl` | 12 → 15 |
| `bin/nuri.jl` | 29 → 34 |
| `packages/NuriCore/src/NuriCore.jl` | 113 → 12 |
| `packages/NuriCore/src/case.jl` | 0 → 54 |
| `packages/NuriCore/src/errors.jl` | 0 → 58 |
| `packages/NuriCore/src/registry.jl` | 0 → 80 |
| `packages/NuriCore/test/runtests.jl` | 83 → 112 |
| `packages/NuriHeat/src/NuriHeat.jl` | 203 → 15 |
| `packages/NuriHeat/src/case_solvers.jl` | 0 → 53 |
| `packages/NuriHeat/src/grid.jl` | 0 → 41 |
| `packages/NuriHeat/src/steady.jl` | 0 → 67 |
| `packages/NuriHeat/src/time_integrators.jl` | 0 → 59 |
| `packages/NuriHeat/src/transient.jl` | 0 → 80 |
| `packages/NuriHeat/src/tridiagonal.jl` | 0 → 46 |
| `packages/NuriHeat/test/runtests.jl` | 101 → 104 |
| `packages/NuriSystem/src/NuriSystem.jl` | 257 → 18 |
| `packages/NuriSystem/src/block_interface.jl` | 0 → 96 |
| `packages/NuriSystem/src/block_system.jl` | 0 → 73 |
| `packages/NuriSystem/src/case_solver.jl` | 0 → 101 |
| `packages/NuriSystem/src/execution_order.jl` | 0 → 40 |
| `packages/NuriSystem/src/ode_methods.jl` | 0 → 69 |
| `packages/NuriSystem/src/signal_blocks.jl` | 0 → 180 |
| `packages/NuriSystem/src/simulate.jl` | 0 → 126 |
| `packages/NuriSystem/test/runtests.jl` | 136 → 271 |
| `test/runtests.jl` | 41 → 58 |
| `.gitignore` | 14 → 11 |

## 테스트 결과

명세의 샌드박스 설정만 사용했다. Pkg 명령은 실행하지 않았고 Manifest.toml은 수정하지 않았다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;$ws\packages\NuriSystem;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
```

전체 테스트는 **197개 통과**했다: 패키지 183개, CLI 12개, 벤치마크 실행·출력 확인 2개다. 별도 벤치마크 실행은 **18개 전부 통과**했다. 실행 출력은 `.codex-depot/005-tests.txt`와 `.codex-depot/005-benchmark-after.txt`에 저장했다.

### 출력 동일성 확인

변경 전에 벤치마크를 실행하여 `.codex-depot/005-benchmark-before.txt`에 저장했다. 변경 후 출력과 비교할 때 Julia Test의 시간 측정 요약(`Test Summary:` 이후)만 제외했다. 그 앞의 **이름·숫자 출력 27줄 전체가 순서와 문자 단위로 동일**했다. 수치 계산식의 연산 순서는 유지했다.

CLI 예제의 최초 저장에서는 두 `rod.toml`의 파일명이 겹쳤다. 이를 보완하여, 첫 편집 전에 저장한 `.codex-depot/005-original.json`의 원본 코드를 `.codex-depot/005-baseline-code`에 복원하고 별도 JULIA_LOAD_PATH로 세 예제를 다시 실행했다. 실제 작업 파일을 되돌리거나 git 쓰기 명령을 실행하지 않았다. 각 경로를 구분하여 저장한 아래 원본·수정본 출력은 **파일 바이트 전체가 동일**했다.

| 예제 | 원본 출력 / 수정본 출력 |
| --- | --- |
| `examples/heat1d_steady/rod.toml` | `.codex-depot/005-cli-original-heat1d_steady.txt` / `.codex-depot/005-cli-refactored-heat1d_steady.txt` |
| `examples/heat1d_transient/rod.toml` | `.codex-depot/005-cli-original-heat1d_transient.txt` / `.codex-depot/005-cli-refactored-heat1d_transient.txt` |
| `examples/system/first_order_lag.toml` | `.codex-depot/005-cli-original-system.txt` / `.codex-depot/005-cli-refactored-system.txt` |

동일성 및 정적 검증은 `.codex-depot/validate005.py`의 assert로 확인했다. 패키지별 파일 분할, 소스의 `|| throw`·`&& throw` 부재, 저장소 Julia 파일의 UTF-8/BOM 부재, `.gitignore`의 세 확장자 제거를 함께 검사했다.

### 관측 수렴 차수

| 검증 | 관측 차수 |
| --- | --- |
| 오차 차수 자체 검증 | `[2.0, 2.0]` |
| 균일 열원 정상 해 | `[2.000000000017609, 2.000000000282316, 2.0000000003733778]` |
| 제조 정상 해 | `[2.0013354950084463, 2.000333760419587, 2.0000834331017723]` |
| 열전도 ExplicitEuler | `[1.0075303205155184, 1.0037445753932452, 1.0018671916317619]` |
| 열전도 ImplicitEuler | `[0.9926312057321359, 0.9962958005240868, 0.998142901999104]` |
| 열전도 CrankNicolson | `[2.0000707739278947, 2.000017691305501, 2.000004421967933]` |
| 시공간 열전도 | `[2.000688003950335, 2.0001723307713366, 2.000043108458663]` |
| 일차 지연 Euler | `[1.0118317751664827, 1.0059688550262815, 1.0029956360350054]` |
| 일차 지연 Heun | `[2.0561572588413246, 2.0275584296993725, 2.0136514533984666]` |
| 일차 지연 RK4 | `[4.060220137497033, 4.030082896439898, 4.015030787533469]` |
| 질량·스프링·감쇠계 RK4 | `[3.9547505716124, 3.978981104248712, 3.989875991508043]` |

정리 도중 `case_solver.jl`의 요약 문자열에 이전 포트 변수명이 남아 전체 테스트가 한 번 실패했다. 문자열 보간의 변수명을 수정한 뒤 전체 테스트와 벤치마크를 다시 실행하여 모두 통과했다.

## 명세와 다른 점

기능과 범위의 차이는 없음. 명세의 테스트 수 설명은 보고서 존재 검사 3개를 전제하지만, 실제 시작 코드에는 해당 검사가 루트 테스트의 1개뿐이었다. 그 1개만 제거하고 나머지 검증은 보존했으므로 최종 전체 테스트 수는 197개다.

기존 공개 필드 `SteadyHeat1D.q`는 API 보존을 위해 유지했으며 생성자의 지역 인자는 `source_W_m3`로 풀어 썼다. 미등록 솔버의 결과 요약 오류만 명세대로 변경했다.

## 질문

없음
