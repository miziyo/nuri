# 010 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriCore/src/NuriCore.jl`, `lu_factorization.jl` | 부분 피벗팅 Doolittle 분해와 재사용 풀이를 구현하고 공개했다. |
| `packages/NuriCore/src/finite_difference.jl` | 전진 차분에 스칼라·성분별 하한과 작업 배열을 재사용하는 내부 호출을 추가했다. |
| `packages/NuriODE/src/NuriODE.jl`, `ode_problem.jl` | 적분 문제, 방법, 결과와 통계 타입을 정의하고 공개했다. |
| `packages/NuriODE/src/bdf_coefficients.jl`, `bdf_history.jl`, `bdf_start.jl` | 라그랑주 미분·예측 계수, 과거 값 재보간과 시작 간격을 계산한다. |
| `packages/NuriODE/src/bdf_newton.jl`, `bdf.jl`, `bdf_fixed_step.jl` | 단순 Newton 반복, 오차에 따른 간격 조절과 등간격 차수 검증을 구현했다. Newton과 재보간 작업 배열은 풀이 안에서 재사용한다. |
| `packages/NuriSystem/src/NuriSystem.jl`, `ode_methods.jl`, `simulate.jl`, `simulate_bdf.jl` | `ODEMethod`를 다시 내보내고, BDF 상태를 한 시뮬레이션 안에서 유지하며 매크로 시각마다 정확히 도착하도록 연결했다. 시작 간격의 시험점도 첫 매크로 구간 안에서 평가한다. |
| `packages/NuriSystem/src/case_solver.jl`, `examples/system/thermal_rc_bdf.toml` | 케이스 파일에 BDF 선택과 옵션을 연결하고 열회로 예제를 추가했다. |
| `packages/NuriCore/test/runtests.jl`, `finite_difference.jl`, `lu_factorization.jl` | 분해 재사용과 오류 처리, 전진 차분의 평가점 및 기본 간격의 비트 동일성을 검사했다. |
| `packages/NuriODE/test/runtests.jl`, `packages/NuriSystem/test/runtests.jl`, `bdf_simulation.jl`, `test/runtests.jl` | 계수, 재보간, 적분 정확도, 통계, 오류, 연동 해석과 API·CLI를 검사했다. |
| `benchmarks/run.jl`, `bench_system_algebraic_loop.jl`, `integrated_cubic_loop.jl` | 기존 적분형 대수 루프의 회로 생성 함수를 두 벤치마크에서 공유했다. |
| `benchmarks/bench_ode_bdf.jl`, `ivp_testset_problems.jl` | Prothero–Robinson, IVP Test Set 및 블록 시스템의 수치 기준을 검사했다. |
| `benchmarks/compare/ivp_work_precision.jl`, `benchmarks/data/nuri_bdf_ivp_testset.csv` | 정확도, 작업량과 반복 실행 시간을 71개 허용 오차 조합에 대해 기록했다. |

## 테스트 결과

AGENTS.md의 샌드박스 환경으로 Julia 1.13.3에서 실행했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\ivp_work_precision.jl
& $julia --startup-file=no bin\nuri.jl run <case.toml>
```

- 전체 테스트 1,509개 통과. 패키지 테스트는 878개, `test/cleanup.jl` 검사는 607개였다.
- 벤치마크 73개 통과. `Test Summary` 머리글과 바로 다음 행, `BDF`로 시작하는 행을 제거한 표준 출력이 기준선과 문자 단위로 일치했다.
- 기존 예제 8개의 CLI가 모두 종료 코드 0을 반환했다. 표준 출력과 표준 오류가 각각 기준선과 바이트 단위로 일치했다. 비교에 사용한 기록은 `.codex-depot/task-010-baseline/`과 `.codex-depot/task-010-verified/`에 있다.
- 작업량·정밀도 스크립트가 CSV를 생성했다. VDPOL 25행, ROBER 25행, HIRES 21행의 상대·절대 허용 오차가 각각 MATLAB NDF CSV의 값과 일치했다.

### 벤치마크 1 · 관측 수렴 차수

간격 0.1, 0.05, 0.025, 0.0125 s의 인접한 오차 쌍에서 차수를 계산했다. 비강성 문제는 세 값 모두, 강성 문제는 마지막 값이 각각의 허용 범위에 들었다.

| BDF 차수 | 비강성 (λ = −1) | 강성 (λ = −10⁴) |
|---:|---|---|
| 1 | 0.988, 0.994, 0.997 | 1.010, 1.005, 1.003 |
| 2 | 2.111, 2.062, 2.033 | 1.861, 1.936, 1.969 |
| 3 | 2.969, 2.987, 2.994 | 3.029, 3.017, 3.009 |
| 4 | 4.176, 4.115, 4.066 | 3.613, 3.843, 3.928 |
| 5 | 4.928, 4.973, 4.989 | 5.040, 5.027, 5.021 |

### 벤치마크 2 · MATLAB ode15s NDF 대비 scd

세 문제 모두 평균 차이 −0.1 이상과 최악 차이 −2.0 이상 기준을 충족했다.

| 문제 | 평균 scd 차이 | 최악 scd 차이 | 대표 허용 오차에서의 Nuri scd / 수락 단계 수 |
|---|---:|---:|---|
| VDPOL | +0.31935 | −0.87197 | 3.4175 / 774, 7.0068 / 1,927, 8.4787 / 5,629 |
| ROBER | +0.13111 | −1.60544 | 1.1545 / 446, 4.5789 / 975, 6.4854 / 2,747 |
| HIRES | +0.19041 | −0.59978 | 2.8176 / 177, 4.3620 / 281, 6.7677 / 740 |

대표 상대 허용 오차는 VDPOL과 ROBER에서 10⁻⁴, 10⁻⁷, 10⁻¹⁰ 순서다. HIRES는 첫 값이 10⁻⁵다.

### 벤치마크 3 · 블록 시스템

| 문제 | 측정 오차 | 합격 기준 |
|---|---:|---:|
| 열회로 RC, 기록 격자의 최대 온도 오차 | 4.24379×10⁻⁶ K | < 10⁻⁴ K |
| 적분형 대수 루프, 끝 시각 상태 오차 | 1.18504×10⁻⁸ | < 10⁻⁶ |

### 작업량·정밀도 CSV · 같은 허용 오차에서의 시간 비

시간 비는 동일한 상대·절대 허용 오차에서 Nuri 실행 시간 [s]을 MATLAB R2026a ode15s NDF 시간 [s]으로 나눈 값이다. Nuri는 준비 실행 1회 뒤 10회를 재고 최솟값과 최댓값을 뺀 8개의 중앙값을 사용했다. MATLAB은 제공된 CSV의 `timeit` 중앙값을 사용했다. 시간 비는 두 측정 방식으로 얻은 참고값이다.

| 문제 | 첫 rtol | rtol = 10⁻⁷ | rtol = 10⁻¹⁰ | 전체 격자 중앙값 | 최솟값–최댓값 |
|---|---:|---:|---:|---:|---:|
| VDPOL | 0.02682 | 0.04126 | 0.04435 | 0.03682 | 0.02682–0.04800 |
| ROBER | 0.04386 | 0.04635 | 0.05253 | 0.04845 | 0.04135–0.05645 |
| HIRES | 0.08532 | 0.08681 | 0.08008 | 0.08467 | 0.07257–0.09827 |

## 명세와 다른 점

없음

## 질문

없음

## 검수 메모 (검수 에이전트, 2026-11-23)

- 구현 모델: Codex CLI `gpt-6.2-sol`.
- 샌드박스 밖에서 `Pkg.test()`, `benchmarks/run.jl`, CLI를 다시 실행했다. 테스트 1509개와 벤치마크 73개가 통과했다.
- `BDF` 줄을 뺀 벤치마크 출력과 기존 예제 8개의 CLI 출력은 작업 전 기준선과 문자 단위로 같다.
- 벤치마크 1의 관측 차수는 검수 시제품과 같다. 벤치마크 2의 평균 scd 차이(+0.319, +0.131, +0.190)는 시제품 값(+0.33, +0.11, +0.19)과 맞는다.
- 검수 수정 1: 새 벤치마크가 표준 라이브러리 `Printf`를 쓰는데 루트 의존성에 없었다. 샌드박스는 `@stdlib`을 불러오므로 통과했지만, `Pkg.test()` 안에서 벤치마크 실행기를 다시 돌리면 실패했다. 루트 `Project.toml`의 `[deps]`에 `Printf`를 추가했다.
- 검수 수정 2: `bdf.jl`의 오차 추정 변수 이름 `error`가 Julia 기본 함수 `error`를 가렸다. `error_estimate`로 바꿨다. 결과는 바뀌지 않았다.
