# 011 보고서

## 구현한 것

- `packages/NuriCore/src/banded_lu.jl`, `sparsity_pattern.jl`, `finite_difference.jl`에 부분 피벗팅 띠 LU, 결정적 RCM과 띠폭 계산, 열 색칠과 희소 차분을 추가했다.
- `packages/NuriODE/src/ode_problem.jl`, `bdf.jl`, `bdf_history.jl`, `bdf_step_control.jl`에 가변 차수와 희소 구조 옵션, 차수별 오차 제어, 최근 점을 사용하는 재보간을 구현했다.
- `packages/NuriODE/src/bdf_linear_system.jl`과 `bdf_newton.jl`에서 야코비안과 Newton 행렬의 저장 방식을 선택하고 적분 중 작업 배열을 재사용한다. `packages/NuriSystem/src/case_solver.jl`은 BDF 케이스의 `variable_order`를 읽는다.
- `benchmarks/large_stiff_problems.jl`, `bench_ode_large.jl`, `bench_ode_bdf.jl`에 큰 문제의 정확도·구조 검사와 IVP Test Set의 두 설정을 넣었다. `benchmarks/compare/`의 두 스크립트로 작업량·정밀도 CSV를 생성했다.
- `packages/NuriCore/test/banded_lu.jl`, `sparsity_pattern.jl`, `packages/NuriODE/test/sparse_bdf.jl`, `packages/NuriSystem/test/bdf_simulation.jl`에서 명세의 단위 테스트 1~9를 검증한다.

## 테스트 결과

AGENTS.md의 샌드박스 환경 변수와 Julia 1.13.3 실행 파일을 사용했다.

| 실행 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test\runtests.jl` | 2,164개 통과. `test/cleanup.jl` 681개 포함 |
| `& $julia --startup-file=no benchmarks\run.jl` | 107개 통과 |
| `& $julia --startup-file=no bin\nuri.jl run <case.toml>` | 기존 예제 9개 모두 실행. 기존 출력 보존 대상 8개 일치 |
| `& $julia --startup-file=no benchmarks\compare\ivp_work_precision.jl` | `nuri_bdf_ivp_testset.csv`에 가변·고정 각 71행 기록 |
| `& $julia --startup-file=no benchmarks\compare\large_work_precision.jl` | `nuri_bdf_large_problems.csv`에 107행 기록. 모든 크기에서 같은 정확도의 최댓값 1.0 미만 |

수정 전 출력은 `.codex-depot/task011-baseline/`에, 검증 출력은 `.codex-depot/task011-results/`에 저장했다. 벤치마크의 `Test Summary`와 다음 행, `BDF`로 시작하는 행을 제거한 출력은 수정 전과 문자 단위로 같다. 예제 중 `thermal_rc_bdf.toml`의 출력만 가변 차수 기본값으로 달라졌다.

변경 전후를 별도로 실행해 Euler·Heun·RK4의 기록 시각과 상태, 스칼라·벡터 하한의 밀집 차분 야코비안, Prothero–Robinson의 모든 고정 걸음 최종 상태를 비교했다. Float64 값 664개의 비트 패턴이 일치했다. 준비 실행을 마친 뒤 100개 미지수의 열전도 밀집·띠 경로와 MEDAKZO 첫 구간의 걸음 루프에서 작업 메모리 할당량은 각각 0바이트였다.

### 벤치마크 1과 3

Prothero–Robinson의 가장 촘촘한 두 격자 사이의 관측 수렴 차수다. 다섯 차수의 전체 수렴 출력도 기준과 동일했다.

| BDF 차수 | 비강성 | 강성 |
|---:|---:|---:|
| 1 | 0.996826 | 1.002685 |
| 2 | 2.032913 | 1.969257 |
| 3 | 2.994089 | 3.009242 |
| 4 | 4.065718 | 3.928433 |
| 5 | 4.989191 | 5.021311 |

열회로망 RC의 최대 오차는 7.86838×10⁻⁶ K, 연속 상태를 가진 대수 루프의 끝 값 오차는 2.30797×10⁻⁹였다.

### 벤치마크 2

같은 허용 오차에서 MATLAB R2026a `ode15s` NDF 대비 Nuri의 scd 차이다. 평균은 −0.1 이상, 최악은 −2.0 이상이어야 한다.

| 문제 | 가변 차수 평균 | 가변 차수 최악 | 고정 5차 평균 | 고정 5차 최악 |
|---|---:|---:|---:|---:|
| VDPOL | +0.11438 | −1.23024 | +0.40702 | −0.72723 |
| ROBER | +0.12035 | −1.66219 | +0.36841 | −1.59751 |
| HIRES | −0.00464 | −0.71615 | +0.18246 | −0.73579 |

### 벤치마크 4~6

MEDAKZO의 scd는 지정 성분의 절대 오차, 열전도의 scd는 모든 성분의 상대 오차로 계산했다. 평균 차이 기준은 MEDAKZO −0.1, 열전도 −0.3이며 최악 차이 기준은 −2.0이다.

| 문제 | 미지수 | 평균 scd 차이 | 최악 scd 차이 | RCM 후 띠폭 (kl, ku) | 색 수 |
|---|---:|---:|---:|---:|---:|
| MEDAKZO | 400 | −0.00280 | −0.85017 | (2, 2) | 5 |
| 2D 열전도 | 100 | −0.21887 | −1.12502 | (10, 10) | 7 |
| 2D 열전도 | 400 | −0.24213 | −1.14743 | (20, 20) | 7 |
| 2D 열전도 | 900 | −0.24680 | −1.15422 | (30, 30) | 7 |
| 2D 열전도 | 2,500 | −0.24945 | −1.15832 | (50, 50) | 7 |
| 2D 열전도 | 4,900 | −0.25021 | −1.15951 | (70, 70) | 7 |
| 2D 열전도 | 10,000 | −0.25063 | −1.16021 | (100, 100) | 7 |

### 같은 정확도의 시간 비

`large_work_precision.jl`이 출력한 시간 비는 Nuri 시간 / MATLAB `ode15s` 시간이다. Nuri의 scd 범위 안에 있는 MATLAB 점에서 Nuri의 로그 시간을 보간했다. 컴파일을 위한 첫 풀이 뒤 열 번을 재고 양 끝을 뺀 여덟 번의 중앙값을 사용했다.

| 문제 | 미지수 | 비교 점 | 중앙값 | 최댓값 |
|---|---:|---:|---:|---:|
| MEDAKZO | 400 | 40 | 0.2024 | 0.2821 |
| 2D 열전도 | 100 | 9 | 0.1564 | 0.1852 |
| 2D 열전도 | 400 | 9 | 0.1238 | 0.1601 |
| 2D 열전도 | 900 | 9 | 0.1622 | 0.2192 |
| 2D 열전도 | 2,500 | 9 | 0.2328 | 0.2926 |
| 2D 열전도 | 4,900 | 9 | 0.3776 | 0.4652 |
| 2D 열전도 | 10,000 | 9 | 0.5472 | 0.6209 |

## 명세와 다른 점

없음.

## 질문

없음.

## 검수 메모 (Claude, 2026-11-23)

- **직접 실행:** `Pkg.test()` 통과 (패키지 1,459개, 명령행 12개, 정리 규칙 681개). `benchmarks/run.jl` 107개 통과. `Test Summary`와 `BDF` 줄을 뺀 벤치마크 출력이 작업 전과 같다. CLI 출력은 `thermal_rc_bdf.toml`만 달라졌다 (가변 차수 기본값, 명세가 허용).
- **속도 재측정:** 같은 컴퓨터에서 다른 작업 없이 `large_work_precision.jl`을 다시 실행했다. 시간 비 최댓값: MEDAKZO 0.281, 열전도 100: 0.181, 400: 0.157, 900: 0.223, 2,500: 0.312, 4,900: 0.473, 10,000: 0.624. 보고서의 값과 같고, 모든 값이 기준 1.0보다 작다.
- **고친 것:** `packages/NuriCore/test/banded_lu.jl`이 `Random`을 쓰지만 테스트 의존성에 없어 `Pkg.test()`가 실패했다. 샌드박스의 `JULIA_LOAD_PATH`가 표준 라이브러리 전체를 포함해 구현 단계에서는 드러나지 않았다. 루트 `[deps]`와 `NuriCore`의 테스트 대상에 `Random`을 추가했다. `Pkg.add`가 넣은 표준 라이브러리 호환성 항목(`SparseArrays = "1.13.0"`)은 Julia 1.12 지원과 맞지 않아 지웠다.
- **패키지 단독 테스트:** 패키지마다 `Pkg.test()`를 따로 실행해 두 문제를 더 찾아 고쳤다.
  - `NuriODE`의 테스트가 `benchmarks/large_stiff_problems.jl`을 불러오며 `Printf`를 쓴다. `NuriODE`의 테스트 대상에 `Printf`를 추가했다 (이번 작업에서 생긴 문제).
  - `NuriSystem` 테스트는 단독 실행에서 실패했다 (작업 010부터 있던 문제). CLI를 테스트 환경에서 실행해 `NuriHeat`를 찾지 못했고, BDF 연동 테스트가 `NuriHeat`를 직접 불러왔다. CLI 호출에 `--project=$root`를 주었고, 막대 블록의 BDF 연동 테스트를 지우지 않고 `NuriHeat/test/rod_block.jl`로 옮겼다 (`NuriHeat`가 `NuriSystem`에 의존하기 때문이다).
  - 이제 네 패키지의 단독 테스트와 전체 테스트가 모두 통과한다.
- **구조가 가득 찬 경우:** VDPOL과 ROBER에 모든 원소가 있는 `jacobian_pattern`을 주면 밀집 LU 경로를 쓴다. 구조가 없을 때와 걸음 수와 끝 값이 비트 단위로 같았다.
- **추세:** 열전도의 시간 비는 크기와 함께 커진다 (0.16 → 0.62). 2D 격자에서 띠 LU의 분해 비용은 O(N²)이고, ode15s의 일반 희소 LU는 이보다 느리게 커진다. 10,000개보다 훨씬 큰 2D·3D 문제에서는 일반 희소 LU가 필요할 수 있다.
