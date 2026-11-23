# 009 보고서

## 구현한 것

| 파일 | 구현 내용 |
|---|---|
| `packages/NuriCore/src/finite_difference.jl`, `packages/NuriCore/src/NuriCore.jl` | 입력 벡터를 보존하는 전진 차분 야코비안을 구현하고 공개했다. |
| `packages/NuriSystem/src/execution_order.jl`, `packages/NuriSystem/src/NuriSystem.jl` | Tarjan 알고리즘으로 직접 전달 의존 그래프의 강결합 성분을 구한다. 원천 묶음이 먼저 오고, 묶음 안에서는 블록 번호가 오름차순이다. |
| `packages/NuriSystem/src/algebraic_loop.jl`, `packages/NuriSystem/src/simulate.jl` | 묶음 내부 연결을 블록 번호와 입력 포트 순서대로 찢기 변수로 잡는다. 기존 Newton 풀이로 `r(z) = z - s(z) = 0`을 풀고 수렴한 값으로 출력을 다시 계산한다. |
| `packages/NuriSystem/src/signal_blocks.jl`, `packages/NuriSystem/src/case_solver.jl`, `examples/system/algebraic_loop.toml` | `Product`와 TOML 블록 종류 `product`를 추가했다. 비선형 루프 예제를 Julia API와 CLI에서 실행할 수 있다. |
| `packages/NuriCore/test/finite_difference.jl`, `packages/NuriSystem/test/algebraic_loop.jl`, 각 패키지와 루트의 `test/runtests.jl` | 차분 간격, 평가 순서, 찢기 변수 순서, 매 호출의 영벡터 초기값, 오류 메시지, API와 CLI의 예제 실행을 검사한다. |
| `benchmarks/bench_system_algebraic_loop.jl` | 선형·비선형 해석해, 복사 열수지 제조해, 상태가 있는 계의 RK4 수렴 차수를 검사한다. |

야코비안은 현재 반복에서 이미 계산한 잔차를 기준값으로 쓴다. 각 좌표를
`sqrt(eps(Float64)) * max(abs(x[j]), 1)`만큼 교란한다. Newton의 초기값은
풀이마다 새 영벡터다. 수렴 실패와 특이 야코비안 오류에는 루프 블록 이름을
묶음 순서대로 붙인다.

## 테스트 결과

`AGENTS.md`의 Julia 1.13.3 실행 파일, `JULIA_DEPOT_PATH`와
`JULIA_LOAD_PATH`를 사용했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no bin\nuri.jl run examples\system\algebraic_loop.toml
```

| 검증 | 결과 |
|---|---|
| 전체 테스트 | 1,282개 통과. 패키지 검증 773개, `test/cleanup.jl` 검사 487개, CLI·벤치마크 실행 검사 22개다. |
| 벤치마크 실행기 | 55개 통과. 새 대수 루프 기준 검사는 8개다. |
| 새 CLI 예제 | 종료 코드 0. `x:1 = 2.0`, `square:1 = 4.0`을 출력했다. |

### 기준 출력 비교

소스 변경 전에 벤치마크와 기존 예제 7개의 CLI 출력을
`.codex-depot/task-009-baseline/`에 저장했다. 최종 출력과 비교 결과는
`.codex-depot/task-009-after/`에 있다.

벤치마크 양쪽에서 자동 `Test Summary` 머리글과 바로 다음 행을 제외하고,
최종 출력에서 `Algebraic loop`로 시작하는 새 7줄을 제외했다. 남은 출력은 줄 순서와
공백까지 문자 단위로 일치했다. CLI 예제 7개는 표준 출력과 표준 오류가 각각 바이트
단위로 일치했다. 기존 시스템 예제 5개의 시간 벡터와 모든 출력 포트의 전체
`Float64` 궤적 15,552바이트도 일치했다.

### 벤치마크 1–3

세 벤치마크는 모두 `RK4()`, `t_end = 1.0`, `n_steps = 1`의 마지막 출력을 썼다.

| 벤치마크와 신호 | 기준값 | 수치값 | 절대 오차 | 허용 오차 |
|---|---:|---:|---:|---:|
| 1. 선형 루프 이득 출력 [무차원] | 2.4 | 2.4 | 0.0 | < 1e-12 |
| 1. 선형 루프 합산 출력 [무차원] | 0.6 | 0.6000000000000001 | 1.1102230246251565e-16 | < 1e-12 |
| 2. 비선형 루프의 양의 근 [무차원] | 2.0 | 2.0 | 0.0 | < 1e-12 |
| 3. 복사 열회로망 판 온도 [K] | 400.0 | 400.0 | 0.0 | < 1e-9 |

### 벤치마크 4

종료 시각은 `log(2) + 1.125 = 1.8181471805599454 s`다.
기준 상태 `x = 0.625`와 기준 출력 `y = 0.5`는 무차원이다.
관측 차수는 이전 행과 현재 행의 시간 간격 및 오차 비에서 구했다.

| 단계 수 | 수치 상태 x | x 절대 오차 | x 관측 차수 | 수치 출력 y | y 절대 오차 | y 관측 차수 |
|---:|---:|---:|---:|---:|---:|---:|
| 5 | 0.6250134499695692 | 1.3449969569201414e-5 | — | 0.5000076856462657 | 7.68564626574264e-6 | — |
| 10 | 0.625000787886461 | 7.878864609622838e-7 | 4.0934713545527455 | 0.5000004502206611 | 4.5022066108568737e-7 | 4.093462407269291 |
| 20 | 0.6250000475703822 | 4.757038218894394e-8 | 4.049852222554926 | 0.5000000271830749 | 2.7183074902126236e-8 | 4.049851699458162 |
| 40 | 0.6250000029207573 | 2.9207573026823752e-9 | 4.025649227213827 | 0.5000000016690042 | 1.6690041571010283e-9 | 4.02564920725318 |

관측 차수 6개가 모두 `[3.9, 4.15]`에 들었고, 40단계에서 두 절대 오차가
모두 `1e-8` 미만이었다.

## 명세와 다른 점

없음.

## 질문

없음.


## 검수 메모 (검수 에이전트, 2026-11-23)

- 구현 모델: Codex CLI `gpt-6.2-sol`.
- 샌드박스 밖에서 `Pkg.test()`와 `benchmarks/run.jl`을 다시 실행했다. 테스트 1282개와 벤치마크 55개가 통과했다.
- `Algebraic loop` 줄을 뺀 벤치마크 출력과 기존 예제 7개의 CLI 출력은 작업 전 기준선과 문자 단위로 같다.
- 벤치마크 4의 오차는 검수 시제품 값과 비트 단위로 같다.
- 검수 수정 1: `evaluate_outputs!`의 `isa AlgebraicLoop` 분기를 `evaluate_group!`의 다중 디스패치로 바꿨다 (AGENTS.md 규칙).
- 검수 수정 2: 루프 야코비안이 재사용하는 기준 잔차가 같은 점의 값인지 확인한다. 점이 다르면 잔차를 다시 계산한다. 그래서 Newton 함수의 호출 순서에 기대지 않는다.
- 두 수정 뒤에도 벤치마크 출력은 수정 전과 같다.
- 검수 수정 3 (명세와 다른 점): 명세는 특이 야코비안의 `ArgumentError`에만 루프 이름을 붙이라고 했다. 그러면 `Gain(Inf)` 자기 루프 같은 다른 오류에는 이름이 없고, 오류 문장을 앞부분으로 비교하는 검사도 깨지기 쉽다. 그래서 루프 풀이 중의 모든 `ArgumentError`와 `ConvergenceError`에 루프 이름을 붙이도록 바꿨다. 해당 테스트와 `simulate` docstring도 고쳤다. 다시 실행한 테스트, 벤치마크, CLI 비교는 모두 같은 결과다.
