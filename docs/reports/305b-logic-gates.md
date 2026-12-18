# 305b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/logic_gates.jl`: `CMOSLogicGate` (7가지 논리), `SchmittTrigger`, `LogicOutputStage`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_305b.jl`: 케이스 파일 type `cmos_logic_gate`, `schmitt_trigger`.
- `benchmarks/lib_electrical/logic_gates_fixtures.jl`, `bench_logic_gates.jl`: 시험 모델 L1~L8.
- `packages/NuriNetwork/test/lib_electrical/logic_gates.jl`.

## 테스트 결과

단위 시험 25개 통과. 기준해 상대 오차 (DOPRI5 / BDF): L1~L5, L7, L8 7.9e-11~1.1e-10 / 6.9e-10, L6 0 / 0.

## 명세와 다른 점

- Quadratic 출력 모델이 없다.
- 벤치마크는 전파 지연 1 µs, V_OL 0.1 V를 쓴다 (아래 문제).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 입력 전환 사건에서 같은 사건이 되풀이되어 "step size too small" | 사건 점의 입력 전압이 문턱 바로 앞이라 `settled_mode`가 모드를 되돌림 | `next_mode`로 비트를 뒤집고 (게이트), Schmitt Trigger는 상승 방향 감시 함수 둘로 바꿈 | 해결 |
| 출력이 0 V에 수렴한 뒤 HIGH로 바뀌는 사건에서 DOPRI5·BDF가 멈춤 | 사건 뒤 첫 걸음 추정 (HINIT)이 상태 ≈ 1e-13 V, 기울기 5e6 V/s에서 1e-19 s를 냄 (NuriODE, 작업 폴더 밖) | 벤치마크는 V_OL 0.1 V, 전파 지연 1 µs | 결정 대기 |

## 질문

없음
