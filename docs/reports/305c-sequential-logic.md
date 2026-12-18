# 305c 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/sequential_logic.jl`: `DFlipFlop`, `DLatch`, `SRLatch`, `sequential_next_q`.
- `logic_gates.jl`의 입력·출력 단 도우미를 출력 여러 개로 넓힘 (305b 동작은 같음).
- `case_registry_305c.jl`: 케이스 파일 type `d_flip_flop`, `d_latch`, `sr_latch`.
- `benchmarks/lib_electrical/sequential_logic_fixtures.jl`, `bench_sequential_logic.jl`: 시험 모델 S1~S4.
- `packages/NuriNetwork/test/lib_electrical/sequential_logic.jl`.

## 테스트 결과

단위 시험 32개 통과. 기준해 상대 오차 (DOPRI5 / BDF): S1 7.4e-11 / 3.4e-10, S2 1.1e-10 / 3.4e-10,
S3 3.5e-12 / 1.8e-10, S4 7.9e-11 / 6.9e-10.

## 명세와 다른 점

- Quadratic 출력 모델, D Flip-Flop Invalid 포트 (설정·유지 시간)가 없다.
- 한 적분 걸음 안에서 같은 입력이 문턱을 두 번 지나면 사건을 놓친다 (사건 검출의 한계).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Q를 입력 전압에서 다시 정하면 거절된 걸음의 시험 점이 Q를 미리 바꿀 수 있음 | 회로망이 도함수 계산마다 모드를 정리함 | 모드에 확정 입력 값과 Q를 두고 실제 사건에서만 바꿈 | 해결 |
| 처음 기준해에서 D Flip-Flop Q가 1~2번만 바뀜 | D 2.5 kHz, Clk 1.5 kHz에서 표본 값이 겹침 | 플립플롭 Clk를 3.7 kHz로 바꿈 (Q 4번 바뀜) | 해결 |

## 질문

없음
