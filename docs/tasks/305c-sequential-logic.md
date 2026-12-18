# 305c Electrical 순차 논리 (D Flip-Flop, D Latch, S-R Latch)

| Simscape 블록 | Nuri | 포트 | 진리표 |
|---|---|---|---|
| D Flip-Flop | `DFlipFlop(edge=:falling / :rising)` | D, Clk, Q, !Q | 활성 클록 가장자리에서 Qₙ = Dₙ, 그 밖에 Qₙ₋₁ |
| D Latch | `DLatch` | D, E, Q, !Q | E = 1이면 Qₙ = Dₙ, E = 0이면 Qₙ₋₁ |
| S-R Latch | `SRLatch` | S, R, Q | 00 → Qₙ₋₁, 01 → 0, 10 → 1, 11 → 0 |

입력·출력 단은 305b와 같다 (Linear 출력 모델): 입력 논리 값은 v > (V_IL + V_IH)/2, 입력 용량 C_in, 출력은
V_OH/V_OL 원천 + R_out, 출력 용량 C_out = t_pd/R_out. !Q는 같은 출력 단을 하나 더 둔다.

## 기억 (Q)을 두는 방법

회로망은 도함수를 계산할 때마다 (거절될 걸음의 시험 점 포함) 부품 모드를 정리한다. Q를 입력 전압에서 다시
계산하면 시험 점이 Q를 미리 바꾼다. 그래서 모드에 입력마다 "확정된 논리 값"과 Q를 두고, 실제 사건
(`next_mode`)에서만 바꾼다. 시작 정리 (`settled_mode`)는 시작 표시 비트가 있을 때 한 번만 입력 전압에서 값을 정한다.

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 가정:
- D Flip-Flop의 처음 Q (Initial Targets "Output logic") 기본값은 문서에 없어 Low로 둔다.
- D Latch는 처음 E가 1이면 처음 Q = D (문서: 처음 값은 E가 0일 때만 쓴다). 출력 축전기는 처음 출력 수준에서
  시작해 RC로 바뀐다.

빠진 선택지: Quadratic 출력 모델, D Flip-Flop의 Invalid 포트 (설정·유지 시간 검사).

## 시험 모델 (`benchmarks/lib_electrical/sequential_logic_fixtures.jl`)

S1 D Flip-Flop 하강, S2 상승, S3 D Latch, S4 S-R Latch. 입력은 사인 원천 둘 (입력 용량 0)이라 전환 시각과
출력이 닫힌 식이다. 전파 지연 1 µs, V_OL 0.1 V (docs/problems/305b-logic-gates.md).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과 (Q, !Q)가 닫힌 식 기준해와 상대 오차 1e-8 안에 든다.
- 단위 시험: 진리표, 모드 전환, 시작 정리, 케이스 파일 등록, 기준해에서 Q가 3번 넘게 바뀜.
