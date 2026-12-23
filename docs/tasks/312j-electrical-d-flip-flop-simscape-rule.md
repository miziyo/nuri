# 312j: D Flip-Flop Simscape 전환 규칙

식 출처: PC 측정 docs/problems/312i-pc-latch-probe.md 2절과 PC 스크립트 benchmarks/matlab/lib_electrical_312i_dff_rule.py
(기록에서 찾은 규칙, 블록 원본은 열지 않음).

## 규칙 (`DFlipFlop(; edge_rule=:simscape)`, 기본)

V_th = (V_IL + V_IH)/2. 블록이 기준 전압 C₀ (클록), D₀ (D)을 붙잡는다.

1. 시작: C₀ = D₀ = 0. t = 0에 클록이나 D가 V_th 이상이면 둘 다 그때 값이다 (활성 에지 아님).
2. 클록이 C₀ ± V_th에, 또는 D가 D₀ ± V_th에 닿으면 사건이다. 보통 사건은 C₀, D₀를 지금 값으로 바꾼다.
3. 활성 에지 (falling: 클록이 C₀ − V_th로 내려가고 C₀ ≥ V_th, 새 클록 ≤ V_th; rising은 반대)는 C₀만 바꾼다.
   - 클록이 그 전압 (활성 전압)으로 되돌아오면 D₀를 그때의 D로 바꾼다.
   - 되돌아오기를 기다리는 동안에는 에지와 같은 방향의 클록 사건이 없다 (PC 보고 2절에 나중에 더한 조건).
   - 기다리는 동안 D 사건은 보통 사건이다.
4. 활성 에지에서 유지 시간 t_hold 뒤의 D로 Q = (D > V_th)다. 저장 값 f(D)가 0.5 이하면 낮음.
5. 출력 지연은 C_out = (t_pd − t_hold)/R_out이다. 기본 t_hold는 min(5 ns, t_pd)다
   (PC 기록 sine의 Q 지연을 맞추면 5 ns. hold50 기록은 50 ns).
6. 여유: 문턱을 1e-9 V 넘어야 사건이다 (극값에서 겨우 닿는 경우를 사건으로 보지 않음). 활성 에지의 V_th 비교와
   되돌아옴은 1e-6 V 여유를 둔다 (PC 스크립트와 같은 값).

## 구현

- 모드 = 붙잡은 값 기록 (`EEFlipFlopRecord`)의 번호다. 기록은 부품의 `memory` 벡터에 쌓이고, 사건 (`next_mode`)마다 새
  기록을 더한다. 시험 점에서 생긴 기록은 쓰이지 않을 뿐 해가 없다.
- 감시 함수 7개, 모두 상승 방향: 클록 올라감, 클록 내려감, D 올라감, D 내려감, 되돌아옴, 유지 시간, 시작.
  시작 기록에서는 시작 감시 함수만 양수다 (t = 0의 클록 높음을 에지로 보지 않게).
- `edge_rule=:threshold`: 예전 모델 (클록이 V_th를 지나는 순간 Q = D, 유지 시간 없음).

## 검증

- 기준해 (sequential_logic_fixtures.jl `flip_flop_rule_switches`): 입력 함수의 감시 값을 표본 (t_end/400000)으로 보고
  이분법으로 사건 시각을 찾는다. 출력은 구간마다 지수 함수다.
- 173 S1·S2 (305c 시험 모델): Simscape 기록 (CSV를 이 PR에 넣음)과 비교한다.
- PC 탐침 40개 (simscape_lib_electrical_312i_probe_dff_*): 기준해를 기록 시각에서 Simscape와 비교하고 (처음 Q는 기록 값),
  Nuri를 1 µs 간격에서 기준해와 비교한다. DOPRI5 최대 걸음 0.5 µs (입력이 문턱을 1 µs 남짓만 넘는 경우가 있음).
- 뺀 기록: rising_sine_new3. 1084 µs에 D 극값이 문턱 (D₀ + V_th)을 1.6e-5 V (약 0.13 µs) 넘는다. Simscape는 이 사건을
  놓쳤다 (기록 최대 걸음 0.64 µs). PC 스크립트는 기록 점을 직선으로 이어 같은 결과를 낸다.
- C_IN 5 pF 기록: 입력이 이상 전압 원천이라 C_IN은 영향이 없다. Nuri 회로망은 원천에 바로 붙은 용량을 받지 않으므로
  시험 모델은 C_IN 0으로 둔다.
