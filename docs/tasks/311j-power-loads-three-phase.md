# 311j Constant Power Load·Dynamic Load (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Constant Power Load (Three-Phase) | `ConstantPowerLoadThreePhase` | a, b, c | 없음 (P, Q 매개변수) |
| Dynamic Load (Three-Phase) | `DynamicLoadThreePhase` | a, b, c | P [W], Q [VAr] |

`src/lib_electrical/power_loads_three_phase.jl`. 두 블록은 같은 식이고 P, Q를 어디서 받는지만 다르다.

## 식 출처

MathWorks 문서 (constantpowerloadthreephase, dynamicloadthreephase).

- V > V_min이면 소비 전력 = (P, Q). V ≤ V_min이면 일정 임피던스 R = V_min² P/(P² + Q²), X = V_min² Q/(P² + Q²)
  → 전력은 (P, Q)·V²/V_min².
- 매개변수: 정격 주파수, 최소 전압·시작 전압 (선간 실효값), 전압 시간 상수, 시작 각, 기생 컨덕턴스
  (Constant Power Load 1e-6 S, Dynamic Load 0).

## 가정 (문서에 식이 없음)

- 전압 측정은 311i AC-DC Converter (Three-Phase) 문서와 같은 d·q 1차 거르기 (sin 행 d, cos 행 q, 2/3 배)다.
- 전류: W = max(v_dx² + v_qx², (2/3) V_min²), i_d = (2/3)(P v_dx + Q v_qx)/W, i_q = (2/3)(P v_qx − Q v_dx)/W,
  i_k = sin θ_k i_d + cos θ_k i_q. 이 꼴은 두 영역 (일정 전력, 일정 임피던스)의 문서 식과 맞는다.
- 기생 컨덕턴스는 상마다 접지로 둔다.

## 없는 선택지

개방 고장 (Open circuit fault), 합성 3상 포트.

## 시험 모델 (`benchmarks/lib_electrical/power_loads_three_phase_fixtures.jl`)

P1 Constant Power Load (2 kW, 800 VAr), P2 Dynamic Load (P 사인, Q −300), P3 Dynamic Load에서 원천 선간 80 V로 거른 전압이
V_min을 지난다 (일정 임피던스 영역).

## 합격 기준

- 닫힌 식 기준해 대비: DOPRI5 3e-11, BDF 1.7e-9.
- 케이스 파일 type `constant_power_load_three_phase`, `dynamic_load_three_phase`.
