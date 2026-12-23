# 311i AC-DC Converter (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| AC-DC Converter (Three-Phase) | `ACDCConverterThreePhase` | a, b, c, +, − | V_ref [V] |

스위칭을 풀지 않는 행동 (평균) 모델이다 (`src/lib_electrical/ac_dc_converter.jl`).

## 식 출처

MathWorks 문서 (acdcconverterthreephase). 문서가 식을 모두 글로 준다.

- 직류: V_DC = V_ref − D I_DC, 또는 τ_DC dV_DC/dt + V_DC = V_ref − D I_DC. P_DC = V_DC I_DC.
- 전력: P_AC = P_DC, 또는 τ_P dP_AC/dt + P_AC = P_DC.
- Park 변환 (2/3, sin 행이 d, cos 행이 q), θ = 2π F_rated t. 교류 전압 거르기 τ_AC.
- i_d = (2/3) P_AC v_dx/(v_dx² + v_qx²), i_q = (2/3) P_AC v_qx/(v_dx² + v_qx²), 역 변환 i_k = sin θ_k i_d + cos θ_k i_q.
- 손실은 없다.

## 가정 (문서에 식이 없음)

- 최소 교류 전압 (기본 선간 80 V): 분모 v_dx² + v_qx²를 (√(2/3) V_min)²로 아래를 자른다.
- 기생 컨덕턴스 (1e-6 S)는 교류 a, b, c 포트에서 접지로 둔다 (311m에서 PC Simscape로 확인해 고침: 처음에는 +, −).
- Simscape는 교류 전압이 최소 전압 이하이면 풀이를 멈춘다. Nuri의 분모 하한 자르기는 블록에 없는 확장이다.

## 없는 선택지

합성 3상 포트 (Nuri는 a, b, c 포트로만 연결). 주파수-시간 모의.

## 시험 모델 (`benchmarks/lib_electrical/ac_dc_converter_fixtures.jl`)

A1 직류·전력 동특성 켬 (V_ref 120 V 상수), A2 동특성 없음 (V_ref 100 + 20 sin(2π 5 t)). 두 경우 모두 교류 원천은
선간 110 V, 위상 0.3 rad라서 v_dx, v_qx가 시작값에서 움직인다.

## 합격 기준

- 닫힌 식 기준해 대비: DOPRI5 2e-11, BDF 5e-10.
- 케이스 파일 type `ac_dc_converter_three_phase`.
