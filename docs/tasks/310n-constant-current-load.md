# 310n Electrical Constant Current Load (Three-Phase)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Constant Current Load (Three-Phase) | `ConstantCurrentLoadThreePhase` | a, b, c |

## 식 (MathWorks 문서)

- v_dc = (v_a + v_b + v_c)/3, V_line = √Σ(v_k − v_dc)².
- V ≥ V_min: R_eq = (v_pk/√2)/I_rms. V < V_min: R_eq = (V_min/√3)/I_rms. i_k = v_k/R_eq.
- 시간 고장: 개방 컨덕턴스 G_oc.

## 가정

- 중성점 포트가 없으므로 i_k = (v_k − v_dc)/R_eq (떠 있는 Y 중성점)로 읽었다.
- v_pk = √(2/3) V_line (평형 식)이라 R_eq = V_line/(√3 I_rms).
- 행동 (전력 초과) 고장, 조류 계산은 없다.

## 시험 모델 (`benchmarks/lib_electrical/constant_current_load_fixtures.jl`)

불평형 선 저항을 거친 3상 원천. C1 정전류, C2 V < V_min (고정 저항), C3 시간 고장. 상태가 없는 회로라 기준해는
기록 점마다 따로 쓴 마디 전압 식을 Newton으로 푼 것이다.

## 합격 기준

- DOPRI5와 BDF가 기준해와 상대 오차 1e-10 안. 야코비안은 차분과 맞다.
