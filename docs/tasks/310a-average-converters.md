# 310a Electrical 평균값 변환기 (DC-DC, 3상 정류기, 3상 인버터)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Average-Value DC-DC Converter | `AverageValueDCDCConverter(converter_type, control, efficiency)` | 1+, 1−, 2+, 2− + 입력 신호 |
| Average-Value Rectifier (Three-Phase) | `AverageValueRectifier` | a, b, c, +, − |
| Average-Value Inverter (Three-Phase) | `AverageValueInverter` | +, −, a, b, c |

## 식 (MathWorks 문서)

- DC-DC (Behavioral, 듀티 비): Buck v₂ = D v₁, i₁ = D i₂; Boost v₂ = v₁/(1 − D), i₁ = i₂/(1 − D);
  Buck-boost v₂ = D v₁/(1 − D), i₁ = D i₂/(1 − D). 전류 기준은 i₂ = I_ref, 전압 기준은 v₂ = V_ref.
- 정류기: v_ref = 평균, V_RMS (선간), v_DC = (3√2/π) V_RMS, v_p, v_n = v_ref ± v_DC/2,
  R_AC = V_RMS²/(P_DC + V_RMS²/R_fixed), i_k = (v_k − v_ref)/R_AC.
- 인버터: v_k = V₀ sin(2π f t + φ − 상 지연) + v_ref, V₀ = √(2/3) v_ratio v_DC, P_AC = max(−Σ v_k i_k, 0),
  i_DC = (P_AC + P_fixed)/v_DC, 켜짐/꺼짐 이력 (100 V / 75 V).

## 가정 (문서에 없음)

- DC-DC 효율: 전력이 1 → 2이면 입력 전력 = 출력 전력/η, 반대이면 출력 전력 η. 효율 표는 |i₂|에 대해 선형 보간
  (표 밖은 끝값). 전류·전압 기준 방식의 입력 전류는 전력 균형 v₂ i₂ λ/v₁.
- 정류기: V_RMS가 0에 가까우면 1e-6 V로 자른다. 인버터·DC-DC의 v_DC, v₁도 0 나누기를 막아 1e-6 V로 자른다
  (Newton 시작점이 0 V).
- 인버터가 꺼지면 상 전류와 직류 전류가 모두 0이다. 처음 모드는 꺼짐, 시작 정리에서 v_DC > 켜짐 전압이면 켜진다.

빠진 선택지: DC-DC Average value 구현 (LC 동특성).

## 시험 모델 (`benchmarks/lib_electrical/average_converters_fixtures.jl`)

D1 Buck 상수 효율, D2 Boost 효율 표, D3 전류 기준, D4 전압 기준 (전력 두 방향), R1 불균형 3상 정류기,
I1 인버터 (Y 부하), I2 인버터 꺼짐 (직류 전압 경사). 모두 대수식이라 기준해는 닫힌 식이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 1e-8 안.
- 단위 시험: 전압비, 효율 표, 모드, 검사, 등록, 기준해 (I2 꺼짐 확인).
