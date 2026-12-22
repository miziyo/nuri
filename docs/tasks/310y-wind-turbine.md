# 310y Wind Turbine (Mechanical)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Wind Turbine (Mechanical) | `WindTurbineMechanical` | R (축), 입력 V [m/s], β [deg] |

## 식 출처

MathWorks 문서 (windturbinemechanical).

## 식

- λ_s = r ω V/(V² + V_thr²), C_p = 표(β, λ_s) (이중 선형, 범위 밖은 끝 값).
- P_s = ½ C_p ρ π r² (V² + V_thr²)^{3/2}, 바람 토크 T_a = P_s ω/(ω² + ω_thr²).
- 관성 없음: 축 토크 T_a − B ω. 관성 있음: J dω/dt = T_a − B ω + τ (τ는 축이 주는 토크).

## 시험 모델 (`benchmarks/lib_electrical/wind_turbine_fixtures.jl`)

반지름 40 m, 바람 11 ± 3 m/s (0.05 Hz), β 4 ± 4° (0.1 Hz), 발전기 대신 회전 감쇠. W1 관성 없음 + 축 Inertia,
I1 터빈 관성. 출력 토크, 속도, 각.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 7e-9 안.
- 케이스 파일 type `wind_turbine_mechanical`.
