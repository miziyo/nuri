# 207b Driveline 하중·차량 블록

`.ssc` (PC 원본, 저장소에 올리지 않음)를 따라 8개 블록을 더한다. 새 파일 `lib_driveline/variable_loads.jl`, `tire_friction.jl`, `three_axle_vehicle.jl`.

| 블록 | 부품 | 식 |
|---|---|---|
| Variable Inertia | `VariableInertia` | dL/dt = τ, ω = L / max(I, 0.1) |
| Variable Mass | `VariableMass` | dp/dt = f, v = p / max(M, 0.1) |
| Unbalanced Load | `UnbalancedLoad` | J(θ) = J₀ + m [(r_in cos θ + r_axis)² + (r_perp sin θ)²], ω = L / J(θ) |
| Rolling Resistance | `RollingResistance` | 고정 F = 0.015 N tanh(4v / 1e-3), 압력·속도 모델 |
| Road Profile | `RoadProfile` | dx/dt = v_H, β = asin((h(x + a) − h(x − b)) / (a + b)), h는 makima |
| Longitudinal Vehicle | `LongitudinalVehicle` | Regular 매개변수화, V = R ω |
| Three-Axle Vehicle Body | `ThreeAxleVehicleBody` | 세로 운동 + 상하·피치, 선형 현가, β = 0 정적 평형에서 시작 |
| Tire (Friction Parameterized) | `TireFrictionParameterized` | 축–바퀴 마찰 클러치 (용량 (N − 10)⁺ r, μ_s 0.9, μ_k 0.7) + 굴림, 상대 미끄럼 출력 |

표 보간 `SmoothCurve` (MATLAB makima)를 더했다.

## 미룸

- 세 축 차체의 경사 변화율 항 m V dβ/dt, 비선형 현가, 하드 스톱.
- 마찰 타이어의 표 마찰, 유연부, 구름 저항 선택지.
- Unbalanced Load 표 매개변수화, Rolling Resistance ISO 28580, Longitudinal Vehicle 프리셋 (RoadLoad 등).
- 가변 관성·불균형 하중을 다른 관성과 같은 마디에 강체로 이으면 종속 상태가 상태에 비선형이라 풀 수 없다.

## 시험

- 단위 시험 `test/lib_driveline/loads.jl`.
- 벤치 L1~L9 (`benchmarks/lib_driveline/bench_loads.jl`): 손으로 세운 식 (DOPRI5 rtol 1e-12)과 비교.
