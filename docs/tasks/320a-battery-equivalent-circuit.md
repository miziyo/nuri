# 320a Battery Equivalent Circuit (Simscape Battery)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Battery Equivalent Circuit (batt_lib Cells) | `BatteryEquivalentCircuit` | p, n (덩어리 열 모델이면 H) |

## 식 출처

PC의 batt_lib 원본을 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다, PC `local/ssc/battery_specs`).

## 식

- I는 p → 블록 → n이 양 (충전). V = OCV + I R₀ + Σ v_k, OCV = OCV_T(SOC, T) + V_hyst.
- dq/dt = I − g_sd OCV (자가 방전은 OCV에 병렬), SOC = q/C(T), τ_k dv_k/dt = R_k I − v_k.
- 히스테리시스: V_hyst = h M + sign(I) V_inst, dh/dt = r/C (I − |I| h).
- 발열 Q_gen = I² R₀ + Σ v_k²/R_k + g_sd OCV² + I T dU/dT. 덩어리 열: m dT/dt = Q_gen + Q_H, T_H = T.
- 표는 다중 선형, 보외 하나 (nearest 또는 linear). 용량·OCV·저항·시정수 바닥은 표 최솟값 × 1e−5.
- 방향 의존: I ≥ 0이면 충전 표 (R₀, R_k, τ_k). 전류 의존: SOC × T × I 표.
- 일정 온도 모델은 모의 온도 298.15 K로 SOC × T 표를 조회한다. 온도 무관 모델은 SOC 1차원 표다.

## 키워드 (Simscape 이름 → Nuri)

ThermalModel → thermal_model (:constant_temperature, :temperature_independent, :lumped), RCPairs → rc_pairs,
CurrentDependence → current_dependence (:disabled, :directional, :current), SelfDischargeResistor → self_discharge,
HysteresisModel → hysteresis, ReversibleHeatModel → entropic_heat, ExtrapolationMethod → extrapolation,
SOCBreakpoints, TemperatureBreakpoints, Resistance…Breakpoints, BatteryCapacity, OpenCircuitVoltage, R0, Charge/Discharge…,
R1..R3 → rc_resistances_Ohm (표 목록 또는 한 표), Tau1..Tau3 → rc_time_constants_s, SelfDischargeR,
HysteresisMaxVoltage, HysteresisInstVoltage, HysteresisRate, EntropicCoefficient (V/K), SimulationTemperature,
BatteryThermalMass. 케이스 파일 이름은 case_registry_320a.jl.

## 빠진 것

높이 분포 열 모델, 사이클·달력 노화, 고장, 보외 Error, 전압 범위 경고, 사이클 수 상태.

## 시험 모델 (`benchmarks/lib_electrical/battery_equivalent_circuit_fixtures.jl`)

E1 일정 온도·RC 2쌍·자가 방전, E2 온도 무관·방향 R₀·히스테리시스·선형 보외, E3 덩어리 열·전류 축 표·가역 발열.
기준해는 축마다 차례로 보간하는 따로 쓴 표 조회와 상태 식을 DOPRI5 rtol 1e-12로 푼 것이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 기준해와 상대 오차 2e-8 안.
