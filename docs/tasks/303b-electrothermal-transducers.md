# 303b Electrical 전기-열 변환기와 Strain Gauge

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Thermistor | `Thermistor` (`ThermalResistiveSensor` :ntc) | R = R₀ exp(B (1/T − 1/T₀)) |
| PTC Thermistor (Switching) | `PTCThermistor(; parameterization=:switching)` | T ≤ T_c: R₀ exp(α₀ (T − T₀)), 그 밖: R₁ exp(α₁ (T − T₁)) |
| PTC Thermistor (RTD) | `PTCThermistor(; parameterization=:rtd)` | Callendar–Van Dusen, t [°C] |
| Thermocouple | `Thermocouple` | v = E(T − T_ref)/1000, E = Σ cₖ tᵏ (+ a₀ exp(a₁ (t − a₂)²)) [mV] |
| Peltier Device | `PeltierDevice` | v = α (T_B − T_A) + i R, Q_A = α T_A i − i² R/2 + K (T_A − T_B), Q_B 대칭 |
| Strain Gauge | `StrainGauge` | R = R₀ (1 + K ε), ε는 입력 |

Thermistor 세 종류와 Thermocouple의 열 식은 Q = K_d t_c dT/dt − i² R이다 (Q는 A 포트로 들어가는 열유량).
포트 순서는 (+, −, A) (Peltier는 (+, −, A, B))다.

## 식의 출처

MathWorks 문서 페이지 (Thermistor, PTC Thermistor, Thermocouple, Peltier Device, Strain Gauge). 블록 원본은 암호화되어 있다.
Thermocouple의 i² R 항은 문서에 R이 정의되어 있지 않아 0으로 두었다. Simscape 결과로 확인한다.

## 시험 모델 (`benchmarks/lib_electrical/electrothermal_transducers_fixtures.jl`)

- T1: 5 mA → NTC, 열저항 1/K_d로 주변 298.15 K. 출력 v, T.
- T2: 10 V → PTC (Switching, T_c를 지난다), 1 V → RTD (0 °C 아래). 출력 i 두 개.
- T3: 0.01 W 열유량 → Type K 열전대 (NIST 계수), 1 kΩ 부하. 출력 v.
- T4: 2 A → Peltier, A는 열 질량 0.05 J/K, B는 300 K. 출력 v, T_A.
- T5: 5 V, 100 Ω, Strain Gauge (ε = 1e-3 sin 2πt). 출력 게이지 전압.

기준해는 문서 식을 다시 쓴 ODE (DOPRI5 rtol 1e-12) 또는 닫힌 식이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-7 안에 든다.
