# 303a Electrical 측정 센서

전류는 단락 (전압 0), 전압은 개방 (전류 0)으로 재는 센서 8개다.

| Simscape 블록 | Nuri | 출력 |
|---|---|---|
| Current Sensor, Voltage Sensor | Foundation `CurrentSensor`, `VoltageSensor` (같은 식) | i, v |
| Current Sensor (Three-Phase) | `ThreePhaseCurrentSensor` | (i_a, i_b, i_c) |
| Current and Voltage Sensor (Three-Phase) | `ThreePhaseCurrentVoltageSensor` | (i_a, i_b, i_c, v_a, v_b, v_c), 전압은 기준 절점에 대해 |
| Line Voltage Sensor (Three-Phase) | `LineVoltageSensor` | (v_ab, v_bc, v_ca) |
| Phase Voltage Sensor (Three-Phase) | `PhaseVoltageSensor` | (v_a − v_n, v_b − v_n, v_c − v_n) |
| Power Sensor | `ElectricalPowerSensor` | P = v i |
| Power Sensor (Three-Phase) | `ThreePhasePowerSensor` | P = Σ v_k i_k, Q = ((v_b − v_c) i_a + (v_c − v_a) i_b + (v_a − v_b) i_c)/√3 |

3상 포트는 상마다 따로 된 전기 포트로 펼친다 (a, b, c 순서).

## 식의 출처

Simscape Electrical 문서 설명. 3상 일률 센서의 Q 정의와 3상 전류·전압 센서의 전압 기준은 매개변수 이름표와
Simscape 결과로 확인한다.

## 시험 모델 M1 (`benchmarks/lib_electrical/measurement_sensors_fixtures.jl`)

불평형 저항 부하의 3상 회로. 기준해는 닫힌 식이다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-12 안에 든다.
