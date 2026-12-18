# 302 Electrical 스위치·차단기·퓨즈·계전기·SPICE 스위치

접점 모드가 바뀌는 블록 15개를 묶었다. 접점 하나는 닫히면 R_closed, 열리면 G_open인 가지다.

## 블록

| Simscape 블록 | Nuri | 모드 규칙 |
|---|---|---|
| SPST Switch | Foundation `ElectricalSwitch` (같은 식) | u > threshold이면 닫힘 |
| SPDT Switch, DPST Switch, DPDT Switch | `SPDTSwitch`, `DPSTSwitch`, `DPDTSwitch` (`GangedSwitch`) | u > threshold |
| SPST Switch (Three-Phase), SPDT Switch (Three-Phase) | `ThreePhaseSPSTSwitch`, `ThreePhaseSPDTSwitch` | u > threshold |
| Circuit Breaker, Circuit Breaker (Three-Phase) | `CircuitBreaker`, `ThreePhaseSPSTSwitch` | u > threshold이면 닫힘, 아니면 즉시 열림 |
| SPMT Switch | `SPMTSwitch` | k = clamp(round(u), 1, N)번째 던짐만 닫힘 |
| Fuse | `Fuse` | dE/dt = max(i² − I_r², 0), E ≥ (k² − 1) I_r² t_b이면 끊어짐 (복귀 없음) |
| SPST Relay, SPDT Relay | `SPSTRelay`, `SPDTRelay` | 코일 R–L, |i| ≥ I_pull이면 끌림, |i| ≤ I_drop이면 놓음 |
| SPICE Voltage-Controlled Switch, Current-Controlled Switch | `VoltageControlledSwitch`, `CurrentControlledSwitch` | x > x_T + x_H이면 켜짐, x < x_T − x_H이면 꺼짐 |
| SPICE Resistor | `SpiceResistor` | R = s R₀ (1 + TC1 ΔT + TC2 ΔT²) |

Circuit Breaker (with arc)는 아크 모델이 달라서 뒤 작업으로 미룬다.

## 식의 출처

Simscape Electrical 문서 설명과 SPICE 3 정의. 블록 원본은 암호화된 `.sscp`라 읽을 수 없다.
차단기의 전류 0 지남 열기, 계전기의 지연 시간 같은 선택지는 매개변수 이름표를 받은 뒤 확인한다.

## 시험 모델 (`benchmarks/lib_electrical/switches_fixtures.jl`)

- X1: 2모드 스위치 6종과 SPMT. 공통 단자 10 V, 던짐마다 10 Ω. 입력 u = t (SPMT는 3 t).
- X2: 3 V → 퓨즈 → 1 Ω. 끊어지는 시각은 닫힌 식이다.
- X3: 50 Hz 사인으로 구동하는 SPDT 계전기 코일. 코일 전류는 RL 닫힌 해다.
- X4: 사인 제어의 SPICE 전압·전류 제어 스위치 (히스테리시스).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다.
- X2의 사건은 하나이고 시각 오차는 1e-8 s 안이다.
