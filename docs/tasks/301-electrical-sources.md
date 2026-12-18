# 301 Electrical 파형 원천과 SPICE 원천

같은 파형 식을 쓰는 원천 20개를 묶었다. 파형 하나 (`Waveform`)를 전압원 (`WaveformVoltageSource`)과
전류원 (`WaveformCurrentSource`)이 함께 쓴다.

## 블록

| Simscape 블록 | Nuri | 파형 |
|---|---|---|
| Sources/Voltage Source | `ElectricalVoltageSource` | V_dc + A sin(2π f t + φ) |
| Sources/Current Source | `ElectricalCurrentSource` | I_dc + A sin(2π f t + φ) |
| Sources/Pulse Voltage Source, SPICE Pulse Voltage Source | `PulseVoltageSource` | SPICE PULSE |
| Sources/Pulse Current Source, SPICE Pulse Current Source | `PulseCurrentSource` | SPICE PULSE |
| Sources/Piecewise Linear Voltage Source, SPICE PWL Voltage Source | `PiecewiseLinearVoltageSource` | 구간 선형 (되풀이 선택) |
| Sources/Piecewise Linear Current Source, SPICE PWL Current Source | `PiecewiseLinearCurrentSource` | 구간 선형 |
| Positive Supply Rail, Negative Supply Rail | `PositiveSupplyRail`, `NegativeSupplyRail` | 포트 하나, 기준 절점에 대한 일정 전압 |
| SPICE Sinusoidal Voltage/Current Source | `SineVoltageSource`, `SineCurrentSource` | SPICE SIN (지연, 감쇠) |
| SPICE Exponential Voltage/Current Source | `ExponentialVoltageSource`, `ExponentialCurrentSource` | SPICE EXP |
| SPICE SFFM Voltage/Current Source | `SFFMVoltageSource`, `SFFMCurrentSource` | SPICE SFFM |
| SPICE DC Voltage/Current Source | `SpiceDCVoltageSource`, `SpiceDCCurrentSource` | 일정 |

블록 수: Sources 8 (Voltage, Current, Pulse V/I, PWL V/I, Positive/Negative Rail), SPICE Sources 12 (DC, Exponential,
Pulse, PWL, SFFM, Sinusoidal 각 V/I) = 20개. SPICE 다항식 제어 원천 8개는 301b로 나눈다.

## 식의 출처

Simscape Electrical 블록 원본은 PC 설치 폴더에서도 암호화된 `.sscp`라서 읽을 수 없다.
파형 식은 SPICE 3 정의와 Simscape Electrical 문서 설명을 우리 기호로 다시 쓴 것이다.
매개변수 이름표 (`lib_electrical_block_parameters()`, PC 큐)를 받으면 기본값과 선택지를 맞춘다.

## 시험 모델 (`benchmarks/lib_electrical/sources_fixtures.jl`)

- W1: 전압원 7개 (각 1 Ω 부하)와 공급 레일 2개 (각 10 Ω 부하). 출력은 절점 전압 9개.
- W2: 전류원 7개 (각 2 Ω 부하). 출력은 v = 2 Ω · i.
- W3: 펄스 전압원이 RC (1 kΩ, 1 µF)를 충전한다. 펄스의 꺾인 점은 모두 기록 시각에 있다.

## 기준해

- W1, W2: 블록 코드와 따로 쓴 SPICE 파형 식. W3: τ dv/dt = w(t) − v를 DOPRI5 (rtol 1e-12)로 기록 시각 사이마다 푼다.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-7 안에 든다.
- 파형의 시간 미분이 중심 차분과 상대 1e-6 안에서 맞는다.
- Simscape 기록 CSV가 생기면 상대 오차 1e-5 안에 든다 (CSV가 없으면 건너뛴다).
