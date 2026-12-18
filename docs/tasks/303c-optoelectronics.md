# 303c Electrical 광전 소자와 Pressure Transducer

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Light-Emitting Diode | `LightEmittingDiode` (`JunctionDiode` :led) | i = I_S (exp(v_j/(N U_T)) − 1), v = v_j + R_S i, 출력 W = k_W i |
| Photodiode | `Photodiode` (`JunctionDiode` :photodiode) | i = I_S (exp(v_j/(N U_T)) − 1) − S Φ, 입력 Φ [W/m²] |
| Pressure Transducer | `PressureTransducer` | V = V_fs clamp(p_m/p_range, 0, 1), v = V + R_out i, 선택: dp_f/dt = 2π f_b (p_m − p_f) |

U_T = k T_m/q (k = 1.3806503e-23 J/K, q = 1.602176e-19 C, 문서 값). 지수 인수 x가 80보다 크면 (x − 79) e⁸⁰,
−79보다 작으면 (x + 80) e⁻⁷⁹로 잇는다. 매개변수 추출 식 (LED 두 점, Photodiode 순방향 점, 감도)은 문서 식이다.

Pressure Transducer의 포트 A는 기체, 열액체, 습공기, 2상, 등온 액체 중 하나의 압력 절점이다 (유량 0).
계기압의 대기압은 매개변수 `atmospheric_pressure_Pa` (기본 101325 Pa)로 받는다.

## 하지 않은 것

- 접합 용량 (고정, C-V 점, CJ0·VJ·M·FC)과 온도 의존성 (EG, XTI)은 304의 Diode 작업에서 같이 한다. 지금은 용량 0, 온도 의존성 "None"이다.
- 열 포트 (Show thermal port) 선택지.

## 식의 출처

MathWorks 문서 페이지. 블록 원본은 암호화되어 있다. Pressure Transducer는 문서에 식이 없고 말로 된 설명만 있다
(선형, 0 아래 0, 범위 위 포화, 1차 지연). 지연을 압력에 거는지 전압에 거는지는 Simscape 결과로 확인한다.

## 시험 모델 (`benchmarks/lib_electrical/optoelectronics_fixtures.jl`)

- O1: 3 sin(2π 50 t) V, 100 Ω, LED. 출력 W, LED 전압.
- O2: Φ = 5 + 5 sin(2π 10 t) W/m², 역바이어스 (5 V, 10 kΩ)와 광기전 (1 MΩ) Photodiode.
- O3: 등온 액체 저장조 압력 6e5 + 5e5 sin(2π t) Pa, 계기압 (범위 8e5, 포화를 지남)과 밀폐 계기압 (대역폭 2 Hz).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다.
