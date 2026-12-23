# 311n Timer

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Timer (Integrated Circuits) | `ElectricalTimer` | THRES, TRIG, CONT, RESET, OUT, DISCH | 없음 |

`src/lib_electrical/timer.jl`. Julia `Base.Timer`와 이름이 겹쳐 `ElectricalTimer`라 부른다. 케이스 파일 type은 `timer`.

## 식 출처

MathWorks 문서 (timer)는 구성 (분압기 저항 3개, 비교기 2개, S-R 래치와 출력 RC, CMOS 출력, 방전 스위치)과 매개변수만
글로 준다. 아래 규칙은 PC Simscape (R2026a) 블랙박스 측정으로 정했다.

- 전원·접지 핀이 없다. V_CC는 매개변수이고 모든 전압은 회로 기준에 대해.
- CONT: 열면 2/3 V_CC, 내부 저항 (2/3) R_DIV (분압기의 테브난 등가). 밖에서 구동하면 그 값.
- THRES > V_CONT이면 지움, TRIG < V_CONT/2이면 세트, RESET < V_CC/2이면 지움 (CONT와 무관). 히스테리시스 없음.
- THRES, TRIG, RESET 입력 전류는 0. c(x) = clamp(3x − 1, 0, 1).
- 지움 B = (THRES > V_CONT) 또는 (RESET < V_CC/2). 세트 A = c(v_RESET/V_CC) (TRIG < V_CONT/2일 때), 아니면 0.
- 목표 q = 0 (B), 아니면 min(1, c(A) + c(u)). τ u' = q − u (τ = Delay). 기억은 c(u) 항이 한다 (u = 0.5는 불안정한
  균형점이라 짧은 TRIG 펄스의 문턱이 u = 0.5다).
- 출력 원천 V_OL + (V_OH − V_OL) c(u)에 직렬 R_OUT. 방전 스위치 (DISCH → 접지)는 u < 0.5에서 12 Ω, 아니면 500 MΩ.
- RESET이 V_CC/2를 막 넘으면 c(A) ≈ 0.5라 출력이 늦게 올라간다 (T2에서 확인). 처음 출력은 낮음 (u = 0).
- 처음 측정 보고는 목표를 0/1로 보았으나 Simscape T2 비교 (0.87 차이)에서 위 식으로 고쳤다 (PR #147의 PC 분석).

## 시험 모델 (`benchmarks/lib_electrical/timer_fixtures.jl`)

비안정 회로 R_A 1 kΩ, R_B 10 kΩ, C 0.1 µF, 부하 1 kΩ, Delay 10 µs.
- T1: 기본값 (V_CC 15 V), CONT 열림, RESET = 전원, 5 ms.
- T2: V_CC 12 V, V_OH 11 V, CONT = 9 V 구동, RESET = 10 + 10 sin(2π 150 t) V, 10 ms.

## 합격 기준

- 사건 이분법 DOPRI5 기준해 대비 DOPRI5 1e-8, BDF 1e-6 (출력이 움직이는 짧은 구간의 기록점이 사건 시각 차에 민감).
- Simscape (R2026a) 기록 대비 1e-6 (기준해와 Simscape 차이 T1 2.6e-8, T2 1.3e-8).
