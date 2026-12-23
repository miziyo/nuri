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
- 우선순위: RESET > THRES > TRIG > 유지. THRES, TRIG, RESET 입력 전류는 0.
- 지연: 목표 논리를 τ = Delay의 1차 지연으로 거른 u. 출력 원천 V_OL + (V_OH − V_OL) clamp(3u − 1, 0, 1)에 직렬 R_OUT.
  측정 파형을 약 0.1 % 안에서 재현 (0.405τ에 움직이기 시작, 0.693τ에 50 %, 1.099τ에 끝).
- 방전 스위치 (DISCH → 접지): 래치가 낮음이면 12 Ω, 높음이면 500 MΩ. 래치는 u가 0.5를 지날 때 바뀐다 (측정 0.69τ~0.80τ
  사이에서 바뀌고, 0.69τ TRIG 펄스는 세트 못 함, 0.75τ는 세트 → u = 0.5로 추정).
- 처음 출력은 낮음 (u = 0).

## 시험 모델 (`benchmarks/lib_electrical/timer_fixtures.jl`)

비안정 회로 R_A 1 kΩ, R_B 10 kΩ, C 0.1 µF, 부하 1 kΩ, Delay 10 µs.
- T1: 기본값 (V_CC 15 V), CONT 열림, RESET = 전원, 5 ms.
- T2: V_CC 12 V, V_OH 11 V, CONT = 9 V 구동, RESET = 10 + 10 sin(2π 150 t) V, 10 ms.

## 합격 기준

- 구간별 닫힌 식 기준해 대비 DOPRI5 1e-8, BDF 1e-6 (출력이 움직이는 짧은 구간의 기록점이 사건 시각 차에 민감).
- Simscape 기록이 생기면 비교 (지금 한계 1e-4).
