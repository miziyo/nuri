# 305a Electrical Finite-Gain·Band-Limited Op-Amp, Multiplier, Comparator

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Finite-Gain Op-Amp | `FiniteGainOpAmp` | i_in = (v₊ − v₋)/R_in, v_out = clamp(A (v₊ − v₋), V_min, V_max) − R_out i_out |
| Band-Limited Op-Amp | `BandLimitedOpAmp` | dx/dt = clamp(2πf (A v_in − x), ±V̇), v_out = clamp(x, V_min, V_max) − R_out i_out |
| Multiplier | `EEMultiplier` | u = A [X Y/K − Z] (X, Y, Z는 ±V_diff로 자름), 내부 띠 제한 증폭기 (위 식) |
| Comparator | `EEComparator` | v₊ − v₋ > V_th이면 V_OH, 아니면 V_OL, v_out = V − R_out i_out (모드 전환) |

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 문서에 식이 없어 가정한 것:
- 출력 제한은 무부하 출력의 딱딱한 자르기다. 띠 제한 상태 x는 제한 없이 움직이고 출력만 자른다.
- 기울기 제한은 상태 변화율을 ±V̇로 자른다.
- 출력 전압은 기준 (0 V)에 대한 값이다.

빠진 선택지: Finite-Gain Op-Amp 잡음, Comparator 입력 용량·전파 지연 (0만 지원).

## 시험 모델 (`benchmarks/lib_electrical/integrated_circuits_fixtures.jl`)

A1 반전 증폭기 포화, A2 띠 제한 열린 루프 (기울기·출력 제한), A3 곱셈 결선 Multiplier, A4 Comparator.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다. A2는 BDF만 (docs/problems/305a-op-amps.md).
- 단위 시험: 자르기, 요구 값, 정적 회로 (비반전 증폭기 선형·포화, Comparator), 케이스 파일 등록.
