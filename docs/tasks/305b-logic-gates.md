# 305b Electrical CMOS 논리 게이트, Schmitt Trigger

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| CMOS NOT, CMOS Buffer | `CMOSLogicGate(logic=:not / :buffer)` | 포트 (A, J) |
| CMOS AND, NAND, OR, NOR, XOR | `CMOSLogicGate(logic=...)` | 포트 (A, B, J) |
| Schmitt Trigger | `SchmittTrigger` | V_IH 위로 오르면 HIGH, V_IL 아래로 내리면 LOW (이력) |

공통 (Linear 출력 모델): 입력 저항 무한대, 입력마다 기준에 대한 용량 C_in (C_in dv/dt = i). 입력 논리 값은
v > V_th = (V_IL + V_IH)/2. 출력은 이상 원천 V_OH 또는 V_OL + 직렬 R_out, 전파 지연 t_pd > 0이면 출력 마디에
C_out = t_pd/R_out (C_out dv_J/dt = (V − v_J)/R_out + i_J). 입력 전환은 감시 함수 사건 (모드 비트)으로 잡는다.

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 가정:
- 출력 용량은 출력 마디와 기준 사이에 둔다 (문서: "RC 시간 상수가 전파 지연과 같게 출력 축전기를 고른다").
- 처음 출력 축전기 전압은 Output initial state (기본 Low)의 V_OL 또는 V_OH다.

빠진 선택지: Quadratic 출력 모델 (공급 전압, 보호 다이오드, 입력 요구 지연).

## 시험 모델 (`benchmarks/lib_electrical/logic_gates_fixtures.jl`)

L1~L7 게이트 7종 (L6 NOR은 전파 지연 0), L8 Schmitt Trigger. 입력은 사인 원천 (입력 용량 0)이라 전환 시각과 출력이
닫힌 식이다. 전파 지연 1 µs, V_OL 0.1 V (docs/problems/305b-logic-gates.md).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 닫힌 식 기준해와 상대 오차 1e-8 안에 든다.
- 단위 시험: 진리표, 모드 비트 전환, 상태 구조, 기본값 NOT의 입력 용량·출력 RC, 케이스 파일 등록.
