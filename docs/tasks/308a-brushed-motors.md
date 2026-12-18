# 308a Electrical 직류 브러시 전동기, Machine Inertia

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| DC Motor | `EEDCMotor` | L_a di_a/dt = v − R_a i_a − k ω, T_e = k i_a. 권선 계자: L_f di_f/dt = v_f − R_f i_f, k = L_af i_f |
| Shunt Motor | `ShuntMotor` | L_a di_a/dt = v − R_a i_a − L_af i_f ω, L_f di_f/dt = v − R_f i_f, T_e = L_af i_f i_a, 단자 전류 i_a + i_f |
| Universal Motor | `UniversalMotor` | L di/dt = v − R i − L_af i ω, T_e = L_af i² |
| Compound Motor | `CompoundMotor` | 직권 (R_s, L_s)·분권 (R_p, L_p) 계자, L_sp = k_sp √(L_s L_p), k_v = L_sa i_s + L_pa i_p, long·short-shunt |
| Machine Inertia | `MachineInertia` | J dω/dt = τ − D ω, J = 2 H S/ω_base², D = D_pu S/ω_base², ω_base = 2π F/N |

전동기 공통: 포트 (+, −, C, R) (권선 계자 DC Motor는 F+, F− 추가). 회전자 각속도 ω = ω_R − ω_C는 상태,
R 포트로 들어가는 토크 τ는 내부 미지수 (C 포트에 −τ). J dω/dt = T_e − B ω + τ. 권선 전류는 상태다.

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 문서에 닫힌 식이 없어 직접 유도한 것:
- DC Motor stall torque·no-load speed: T_s = k V/R, 무부하 k (V − k ω₀)/R = B ω₀.
- DC Motor rated load: 정격 축 토크 T_r = P_r/ω_r = (k/R)(V − k ω_r) − B ω_r, 무부하 식은 위와 같다.
- DC Motor 무부하 전류 감쇠: ω₀ = (V_m − R i₀)/k, B = k i₀/ω₀ (등가 회로 매개변수화에서만).
- Shunt Motor 정격값: L_af/R_f = 1/ω₀, R_a = V²(1 − ω_r/ω₀)/(ω₀ T_r), 시동 전류 I_s = V/R_a + V/R_f에서 R_f.
  기본값에서 R_a 109.8 Ω, R_f 2552 Ω, L_af 5.30 (문서 등가 회로 값 110, 2500, 5.11과 1~4% 차이).
- Universal Motor 최대 토크: T_max = L_af V²/R², T_r = L_af V²/(R + L_af ω_r)². 전기 입력 전력: i = P_e/V.
  두 방식 모두 기본값에서 문서 값 132.8 Ω, 0.1722를 다시 만든다.
- Compound Motor differential: k_v = L_sa i_s − L_pa i_p이고 상호 인덕턴스 L_sp도 음수로 둔다 (문서에 없음).
- 회전자 관성·감쇠는 C에 대한 상대 각속도에 건다 (문서는 C를 보통 기준에 묶는다).

빠진 선택지: 열 포트, 고장 (armature·field winding fault), 권선 계자 DC Motor의 stall·rated 매개변수화,
Universal Motor 교류 정격값, Compound Motor 데이터시트 매개변수화, 인덕턴스 0 (전류가 상태라 양수만 받는다).

## 시험 모델 (`benchmarks/lib_electrical/brushed_motors_fixtures.jl`)

D1 DC Motor 영구 자석 (사인 공급), D2 권선 계자, D3 Shunt Motor + 부하 관성 (종속 상태), D4 Universal Motor 교류
240 V 50 Hz, D5 Compound long-shunt cumulative, D6 short-shunt differential, D7 Machine Inertia 사인 토크.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해 (DOPRI5 rtol 1e-12)와 상대 오차 1e-8 안에 든다 (출력마다 따로 잰다).
- 단위 시험: 매개변수 유도, 직류 정상 상태 (닫힌 식), 케이스 파일 등록.
