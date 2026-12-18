# 302b Electrical Solar Cell, Battery (Sources)

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Solar Cell | `SolarCell` | I_c = I_ph − I_s(e^{v_d/(N U_T)} − 1) − I_s2(e^{v_d/(N₂U_T)} − 1) − v_d/R_p, v_d = V/N_s + I_c R_s, I_ph = I_ph0 Ir/Ir0, 출력 N_p I_c, 온도 보정 (TIPH1, TXIS1·2, EG, TRS1, TRP1) |
| Battery | `EEBattery` | v = V_oc(q) − R₀ i − Σ v_k, V_oc = V₀ SOC/(1 − β(1 − SOC)), β는 V_oc(AH1) = V₁에서, RC 구간 0~5개, dq/dt = −i, 방향별 R₀, 자가 방전 저항 |

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 가정:
- Solar Cell `:short_circuit` 매개변수: I_ph0 = I_sc, I_s = I_sc/(e^{V_oc/(N U_T)} − 1) (문서에 변환식이 없다). 직렬 셀 N_s는 V/N_s, 병렬 줄 N_p는 전류 N_p배.
  U_T는 모의 온도로 계산한다. 열 포트는 없다.
- Battery: 처음 전하 기본값은 AH (완충). 자가 방전 저항은 단자 사이에 둔다. β ≥ 1 (0 < SOC < 1 안에 극)이면 오류.
  온도 (T2 매개변수), 노화 (fade), 달력 노화, 열 포트는 없다.

## 시험 모델 (`benchmarks/lib_electrical/energy_sources_fixtures.jl`)

S1 Solar Cell 기본값 + 일사량 사인, S2 8매개변수·36직렬·2병렬·320 K, B1 무한 용량·자가 방전·RC 2구간·충전 사인,
B2 유한 용량·방향별 저항·RC 1구간·전하 출력, 충방전 20 A 사인 1시간.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다 (출력마다 따로 잰다).
