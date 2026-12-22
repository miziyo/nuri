# 310p SPICE NPN, SPICE PNP (Gummel-Poon)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| SPICE NPN | `SpiceNPN` (합성 `SpiceBipolarTransistor`) | B, C, E, S |
| SPICE PNP | `SpicePNP` | B, C, E, S |

## 식 출처

MathWorks 문서 (spicenpn). ee_lib 원본은 암호화되어 있다. PNP는 극성만 바꾼다 (문서에 PNP 설명 없음).

## 식

- 정적: I_bef, I_bee, I_bcr, I_bcc (80 U 위 접선 연장), q_1 = 1/(1 − u_bc/VAF − u_be/VAR), q_2 = I_bef/IKF + I_bcr/IKR,
  q_b = (q_1/2)(1 + √(½(√(s² + ε²) + s) + ε)), s = 1 + 4q_2 − ε, ε = 1e-4.
  I_C = (I_bef − I_bcr)/q_b − I_bcr/BR − I_bcc, I_B = I_bef/BF + I_bee + I_bcr/BR + I_bcc. GMIN은 I_bef, I_bcr에.
- 베이스 저항: IRB = ∞이면 RBM + (RB − RBM)/q_b, 아니면 RBM + 3(RB − RBM)(tan z − z)/(z tan² z).
- 전하: Q_be = τ_F I_bef + Q_dep, τ_F = TF (1 + XTF e^{u_bc/(1.44 VTF)} (I_bef/(I_bef + ITF))²)/q_b,
  Q_bc = TR I_bcr + XCJC Q_dep, Q_bx = (1 − XCJC) Q_dep (바깥 B–안쪽 c), Q_cs (기판–안쪽 c).
- 면적·온도: IS, ISE, ISC, IKF, IKR, IRB, ITF, CJ ×AREA·SCALE, RB, RBM, RE, RC ÷AREA·SCALE.
  IS(T), β(T), ISE(T), ISC(T), VJ(T), CJ(T)는 문서 식.

## 시험 모델 (`benchmarks/lib_electrical/spice_bjt_fixtures.jl`)

공통 이미터 회로 (사인 1 kHz + 바이어스, 원천 10 kΩ, 부하 1 kΩ). N1 NPN 정적 (IRB 유한, 고준위 주입, Early),
N2 NPN 면적 2·350 K, N3 NPN 전하 전부 (µF 용량), P1 PNP 정적, P2 PNP 전하.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 4e-9 안.
- 케이스 파일 type `spice_npn`, `spice_pnp`.
