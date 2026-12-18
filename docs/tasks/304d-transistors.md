# 304d Electrical 트랜지스터 (BJT, JFET, MOSFET)

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| NPN·PNP Bipolar Transistor | `NPNBipolarTransistor`, `PNPBipolarTransistor` (합성 `BipolarTransistor`, 핵심 `BipolarJunction`) | Ebers-Moll + Early: I_C = I_S[(e^{V_BE/U_T} − e^{V_BC/U_T})(1 − V_BC/V_A) − (e^{V_BC/U_T} − 1)/β_R], I_B = I_S[(e^{V_BE/U_T} − 1)/β_F + (e^{V_BC/U_T} − 1)/β_R], 단자 저항 RB·RC·RE, 고정 용량 C_BE·C_BC |
| N·P-Channel JFET | `NChannelJFET`, `PChannelJFET` (합성 `FieldEffectTransistor`, 핵심 `JFETChannel`) | Shichman-Hodges 정·역방향 (선형 β V_DS(2x − V_DS)(1 + λV_DS), 포화 β x²(1 + λV_DS)), 게이트 접합 I_S(e^{V/U_T} − 1) 둘, RS·RD, C_GS·C_GD |
| N·P-Channel MOSFET | `NChannelMOSFET`, `PChannelMOSFET` (합성 `FieldEffectTransistor`, 핵심 `MOSFETChannel`) | 임계 전압 기반 3단자: 선형 K[x V_DS − V_DS²/2](1 + λ|V_DS|), 포화 (K/2) x²(1 + λ|V_DS|), RS·RD, C_GS = C_iss − C_rss, C_GD = C_rss, C_DS = C_oss − C_rss |

## 구조

각 블록은 합성 부품이다. 핵심 부품은 정적 전류식만 맡고 단자 저항과 용량은 Foundation `Resistor`, `Capacitor`를
안쪽 마디에 붙인다. 극성 p (N +1, P −1)는 극성 전압 u = p e로 식을 세워 처리한다 (야코비안에서 p가 지워진다).
MOSFET의 세 용량이 모두 있으면 용량 고리라서 상태 둘인 `CapacitorTriangle` 하나로 넣는다.
접합 지수는 x > 40에서 (x − 39)e⁴⁰, x < −39에서 (x + 40)e⁻³⁹로 잇고, Newton 걸음은 접합마다 pnjlim으로 줄인다.

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 문서에 없는 부분의 가정:
- BJT 데이터시트: I_S = β_F I_b / (e^{V_be/U_T} − 1), V_A = |I_c|/h_oe (문서 식 그대로, h 매개변수 측정 V_ce는 쓰지 않음).
- BJT·JFET 열 전압은 측정 온도 T_m1로 계산한다 (문서 식). 온도 보정은 I_S, β (BJT), β·V_t0·I_S (JFET), K·V_th (MOSFET)만.
- JFET 역방향 포화 전류의 부호는 음수다 (문서 식에 부호가 빠져 있어 선형 구간과 이어지도록 정함).
- JFET 데이터시트: 두 측정점이 같아야 한다 (다르면 오류). I_S = −I_gss/2 (두 게이트 접합이 역방향인 누설로 가정; 기본값으로 식 매개변수 기본값 5e-10과 같다).
- MOSFET 데이터시트 K는 선형 구간 정확식 K = I_D/((V_GS − V_th)V_DS − V_DS²/2), V_DS = I_D R_DS(on).
  V_DS < 0은 D와 S를 바꾼 대칭식이다. C_oss < C_rss면 C_DS = 0 (기본값 C_oss = 0).
- P형 기본값은 N형 값의 부호를 바꾼 것이다.
- 없는 것: BJT 전송 시간 (TF, TR ≠ 0은 오류), 두 번째 측정 온도로 정하는 온도 매개변수, MOSFET 표면 전위 모델·4단자·몸체 다이오드·표 용량·리드 인덕턴스, 열 포트, 고장.

## 시험 모델 (`benchmarks/lib_electrical/transistors_fixtures.jl`)

모든 원천은 t = 0에서 0인 사인 (입력 1 kHz, 전원 250 Hz, 드레인 구동 750 Hz), 2 ms.
- Q1 NPN 데이터시트 기본값 (차단·능동·포화), Q2 PNP 식 매개변수 + 온도.
- Q3 N-JFET 데이터시트 기본값 (게이트 접합 켜짐, 핀치오프), Q4 P-JFET 식 매개변수 + 온도 (V_DS 부호 바뀜).
- Q5 N-MOSFET 데이터시트 기본값, Q6 P-MOSFET 식 매개변수 + 온도 + C_oss (용량 고리, V_DS 부호 바뀜).

## 합격 기준

- BDF와 NDF (rtol 1e-10)의 결과가 따로 쓴 회로 풀이 기준해 (NDF rtol 1e-12)와 상대 오차 1e-8 안에 든다.
