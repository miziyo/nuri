# 304c Electrical Diode, SPICE Diode

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Diode (Semiconductors & Converters) | `EEDiode` | 구간 선형: 꺼짐 i = G_off v, 켜짐 i = (v − V_f)/R_on + G_off V_f, 선택 Zener i = (v + BV)/R_z + … (모드 0·1·2). 지수: i = I_S (e^{v/(N V_t)} − 1), I_S·BV 온도 보정, 직렬·병렬 개수 |
| SPICE Diode (SPICE Semiconductors) | `SpiceDiode` | SPICE 접합식 (IS, N, ISR, NR, IKF 고주입, BV·IBV·IBVL 항복), 직렬 저항 RS, 선택 접합·확산 용량 C(v_d) = CJO(1 − v_d/VJ)^{−M} (FC 넘으면 직선 연장) + TT dI_d/dv_d, AREA·SCALE, 온도 보정 (XTI, EG, TIKF, TRS1/2, TBV1/2) |

## 모드 전환

구간 선형은 감시 함수 2개 (방향 +1)를 쓴다. 감시 함수는 "전환 요구" 값이다. 지금 모드를 떠나야 할 때 양수가 된다.
지수 모델과 SPICE는 모드가 없고 Newton 걸음을 pnjlim으로 줄인다.

## 용량이 있을 때 (SPICE)

접합 전압 v_d를 상태로 둔다. C(v_d) dv_d/dt = i − I_d(v_d). i는 내부 변수다.

## 식의 출처와 가정

MathWorks 문서 페이지 (ee_lib 원본은 암호화 .sscp). 가정:
- 전하 동특성 (역회복), 표 I-V, 열 포트·열 손실, 고장 선택지는 없다. Electrical Diode의 접합 용량도 없다.
- SPICE 열 전압 V_t는 모의 온도 T_s로 계산한다. GMIN 기본값은 1e-12 S다 (문서 값과 대조 필요).

## 시험 모델 (`benchmarks/lib_electrical/diodes_fixtures.jl`)

- E1: 구간 선형 + Zener (V_f 0.6, R_on 0.3, BV 5, R_z 1), 10 sin(2π 50 t) V, 100 Ω.
- E2: 지수 두 점 기본값, T_s 50 °C, BV 8 V (TCV 0.01 V/K), 직렬 2·병렬 3, 20 sin(2π 50 t) V, 100 Ω.
- E3: SPICE 용량 있음 (CJO 1e-7, TT 1e-6, RS 1, IKF 0.1, ISR 1e-12, BV 6, IBV 1e-6, TOFFSET 25 K), 8 sin(2π 1 kHz t) V, 100 Ω.
- E4: SPICE 용량 없음 (AREA 2, SCALE 3, N 1.5, RS 0.5), 5 sin(2π 50 t) V, 50 Ω.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다. E1 모드 바뀜 8.
