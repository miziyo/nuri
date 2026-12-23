# 171 문제 기록 — 반도체 블록의 Simscape 직접 대조 (정확도 감사 2차)

170 (전동기)과 같은 방법으로 반도체 사례 35개를 Simscape Electrical R2026a와 비교했다 (2026-12-23~24).

- 스크립트: `benchmarks/matlab/simscape_lib_electrical_semiconductors.m`. 기록: `benchmarks/data/simscape_lib_electrical_*.csv`.
- 한계 (1e-5), fixture, Julia 코드는 바꾸지 않았다. Thyristor, LDMOS, N-Channel IGBT, Fully Differential Op-Amp은 311y의 일이라 뺐다.
- 결과: 14개 통과, 21개 실패. 실패 가운데 2개 (SPICE MOS M1, P1)는 기록의 반올림 잡음이고 19개는 실제 차이다.
- Simscape가 나타내지 못하는 사례는 없다.

## 찾은 차이

원인은 모두 두 단계로 확인했다. 먼저 소자 단자에 이상 전압원을 걸어 전류 곡선을 쟀다. 그다음 fixture 기준해의 사본에서 그 식만 바꾸어
기록과 다시 비교했다. "바꾼 뒤"는 그 결과다. Julia 코드는 고치지 않았으므로 상태는 모두 결정 대기다.

| 번호 | 블록 | 차이 | 사례와 크기 | 바꾼 뒤 |
|---|---|---|---|---|
| 1 | NPN·PNP Bipolar Transistor | 데이터시트 값에서 매개변수를 구하는 방법이 다르다 (아래 식) | Q1 0.14 | 8.0e-6 |
| 2 | NPN·PNP Bipolar Transistor, N·P-Channel JFET | 온도 모델을 켜면 열전압 kT/q도 모의 온도로 계산한다. Nuri는 측정 온도를 쓴다 | Q2 0.18, Q4 0.16 | Q2 3.7e-7, Q4 4.3e-8 |
| 3 | N·P-Channel JFET | 게이트-드레인 접합 전류가 드레인에 두 번 들어가고, 그만큼 소스에서 빠진다 | Q3 1.0e-4 | 1.3e-6 |
| 4 | N·P-Channel MOSFET | 데이터시트의 R_DS(on)은 단자 저항 RS + RD를 포함한다. Nuri는 채널 저항으로 보고 RS + RD를 더한다 | Q5 0.25 | 1.4e-10 |
| 5 | PMOS (·NMOS) Capacitor | 고주파 반전 용량은 문턱에서의 용량 그대로다. Nuri는 C_ox와 직렬로 한 번 더 합성한다 | M2 2.0e-2 | 9.5e-10 |
| 6 | SPICE Diode | Nuri는 AREA를 두 번 곱한다. GMIN에는 SCALE을 곱한다 (아래 "고칠 식") | E4 5.3e-3 | 1.5e-10 |
| 7 | SPICE Diode | 접합 용량은 직렬 저항 RS의 안쪽이 아니라 두 단자 사이에 있다. 확산 전하는 접합 전류를 따른다 | E3 5.7e-4 | 7.6e-9 |
| 8 | SPICE NJFET·PJFET | BETA에 온도 보정이 없다. Nuri는 T/TMEAS를 곱한다 | J2 0.10 | 1.2e-11 |
| 9 | SPICE NMOS·PMOS Level 3 | 채널 길이 변조의 포화 컨덕턴스에 속도 포화를 반영한 뒤의 전류를 쓴다. Nuri는 반영하기 전의 전류를 쓴다 | M2 4.9e-3, M4 1.2e-3, P2 8.1e-5 | 3.2e-8 이하 (M2의 벌크 전류는 1.8e-5, 잡음) |
| 10 | SPICE 소자 전체 | 옛 SPICE의 상수를 쓴다: q = 1.6021918e-19 C, k = 1.3806226e-23 J/K. 열전압이 3e-5만큼 작다 | N1·P1 3.1e-5, N2 6.5e-5, P2 2.8e-5 | 1.4e-10 이하 |
| 11 | Light-Emitting Diode | 두 I-V 점은 단자 전압이다 (R_S의 전압 강하를 뺀다). 광 출력은 0보다 작아지지 않는다 | O1 3.8e-3 | 8.3e-12 |
| 12 | Photodiode | 순방향 I-V 점도 단자 전압이다 | O2 7.7e-3 | 7.1e-6 |
| 13 | Pressure Transducer | 압력이 0 아래로 가면 먼저 0으로 자르고 그 값을 필터에 넣는다. Nuri는 필터 뒤에서만 자른다 | O3 6.5e-2 | 2.8e-10 |

1번의 식 (V_be, I_b는 데이터시트 점, U = kT/q):

- 접합 전압은 단자 전압에서 I_b·RB를 뺀 값이다. I_S/β_F = I_b / (exp((V_be − I_b RB)/U) − 1).
- h 매개변수를 잰 점의 V_be,h = U ln((I_c/h_fe)/(I_S/β_F) + 1).
- V_A = I_c/h_oe − V_ce + V_be,h. β_F = h_fe / (1 + (V_ce − V_be,h − U)/V_A). Nuri는 V_A = I_c/h_oe, β_F = h_fe로 둔다.

3번은 물리보다 블록의 특징으로 보인다. 역방향 누설이 드레인에서 두 배, 소스에서 부호가 반대다. 세 전류의 합은 0이다. 같게 할지는 정해야 한다.

매개변수 부호 약속도 하나 다르다. 블록의 SPICE PMOS는 증가형의 VTO가 음수다. Nuri의 `SpicePMOS`는 극성을 뒤집은 값 (양수)을 받는다.
P1과 P2는 블록에 −1을 넣어 같은 소자로 비교했다. SPICE PJFET의 VTO는 두 도구가 같다 (−2).

## 비교 결과

최대 상대 오차는 두 적분기 중 큰 쪽이다. 기록 변화는 Simscape 허용 오차를 10배 바꿨을 때 기록이 바뀐 양이다.
기본은 10배 줄인 것이고, 줄이면 풀리지 않는 6개 (Q6, E3, N3, SPICE BJT P2, SPICE MOS M3, P2)는 10배 늘린 것이다.

| 사례 | 최대 상대 오차 | 기록 변화 | 결과 | 원인 |
|---|---|---|---|---|
| transistors Q1 NPN 데이터시트 | 0.14 | 5.9e-11 | 실패 | 1 |
| Q2 PNP 350 K | 0.18 | 2.9e-11 | 실패 | 2 |
| Q3 N-JFET 데이터시트 | 1.0e-4 | 9.4e-12 | 실패 | 3 |
| Q4 P-JFET 320 K | 0.16 | 3.6e-12 | 실패 | 2, 3 |
| Q5 N-MOSFET 데이터시트 | 0.25 | 1.2e-10 | 실패 | 4 |
| Q6 P-MOSFET 식 매개변수, 350 K | 1.3e-10 | 8.2e-10 | 통과 | |
| switching_devices D1 사이리스터 | 8.1e-12 | 1.4e-16 | 통과 | |
| D2 이상 스위치, MOSFET, IGBT | 1.6e-11 | 0 | 통과 | |
| D3 GTO | 8.1e-12 | 1.4e-16 | 통과 | |
| D4 Half-Bridge | 1.4e-16 | 1.4e-16 | 통과 | |
| diodes E1 구간 선형 | 3.5e-15 | 1.8e-16 | 통과 | |
| E2 지수, 50 °C, 항복 | 1.4e-8 | 8.3e-12 | 통과 | |
| E3 SPICE Diode 용량 | 5.7e-4 | 4.4e-7 | 실패 | 7, 10 |
| E4 SPICE Diode 면적 | 5.3e-3 | 6.2e-12 | 실패 | 6, 10 |
| mos_capacitors M1 NMOS | 1.9e-9 | 4.1e-10 | 통과 | |
| M2 PMOS 고주파, 320 K | 2.0e-2 | 9.5e-10 | 실패 | 5 |
| spice_bjt N1 | 3.1e-5 | 5.4e-12 | 실패 | 10 |
| N2 | 6.5e-5 | 6.3e-12 | 실패 | 10 |
| N3 전하 | 9.1e-6 | 2.8e-10 | 통과 | 10과 남은 8.5e-6 (원인 모름) |
| P1 | 3.1e-5 | 4.5e-12 | 실패 | 10 |
| P2 전하 | 2.8e-5 | 4.8e-9 | 실패 | 10 |
| spice_jfet J1 | 1.3e-8 | 1.6e-8 | 통과 | |
| J2 350 K | 0.10 | 1.2e-11 | 실패 | 8, 10 |
| J3 전하 | 2.5e-8 | 1.9e-8 | 통과 | |
| P1 | 1.6e-8 | 2.6e-8 | 통과 | |
| P2 전하 | 2.8e-8 | 2.2e-8 | 통과 | |
| spice_mos M1 Level 1 | 1.9e-5 | 2.4e-5 | 실패 | 기록 잡음 |
| M2 Level 3 | 4.9e-3 | 2.4e-5 | 실패 | 9 |
| M3 Level 1 전하 | 4.3e-9 | 2.4e-8 | 통과 | |
| M4 Level 3 전하 | 1.2e-3 | 1.7e-10 | 실패 | 9 |
| P1 Level 1 | 1.9e-5 | 2.4e-5 | 실패 | 기록 잡음 |
| P2 Level 3 전하 | 8.1e-5 | 1.8e-7 | 실패 | 9 |
| optoelectronics O1 LED | 3.8e-3 | 8.1e-12 | 실패 | 11 |
| O2 Photodiode | 7.7e-3 | 8.8e-12 | 실패 | 12 |
| O3 Pressure Transducer | 6.5e-2 | 2.7e-10 | 실패 | 13 |

SPICE MOS M1, P1의 잡음: 벌크 전류는 6.4e-12 A이고 차이는 1e-16 A다. 드레인 전류는 1e-13 안에서 맞는다.
mA 전류의 합에서 pA 전류를 구하므로 배정밀도의 한계다. 허용 오차를 더 줄여도 나아지지 않는다.

## Simscape 모델을 만들며 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| E2가 처음에 0.17 다름 | 항복 선택지 (ZenerEnable)가 기본으로 꺼져 있었다. 이때 BV는 쓰이지 않는다 | 켬 | 해결 |
| 접합·게이트 용량이 큰 9개가 t = 0 근처에서 멈춤 | 걸음이 반올림 한계까지 줄어든다 | 사례마다 끝까지 풀리는 가장 엄격한 설정을 씀 (`build_case`) | 해결 |
| SPICE MOS P2는 RelTol 1e-9에서도 풀리지 않음 | 위와 같다 | RelTol 1e-8, 영점 교차 검출 끔. 기록 변화 1.8e-7 | 받아들임 |
| Half-Bridge 게이트 연결 거부 | 게이트 입력은 크기 2의 물리 신호 (가로 벡터)다 | PS Concatenate (`catColumns`) | 해결 |
| LED, Photodiode에 접합 용량이 있음 | 기본값 20 pF, 60 pF. Nuri 모델에는 없다 | CJ = 0으로 둠 | 해결 |

기본값 차이: P형 소자 (P-JFET, P-MOSFET, PMOS Capacitor)의 블록 기본값은 N형의 부호만 바꾼 값이 아니다. Nuri는 부호만 바꾼 값을 쓴다.
시험 모델은 P형의 값을 모두 직접 지정했으므로 위 비교에는 영향이 없다.

## 고칠 식 (2026-12-24 추가)

기준식 사본에서 바꾼 줄은 `171-reference-changes.diff`에 있다. 1~13번을 모두 넣었고, 바꾼 기준식은 기록과 위 표의 "바꾼 뒤"만큼 맞는다.
fixture는 고치지 않았다. diff는 참고 자료다. 아래는 6, 7, 9번의 식이다.

**6번, SPICE Diode의 면적** (AREA 2, SCALE 3으로 IS, ISR, IKF, IBV를 하나씩 켜고 단자 전류를 쟀다). m = AREA · SCALE, v는 접합 전압이다.

    I_d = m I_n K_inj + m I_r K_gen − m IBV exp(−(v + BV)/U) + SCALE · GMIN · v
    I_n = IS (exp(v/(N U)) − 1),   I_r = ISR (exp(v/(NR U)) − 1),   K_inj = sqrt(IKF/(IKF + I_n))
    K_gen = ((1 − v/VJ)² + 0.005)^(M/2),   직렬 저항 = RS/m

- IS, ISR, IKF, IBV에는 모두 m이 곱해진다. K_inj에서는 m이 약분된다. Nuri는 이 전류 전체에 AREA를 한 번 더 곱한다.
- GMIN에는 SCALE만 곱해진다 (잰 값 3.0, AREA를 곱하면 6). 처음에 이 문서는 AREA·SCALE이라고 적었는데 틀렸다.
  SCALE만 곱하면 E4의 차이도 1.5e-10에서 6.3e-12로 준다.
- IBVL (낮은 전류의 항복)은 확인하지 않았다.

**7번, SPICE Diode의 전하.** 전하는 두 단자 (애노드–캐소드) 사이에 있고, 직렬 저항 RS는 접합 전류만 흐른다. u는 단자 전압이다.

    i = I_d(v) + d/dt [Q_dep(u) + TT · I_fwd(v)],   u = v + RS · I_d(v)

- 공핍 전하 Q_dep는 단자 전압 u를 본다.
- 확산 전하는 접합 전압 v에서의 순방향 전류 I_fwd = I_n K_inj + I_r K_gen에 TT를 곱한 값이다. 항복 전류와 GMIN 전류는 넣지 않는다.
- E3만으로 확인했다 (AREA = SCALE = 1, 7.6e-9). 면적이 1이 아닐 때의 전하는 재지 않았다.

**9번, SPICE MOS Level 3의 채널 길이 변조.** 바뀌는 변수는 g_dsat 식의 전류 하나다.

    I₀ = β F_g (V_gsx − V_th − (1 + F_b)/2 · V_dsx) V_dsx          (속도 포화를 넣기 전, 코드의 ids0)
    I₁ = I₀ / (1 + s V_dsx),   s = U0 F_g/(L_eff VMAX)              (속도 포화를 넣은 뒤, 코드의 ids)
    g_dsat = max(1e-12, I₁ · s · (1 − 1/(1 + s V_dsx)))             (Nuri는 I₁ 자리에 I₀을 쓴다)

ΔL 식의 I₁/(2 L_eff g_dsat)에 들어가는 전류는 두 도구 모두 I₁이다.
