# 311y PC 측정: 동기기, 사이리스터, LDMOS, IGBT, 완전 차동 연산증폭기

Simscape Electrical R2026a 블록을 밖에서 측정한 결과다. MathWorks 원본은 열지 않았다.
근거는 단자 측정, 시뮬레이션 기록 (SimscapeLog), 블록의 기준값 표시 기능이다.

- 스크립트: `benchmarks/matlab/lib_electrical_311y_probe.m` (모든 사례를 다시 만든다. 약 10분)
- 기록: `benchmarks/data/simscape_lib_electrical_311y_<사례>.csv` 37개. 첫 열은 `t` [s]다.
- 풀이기: ode23t, RelTol 1e-8, AbsTol 1e-10. 국소 풀이기는 쓰지 않았다.
  예외: 정상 상태 무부하 동기기 (A1s, A3, B1s)는 ode15s, 연산증폭기 열린 루프 (G2~G6)는 daessc다.

확실한 정도를 이렇게 구분한다.

- **대조함**: 식을 따로 계산해서 기록과 비교했다. 차이를 숫자로 적는다.
- **읽음**: 블록 기록이나 기준값 표시에서 숫자를 읽었다.
- **추정**: 결과와 맞지만 다른 식일 수도 있다.

## 1. 동기기 (Round Rotor, Salient Pole)

### 포트와 매개변수

- 확장 포트 순서: LConn = [fd+, fd−, R, C], RConn = [pu (물리 신호), a, b, c, n].
- `port_option` = `ee.enum.threePhasePort.expanded`.
- 정격: `SRated`, `VRated`, `FRated`, `nPolePairs`.
- fundamental 매개변수: `Ladu`, `Laqu`, `L0`, `Ll`, `Ra`, `Lfd`, `Rfd`, `L1d`, `R1d`, `L1q`, `R1q`. 원통형은 `L2q`, `R2q`가 더 있다.
- `param_option`: `ee.enum.sm.parameterization.fundamental` (1), `standard` (2).
- `zero_sequence`: `ee.enum.park.zerosequence.exclude` (0), `include` (1).
- `axes_param`: `ee.enum.rotorangle.qaxis` (1), `daxis` (2, 기본).
- `saturation_option`: `ee.enum.saturation.exclude` (0, 기본), `include` (1).
- `initialization_option`:

| 값 | 화면 글 (영어) |
|---|---|
| `ee.enum.sm.initialization.mechanical` (1) | Set targets for rotor angle and Park's transform variables |
| `ee.enum.sm.initialization.electrical` (2, 기본) | Set real power, reactive power, terminal voltage, and terminal phase |
| `ee.enum.sm.initialization.steadystate` (3) | Set targets for load flow variables |

- `mechanical`의 초기값 변수: `pu_psid`, `pu_psiq`, `pu_psifd`, `pu_psi1d`, `pu_psi1q`, `pu_psi2q` (원통형만), `angular_position_diff`.
  전류가 아니라 자속이다. 기본 우선순위는 None이다. 스크립트는 모두 High로 준다. 각의 기본값은 0이 아니므로 0 deg로 정했다.

### 기준값 (읽음, 기록으로도 확인)

10 kVA, 400 V, 50 Hz, 극쌍 2에서:

| 양 | 식 | 값 |
|---|---|---|
| 고정자 전압 (상, 최대) | V√2/√3 | 326.5986 V |
| 고정자 전류 (최대) | 2S/(3 v_base) | 20.41241 A |
| 고정자 임피던스 | v/i | 16 Ω |
| 자속 | v_base/ω_e | 1.039596 V·s |
| 토크 | S/ω_mech | 63.66198 N·m |

계자 기준은 두 가지가 있다.

| 양 | 식 (계자 입력 = 전류) | 원통형 | 돌극형 |
|---|---|---|---|
| 무부하 정격 전류 I_fd0 | `baseIfd` | 1300 A | 1000 A |
| 무부하 정격 전압 E_fd0 | (R_fd/L_adu)·e_base | 1.674911 mV | 7.407407 mV |
| 상호 pu 전류 기준 i_base | L_adu·I_fd0 | 2158 A | 900 A |
| 상호 pu 전압 기준 e_base | S/i_base | 4.633920 V | 11.11111 V |

블록의 식 (R_fd = 0.0006 pu 등)은 상호 pu 기준 (i_base, e_base)을 쓴다.
`baseIfd`는 i_base가 아니다. 무부하에서 정격 전압을 내는 실제 계자 전류다.

### 운동 방정식 (대조함)

θ = ∫ω_e dt + (극쌍)·`angular_position_diff`. `daxis`에서 θ = 0이면 d축이 a상 축과 같다. 전류는 기계에서 나가는 쪽이 +다.

- 변환: x_d = (2/3) Σ x_k cos(θ − 2πk/3), x_q = −(2/3) Σ x_k sin(θ − 2πk/3).
- ψ_d = −(L_ad + L_l) i_d + L_ad (i_fd + i_1d), ψ_q = −(L_aq + L_l) i_q + L_aq (i_1q + i_2q).
- ψ_fd = L_ad (−i_d + i_1d) + (L_ad + L_fd) i_fd. 댐퍼 권선도 같은 꼴이다. 모든 회전자 권선의 상호 항은 L_ad 또는 L_aq 하나다.
- dψ_d/dt = ω_b (v_d + R_a i_d) + ω_e ψ_q, dψ_q/dt = ω_b (v_q + R_a i_q) − ω_e ψ_d.
- dψ_fd/dt = ω_b (e_fd − R_fd i_fd), dψ_1d/dt = −ω_b R_1d i_1d (q축 댐퍼도 같다).
- 축에서 R로 들어가는 토크 = T_base (ψ_d i_q − ψ_q i_d). 발전할 때 (속도 +) 양수다.

이 식을 Radau 5차 (rtol 1e-10)로 따로 풀어 기록과 비교했다.

| 사례 | 자속 최대 차이 [pu] | v_a 최대 차이 [V] | i_fd 상대 차이 |
|---|---|---|---|
| A1 무부하, 3 s | 1.4e-11 | 1.7e-8 | 2.4e-10 |
| A2 부하 10 Ω, 자속 0에서, 2 s | 8.1e-10 | 4.8e-7 | 5.5e-9 |
| A2s 부하 10 Ω, 무부하 정격 자속에서, 2 s | 1.4e-7 | 7.8e-5 | 7.5e-8 |
| B1 | 2.1e-11 | 1.8e-8 | 9.4e-11 |
| B2 | 9.4e-10 | 5.6e-7 | 3.5e-9 |
| B2s | 1.6e-7 | 8.0e-5 | 6.5e-8 |

- 영상 성분은 확인하지 않았다. 모든 부하가 대칭이라 영상 전류가 0이다.
- `gmin` (1e-6 S)은 각 상과 접지 사이에 있지 않다. 상마다 1e-6 S를 더하면 A1의 차이가 5e-6 pu로 커진다.
  중성점과 접지 사이에 있다고 추정한다. 이 측정은 중성점을 접지해서 구분할 수 없다.

### 3 s는 정상 상태가 아니다

계자 시정수는 (L_ad + L_fd)/(ω_b R_fd) = 9.7 s (원통형)다. A1은 3 s에 정격의 26 %, B1은 38 %까지 오른다.
그래서 정상 상태 자속에서 시작하는 A1s, B1s를 더했다. 자속은 ψ_d = ψ_1d = 1, ψ_fd = (L_ad + L_fd)/L_ad다.
결과: 상 전압 최댓값 326.5986 V, i_fd = 1300 A (원통형), 1000 A (돌극형)가 그대로 유지된다. 계자 기준식이 맞다는 증거다.

### A3: 계자 입력 설정의 뜻

`fieldCircuitParameterization_option` (`ee.enum.sm.fieldparameterization.voltage` = 1, `current` = 2)은 초기화 설정이 아니다.
상호 pu 기준을 정하는 방법이다. SI 단자 전압과 전류의 배율이 시뮬레이션 내내 바뀐다.

- `current`: `baseIfd` = I_fd0를 쓴다. i_base = L_adu·I_fd0.
- `voltage`: `baseEfd` = E_fd0를 쓴다. e_base = E_fd0·L_adu/R_fd, i_base = S/e_base. `baseIfd`는 쓰지 않는다.

A3a: `voltage`에 전류 방식과 같은 E_fd0를 넣었다. A1s와 같은 결과다 (전압 차이 1.4e-7 V 이하).
A3b: `voltage`에 기본값 92.95 V를 넣고 단자에 92.95 V를 걸었다. 고정자 결과는 같고 i_fd만 0.02342533 A다.
이 값은 S·R_fd/(L_adu²·E_fd0)와 같다. pu 거동은 바뀌지 않는다.

## 2. 단순 동기기 (Simplified Synchronous Machine)

- 확장 포트 순서: LConn = [E, R, C], RConn = [pu, a, b, c, n].
- `param_unit` = `ee.enum.unit.si` (2) 또는 `pu` (1). SI이면 입력은 `E_si` [V], 매개변수는 `R_si`, `L_si`다.
- 초기값 변수: `pu_psid`, `pu_psiq`, `pu_psi0`, `angular_position_diff` (옵션 이름은 1절과 같다). 자속 0이면 시작 전류가 0이다.
- **E_si는 상 전압의 최댓값이다.** 무부하 상 전압 최댓값이 299.99999 V다. 실효값이 아니다.
- 식 (대조함): e_a = E sin θ, L di/dt = e − v − R i. 전류는 기계에서 나가는 쪽이 +다. C2와 차이는 최대 1.0e-4 V다.
  pu 자속의 크기는 L i/(1.039596 V·s)다.
- θ = 0에서 v_a = 0이고 양으로 오른다. 1절의 기계는 양의 계자 전류에서 v_a = −ω ψ sin θ다. **부호가 반대다.**
- 토크: 축에서 R로 들어가는 토크 = (Σ e·i)/ω_mech. 발전할 때 양수다. C2의 정상 값은 85.18314 N·m다.
  에너지 확인: 13380.54 W (축) = 13313.97 W (부하) + 66.57 W (R 손실).

## 3. 사이리스터 (Thyristor)

- 포트: LConn = G, RConn = [A, K].
- `model_type`: `ee.enum.semiconductors.thyristorModelType.equations` (1, 기본, 화면 글 Fundamental nonlinear equations),
  `tabulated` (2, 화면 글 Lookup table). 표는 `VT_vec`, `IT_vec`다.
- 기록의 표 모델은 우리가 정한 켜짐 특성을 쓴다 (스크립트 머리 주석).

### 등가 회로 모델

기록되는 내부 변수로 회로를 읽었다.

- A – R_ON – Ai. 게이트 G – `Rgate` – Gi. Gi – `Rs` – K.
- PNP: 이미터 Ai, 베이스 X, 컬렉터 Gi. NPN: 컬렉터 X, 베이스 Gi, 이미터 K.
- Ai – K 사이의 누설 소자는 전류가 ±I_DRM에서 포화한다. X – K와 Ai – Gi에 각각 4 GΩ이 있다.
- 각 트랜지스터는 직렬 저항 (베이스 10 mΩ, 컬렉터 10 mΩ, 이미터 0.1 mΩ)을 가진다.
- 트랜지스터 식 (저장된 점에서 확인, 유효 숫자 6자리 이상):
  I_cc = I_s (exp(v_be/V_t) − 1), I_ec = I_s (exp(v_bc/V_t) − 1), i_c = I_cc − I_ec − I_ec/β_R, i_b = I_cc/β_F + I_ec/β_R. V_t = 25.6926 mV (25 °C).

| 양 | NPN | PNP | 근거 |
|---|---|---|---|
| I_s | 8.08979e-12 A | 8.08979e-14 A | 읽음. 매개변수에서 구하는 식은 못 찾았다 |
| β_F | 10 | 1 | 곱이 `Gain`. 나누는 규칙은 `Gain` = 10에서만 봤다 |
| β_R | 1 | 1 | 읽음 |
| C_bc (상수) | C₀ | C₀ | 아래 식 |
| C_be (상수) | 20 C₀ | 5 C₀ | 읽음 |
| 천이 시간 TF | 1.7813e-7 s | 1.7813e-7 s | 읽음. `T_d`, `i_d`에서 구하는 식은 못 찾았다 |

- C₀ = (V_GT/(R_GK ∥ R_s))/(dV/dt)/4 = 1.011494 pF. 전하 기록의 1.01149 pF와 맞는다.
- Q_be = C_be v_be + TF·I_cc, Q_bc = C_bc v_bc.
- R_ON = 0.41132 Ω (읽음). 1 A에서 `v_on`이 나오게 정한 값으로 추정한다.

### 거동

| 사례 | 결과 |
|---|---|
| D1 (50 V 정상 상태에서 시작, 외부 R_GK 없음) | 게이트 펄스 전에는 꺼짐 (10.0 µA). 펄스에서 약 1~2 µs에 켜짐. 펄스 뒤 i_A = 0.490236 A, v_AK = 0.976374 V로 유지. 역전압에서 꺼지고 역전류는 약 −10~−15 µA |
| D1r (양극 전압 0 → 50 V, 1 V/µs, 외부 R_GK 없음) | **게이트 신호 없이 켜진다.** `dVdt` = 150 V/µs는 `R_GK` = 1 kΩ를 단 조건의 값이다 |
| D1k (D1r + 1 kΩ) | 펄스 전까지 꺼져 있고 펄스에서 켜진다 |
| D2 (게이트 10 mA) | v_AK = 0.6 / 1.0 / 2.0 V에서 0.98935 mA / 0.541196 A / 2.81179 A. v_AK = 0에서 i_A = −82 µA |

### 표 모델

- 켜짐: i_A는 표의 선형 보간이다. 원점과 첫 점 사이도 직선이다 (대조함, 차이 4e-15 A).
- 꺼짐: 저항 V_DRM/I_DRM = 40 MΩ 하나다. 역방향도 같다.
- 게이트 (대조함, 차이 2.3e-7 V): 직렬 `Rgate`와 다이오드. i = I_s (exp(v/V_t) − 1).
  I_s는 (`v_GT`, `i_GT`)를 지나게 정한다. I_s = i_GT/(exp((v_GT − i_GT R_gate)/V_t) − 1) = 2.16535e-16 A.
- 게이트 펄스가 끝나도 켜진 상태를 유지한다. 전류가 음이 되면 꺼진다. 꺼지는 전류가 정확히 `i_H`인지는 재지 않았다.
- 게이트를 전류원만으로 구동하면 게이트 전압이 1e290 V 크기로 발산하고 켜지지 않는다. 외부 R_GK 1 kΩ이 필요하다.

## 4. LDMOS (N, P)

- 포트: LConn = G, RConn = [D, S].
- 매개변수는 [채널, 드리프트 영역] 두 값의 벡터가 많다: `betaref`, `Vfbref`, `gamma`, `phib2ref`, `thesatref`, `Cox`. 그 밖에 `theaccdr`, `alpha`, `Vp`, `m`, `Rsref`, `Rdref`, `Rgref`, `Rdriftref`, `lambda`, `Cgso`, `Cgdo`, `Isref`, `Vbi`, `n`, `Cj0`, `TT`.
- 표면 전위 모델이다. 채널과 드리프트 영역의 경계 K가 내부 미지수다. `E_ldmos_n_static_internal`에 Vdb, Vkb, Vsb, Vgb, QG/Cox, QD/Cox가 있다.
- 읽음: Vgb = v_GS − Vfb(채널). 소스 저항은 `Rsref`. 드레인 쪽 직렬 저항은 0.0699 Ω = `Rdref` − `Rsref`.
- 상태 변수는 QG/Cox와 QD/Cox다. 전류 식은 확인하지 않았다. 문서 식을 구현한 뒤 Vkb로 두 영역을 따로 비교한다.
- P채널은 N채널의 부호를 모두 바꾼 것과 같다 (정특성 차이 6e-9 A 이하, 스위칭 차이 1e-6 V 이하).

| v_DS = 20 V | v_GS 2 V | 4 V | 6 V | 8 V |
|---|---|---|---|---|
| i_D [A] | 5.345e-9 | 1.224354 | 17.02424 | 54.69140 |

- v_DS = 0에서 i_D가 정확히 0이 아니다 (v_GS = 8 V에서 −2.1 µA). 구현이 0을 내면 이 점에서 차이가 난다.

## 5. N채널 IGBT

- 포트: LConn = G, RConn = [C, E].
- `model_type`: `ee.enum.igbt.parameterization.equation` (1, 기본), `lookuptable2D` (2), `lookuptable3D` (3).
- `C_param`: `ee.enum.igbt.capacitanceParam.fixedciss` (1, 기본), `fixedcge` (2), `tabulatedciss` (3), `tabluatedcge` (4, Simscape의 철자 그대로).
- 구조 (읽음): PNP (이미터 = 컬렉터 단자 쪽, 베이스 = MOSFET 드레인)와 N채널 MOSFET. R_C, R_E는 전체 전류가 흐른다. MOSFET 게이트 전압은 R_E 전압 강하를 뺀 값이다.
- C_GE = Cies − Cres, C_GC = Cres (기본 설정, 상수).

식 (순방향):

- I_cc = I_s (exp(v_eb/V_t) − 1), i_b = I_cc/BF − I_s/BR = i_MOS.
- i_c = (I_cc + I_s)(1 + v_cb/VAF) + I_s/BR, 단자 전류 I = i_c + i_b. 여기서 BR = 1이다.
- MOSFET: v_o = v_ge' − V_th. 선형 영역 K (v_o v_ds − v_ds²/2), 포화 영역 K v_o²/2. 채널 길이 변조는 없다.

데이터시트 값에서 매개변수를 구하는 방법:

- **I_s (대조함):** 베이스 개방 (i_MOS = 0)에서 v_CE = `Vces`일 때 전류가 `Ices`다.
  v_eb = V_t ln(1 + BF/BR), I_s = Ices/[(BF/BR + 1)(1 + (Vces − v_eb)/VAF) + 1/BR] = 9.7573236e-6 A. 기록과 8자리가 같다.
- **K (추정):** (`Vge_sat`, `Vce_sat`, `Ice_sat`)이 위 식을 만족하게 풀면 K = 1.972819 A/V²다. 기록에서 구한 K는 1.972641이다.
  상대 차이 9e-5가 남는다. Simscape가 K를 구할 때 쓰는 근사를 찾지 못했다.
- 이 I_s와 K로 계산한 정특성은 기록과 최대 0.05 A 차이 난다 (1306 A 가운데. 0.5~5 V, 게이트 전압 4개). 차이는 K에서 온다.

## 6. 완전 차동 연산증폭기 (Fully Differential Op-Amp)

- 포트: LConn = [−, cm, +], RConn = [출력 +, 출력 −].
- 매개변수: `A`, `f`, `Rdiff`, `Cdiff`, `Rcom`, `Ccom`, `Rout`, `Vmin`, `Vmax`, `Vdotdiff`, `Rocm`, `Vs_neg`, `Vs_pos`, `V0`.
- 식 (추정, 아래 기록을 모두 설명한다): 출력마다 상태 s±가 하나씩 있다. 출력± = v_cm + s±이고, 그 뒤에 직렬 `Rout`가 있다.
  ds±/dt = 2πf (±A v_in/2 − s±), v_in = v_+ − v_−. |ds±/dt| ≤ `Vdotdiff`/2.
  출력이 `Vmax` 이상이고 s±가 커지려 하면 멈춘다. `Vmin` 이하이고 작아지려 할 때도 멈춘다.

| 항목 | 결과 |
|---|---|
| 직류 이득 | (출력+ − 출력−)/(v_+ − v_−) = A = 1000 |
| 극점 | **`f`는 열린 루프 극점이다.** 이득·대역폭 곱이 아니다 (측정한 지연 1.061e-10 s = 1/(2πf)) |
| 슬루 | `Vdotdiff`는 차동 출력 기준이다. 출력 하나는 절반이다. 기록: 출력 하나 2.5 V/ns, 차동 5 V/ns |
| 제한 | 출력마다 따로, 접지 기준 절대 전압으로 막는다. cm 0.5 V (G2b)에서 출력은 1.4 V와 −1.4 V에서 멈춘다 |
| 공통 모드 | 차동 입력이 0이면 두 출력 = cm 단자 전압. cm이 ±6 V이면 출력도 ±6 V다 (G3). `Vmin`, `Vmax`로 막지 않는다 |
| cm 단자 | 두 공급 전압의 중간과 `Rocm`으로 이어진다. 개방하면 (Vs_pos + Vs_neg)/2가 된다 (G1c: 0 V, G1d: 1 V) |
| 입력 공통 모드 | 출력에 영향이 없다 (G4) |
| 입력 저항 | 각 입력 – `Rdiff`/2 – 중간점, 중간점 – (`Rcom` − `Rdiff`/2) – 접지. 그래서 `Rcom`은 다른 입력을 개방했을 때 한 입력의 저항이다. 측정: 두 입력을 함께 구동하면 입력마다 1.35 MΩ |
| 입력 용량 | 같은 꼴: 2 `Cdiff`가 두 개, 중간점과 접지 사이는 1/(1/`Ccom` − 1/(2 `Cdiff`)) |

제한이 단순한 자르기가 아니라는 증거는 G2c다 (cm 2 V, 차동 입력 0 → −12 → +12 mV).
출력 −는 2 V에서 시작하고, 커지려는 동안 2 V에 그대로 있다. 1.4 V로 잘리지 않는다.
입력이 양수가 되면 출력 −는 2 V − A v_in/2로 내려간다. 출력 +는 −1.4 V까지 내려갔다가 올라와 1.4 V에서 멈춘다.

G3에 차동 입력 1.5 mV를 더한 사례 (G3b)는 실패했다. 출력이 제한에 닿은 채로 cm이 움직이기 때문으로 추정한다.
1 ms 직선 (daessc)은 60 s 안에 끝나지 않았다. 10 µs 직선 (daessc, ode15s)은 t = 5.17 µs에서 연속 영점 교차 1000번 오류로 멈췄다.

닫힌 루프 이득 (1 kΩ/10 kΩ)은 9.8910이다. 유한 이득 식 10/(1 + 11/A) = 9.8912와 `Rout`의 영향으로 설명된다.

## 7. 겪은 문제

| 번호 | 단계 | 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|---|---|
| 1 | 모형 | 회전 축 연결이 도메인 오류로 실패했다 | Ideal Torque Sensor의 C 단자는 RConn(1)이다 | 연결을 고쳤다 | 해결 |
| 2 | 모형 | 게이트 전압이 −870 V가 되고 사이리스터가 게이트로 켜지지 않았다 | Controlled Current Source는 LConn(1)에서 전류가 나온다. 반대로 연결했다 | 연결을 바꿨다 | 해결 |
| 3 | 풀이기 | LDMOS가 폭 0인 게이트 계단에서 "과도적 초기화가 수렴하지 못했습니다" 오류를 냈다. ode23t, ode15s, daessc 모두 같았다 | 블록의 내부 방정식이 게이트 전류의 순간 변화를 풀지 못한다 | 게이트 전원을 10 ns 직선으로 바꿨다. IGBT도 같게 했다 | 우회 |
| 4 | 풀이기 | daessc가 돌극형 B1s와 IGBT 정특성에서 10분 넘게 끝나지 않았다 | 걸음을 아주 작게 줄였다 | ode23t를 기본으로 했다. 짧은 사례에서 ode15s와 비교했다 (B1 전압 차이 4e-9 V, IGBT 전류 차이 2e-6 A) | 해결 |
| 5 | 풀이기 | 원통형 A1s가 ode23t에서 끝나지 않았다. 연산증폭기 열린 루프도 1 s 직선 입력에서 끝나지 않았다 | 부하 1 MΩ과 극점 1.5 GHz의 빠른 시정수 | A1s는 ode15s를 썼다. 연산증폭기는 daessc와 1 ms 직선 입력을 썼다 | 해결 |
| 6 | 사이리스터 | 외부 R_GK가 없으면 1 V/µs에서도 저절로 켜졌다 | `dVdt`는 R_GK 1 kΩ 조건의 값이다 | D1 (정상 상태 시작), D1r, D1k로 나누었다 | 해결 |
| 7 | 사이리스터 | 표 모델의 게이트 전압이 발산했다 | 게이트를 전류원만으로 구동했다 | 표 모델은 R_GK 1 kΩ을 단 사례만 남겼다 | 우회 |
| 8 | 연산증폭기 | G5, G6의 계단 시각 한 줄에서 입력 전류가 500 A, 50 kA다 | 입력 용량에 전압 계단을 직접 걸었다 | 그대로 둔다. 비교할 때 t = 1 ns 줄의 입력 전류를 뺀다 | 받아들임 |
| 9 | 연산증폭기 | G3b가 끝나지 않았다 | 출력이 제한에 닿은 채로 cm이 움직인다 | 사례를 뺐다. 제한 식은 G2b, G2c, G3으로 정했다 | 받아들임 |
| 10 | 동기기 | 무부하 3 s에 정격 전압이 되지 않았다 | 계자 시정수가 9.7 s다 | 정상 상태 자속에서 시작하는 사례를 더했다 | 해결 |

## 8. 남은 일

- 사이리스터: I_s, TF, R_ON을 매개변수에서 구하는 식.
- IGBT: K의 9e-5 차이.
- LDMOS: 전류와 전하 식의 대조.
- 연산증폭기: 제한에 닿은 상태에서 cm이 바뀔 때의 거동 (G3b 실패).
- 동기기: 영상 성분, 포화, `gmin`의 위치.
