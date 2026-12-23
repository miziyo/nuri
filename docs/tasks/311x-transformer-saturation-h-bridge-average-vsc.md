# 311x 3상 변압기 포화, H-Bridge, Average-Value Voltage Source Converter (Three-Phase)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Two-/Three-Winding Transformer (Three-Phase) 포화 (선택지) | `saturation=true` | 311p·311q와 같음 | — |
| H-Bridge | `HBridge` | PWM, REF, REV, BRK, +, − | — |
| Average-Value Voltage Source Converter (Three-Phase) | `AverageValueVoltageSourceConverterThreePhase` | a, b, c, +, − | m_a, m_b, m_c |

케이스 파일 type: `h_bridge`, `average_value_voltage_source_converter_three_phase` (변압기 포화 키는 311p·311q 등록).

## 식 출처

MathWorks 문서 식과 PC Simscape (R2026a) 측정 (`benchmarks/matlab/lib_electrical_311x_probe.m`, PR #206의 커밋).
문서에 없는 것은 PC가 기록과 simlog 변수로 찾았다.

### 3상 변압기 포화
- 다리 릴럭턴스 R = n₁²/L_m 자리를 표로 바꾼다: F = n₁ i_b 표(φ/φ_b), i_b = √2 (S/3)/V_w1, φ_b = √2 V_w1/(ω n₁).
  L_m은 쓰지 않는다. 표는 선형 보간, 밖은 끝 구간 기울기, 원점 대칭.
- 5다리 귀환 다리도 같은 표로 포화한다. 3다리 영상 가지는 선형. 3권선도 같은 식.
- 코어 "단상 3개"는 R2026a 블록에 없다.
- Nuri 구현: 포화 다리와 맴돌이 고리 (R_m)를 한 부품 `EESaturableEddyLimb` (자속 상태, F = G dφ/dt + F_sat(φ))로 묶는다.
  기자력을 미지수로 두는 `NonlinearReluctance`로 두면 표의 급한 꺾임 (기울기 비 2000)에서 회로망 Newton이 수렴하지 않았다.
  R_m이 없으면 `NonlinearReluctance`를 쓴다 (그 경우 수렴은 시험하지 않음).

### H-Bridge (s = 역방향이면 −1, i = +에서 나가는 전류)
- 켜짐 v = s V_m − R_on i. 꺼짐 환류: 스위치 1 + 다이오드 1은 v = −(R_on/2 + R_d) i, 스위치 2 + 다이오드 1은
  v = −(R_on/2 + R_on/2 ∥ R_d) i (s i < 0이면 막힘 = G_off), 다이오드 2는 |v| > V_m에서 v = −V_m sign(i) − 2R_d i.
- 제동은 모든 모드에 앞서고 v = −(R_on/2 + R_on/2 ∥ R_d) i.
- Averaged Smoothed: v = s D V_m − R_on i, D는 위로만 1에서 자름. 기본 회생 설정은 s i < 0이면 1/G_off.
- 문턱 교차 (PWM, REV, BRK)는 양방향 감시 함수 3개 (모드 비트)로 잡는다.

### Average-Value VSC (Three-Phase)
- v_k − v_0 = clamp(m_k, ±1) V_dc/2 (v_0는 떠 있는 중성점, 누설 G₀), I_dc = (Σ(v_k − v_0) i_k + P_loss)/V_dc (지연 없음).
- 손실: 고정 P_fixed (기본 1 W) 또는 P_fixed + k_s V_dc I + k_c1 I + k_c2 I² (I = 평균 뺀 rms). V_dc ≤ 0이면 출력 0.
- G₀: Simscape 1e-6 S, Nuri 기본 1e-5 S (1e-6이면 v_0 = Σj/G₀의 반올림 잡음이 Newton 문턱을 넘어 수렴하지 않음).

## 미룬 것

- H-Bridge Unsmoothed 평균 모드 (PWM 한 주기 정상 해의 표 + 1차 지연. Simscape 표에 빈칸 결함이 있어 듀티 0.3 기록은 못 씀),
  외부 전원, 열 포트.
- Average-Value VSC (단상): 지난 한 주기 평균 전력이 필요하다 (회로망 부품에 지연 기억이 없음). 크기·위상 입력, ENA, 손실 표, 열 포트.

## 시험 모델과 합격 기준

- 변압기 S1~S5 (`transformer_saturation_fixtures.jl`): 무부하, 1.0·1.3 pu, 3다리·5다리, 3권선. 기준해 (상태 다리 자속과
  1차 권선 자속, DOPRI5 rtol 1e-12) 대 Simscape 1e-5 (관측 3.1e-6), Nuri BDF 대 기준해 1e-5 (관측 4.1e-6).
- H-Bridge B1~B4 (`h_bridge_fixtures.jl`): PWM, Averaged, 역방향, 제동. 구간별 닫힌 해 대 Simscape 1e-6 (관측 1.0e-7),
  Nuri DOPRI5·BDF 대 기준해 5e-6 (관측 1.7e-6, 펄스 경사 1 ns).
- VSC V1·V2 (`average_value_vsc_fixtures.jl`): 고정 손실, 계수 손실 + 자르기. 기준해 (누설 0) 대 Simscape 1e-5
  (관측 2.7e-6), Nuri BDF 대 기준해 1e-4 (관측 2.7e-5).
