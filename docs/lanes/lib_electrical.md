# 작업 폴더 lib_electrical

범위: Simscape Electrical, 그 뒤 Simscape Battery. 작업 번호 300–399. 규칙은 [README.md](README.md)에 있다.

## 인수인계 (다음 AI는 여기부터 읽는다)

마지막 갱신: 2026-12-25, 313c·313d·313e PR. 묶음이 끝날 때마다 이 절을 고쳐 그 묶음 PR에 넣는다.

### 지금 상태
- **Electrical 285/285, Battery 16/16 모두 끝.** inventory에서 Simscape Electrical의 benchmark 빈 칸은 0개다.
- 마지막 묶음 313c·313d·313e (한 PR, 세 갈래). 식은 PC 측정 docs/problems/313c-pc-probe.md, 기록 46개.
  - 313c (docs/reports/313c-electrical-fem-machines.md): FEM 표 공통 틀 (`fem_tables.jl`, `FEMTable`: 선형·makima 보간,
    격자점에서 미분 표를 먼저 만들고 보간, Park 규칙 4종), FEM-Parameterized PMSM, Synchronous Machine, Induction Machine
    (Squirrel Cage, Wound Rotor). Simscape: PMSM 9e-9 (전류원 사례는 기록 전류를 부품 식에 넣어 비교), 동기기 1e-11,
    유도기 식 비교 8e-8, 회로 풀이 6.9e-3 (기록 자체 오차 1 %). 열린 것: smooth 기록 fp_dq_smooth (t=0 토크부터 표 값과 다름),
    fi_smooth (자속 4.8e-4 Wb) 원인 모름 → PC에 makima 비교 격자 확인 요청 가능.
  - 313d (docs/reports/313d-electrical-fem-actuators-motor-drive.md): FEM-Parameterized Linear·Rotary Actuator (smooth는 혼합
    기울기가 있는 쌍삼차 Hermite, 유체 SHGridSurface 규칙), Motor & Drive (System Level) (`MotorDriveSystemLevel`, Driveline
    `MotorDrive`와 다른 이름). Simscape 18사례 맞음.
  - 313e (docs/reports/313e-electrical-environment-parameters.md): Environment Parameters. 공통 `domain_parameters.jl`의 일반 함수에
    전기 분야 메서드만 더해 같은 연결 묶음의 SPICE Diode·NMOS·Resistor·DC Current Source를 환경 값으로 다시 만든다 (공통
    파일 변경 없음). SPICE MOS에 SPICE3 온도 보정 (TMEAS) 추가. Simscape 6사례 4.3e-11.
  - 결정 (스레드가 정함, 사용자에게 알림): 측정 8절의 Simscape 오류로 보이는 세 동작 (등간격 아닌 A상 자속 표, 동기기 계자
    전압 각도 항, Motor & Drive 손실 표 아래 끝 거울)은 따르지 않고 그 영역은 비교에서 뺐다.
- **다음 작업**: 새 블록은 없다. 남은 일은 빠진 선택지와 열린 차이다 (아래 "남은 선택지", 각 보고서 "남은 일"):
  3상 VSC 펄스 막힘, FEM smooth 기록 2개, SPICE DC 전류원 GMIN 기본값 (Simscape는 켜짐, Nuri는 꺼짐), 환경을 받지 않는 SPICE
  BJT·JFET·NIGBT, IGBT 열 포트와 `:vcesat_eg` V_th 규칙, 2차원 표 V_CE 밖 규칙, LDMOS 열린 두 가지, NIGBT 온도 의존,
  발전기 직렬 RL, HESM 표 방식, 열 포트 (작동기, Motor & Drive, FEM).
- 앞 묶음 312z·313a·313b (한 PR, 세 갈래를 동시에 만들어 합침). 식은 PC 측정 docs/problems/312z-pc-probe.md, 기록 40개.
  - 312z (docs/reports/312z-electrical-vsc-generator-hesm.md): 단상 Average-Value VSC (`AverageValueVoltageSourceConverter`,
    한 주기 이동 평균 직류 전류), Simplified Generator (`SimplifiedGenerator`), Hybrid Excitation PMSM (`HybridExcitationPMSM`),
    3상 VSC에 크기·각 입력과 손실 표 방식 추가. Simscape: 단상 로컬 풀이기 기록 8.2e-3 (기록 자체 오차 1~2 %), 가변 간격
    5e-6, 발전기 1.9e-6, HESM 1.5e-7. 결정: Simscape 단상 변조파 방식은 a로 나간 전류가 b로 돌아오지 않아 KCL을 어긴다 →
    Nuri는 b로 돌아오는 물리 모델, b 접지 사례만 비교 (DC·AC Cable g 단자와 같은 원칙). 남은 일: 3상 펄스 막힘 (이상 정류기,
    av_blocked·av_rectifier 기록, 설계안은 보고서), 발전기 직렬 RL 방식, HESM 표 방식.
  - 313a (docs/reports/313a-electrical-generic-piezo-actuators.md): Generic Rotary·Linear Actuator (`GenericRotaryActuator`,
    `GenericLinearActuator`, PWM 문턱 V_r/2를 감시 함수 모드로), Piezo Linear·Rotary Actuator (`PiezoLinearActuator`,
    `PiezoRotaryActuator`, V = 0 정확히일 때만 마찰 모드). Simscape 18사례 모두 맞음 (전류 3.3e-12 A).
  - 313b (docs/reports/313b-electrical-rotating-air-gap-magnetic-rotor.md): Rotating Air Gap (`RotatingAirGap`), Magnetic Rotor
    (`MagneticRotor`, 치마다 자기 포트 한 쌍). Simscape 5사례 자속 6.8e-16 Wb, 토크 5.1e-12 N·m. θ는 C축 각 − R축 각.
  - 배운 것: 관성 상태가 있는 축을 이상 각속도 입력 원천에 바로 달면 "dependent states driven by inputs" → 시험 회로는 큰
    감쇠기 (1e8 N·m·s/rad)로 잇거나 시간 함수 원천 (`RampAcrossSource`, generic_actuator_fixtures.jl)을 쓴다.
    여러 블록을 동시에 만들 때는 git worktree 3개 (/tmp/wt*)에 갈래를 나누고 index.jl·inventory 충돌은 양쪽 줄을 다 남긴다.
- 앞 묶음 312y (docs/reports/312y-electrical-spice-nigbt.md): SPICE NIGBT (`SpiceNIGBT`, spice_nigbt.jl, Hefner 모델,
  PC 측정 4절). Simscape 8사례 1.5e-4 이하 (정적, 600 V 증배, 저항·유도 스위칭, TAU 2 µs). 증배 전류가 들어가는 곳
  ((M−1)(I_mos + I_css), B → E)은 sn_high 기록에서 찾았다. 배운 것: (1) 베이스 전하 Q를 상태로 두면 Q ≈ 0에서 V_ebd 로그가
  특이해 BDF가 실패 → 상태는 접합 전압 y (P₀ = n_i²/N_B (e^(y/φ_T) − 1)), ∂Q/∂y에 최소 1 pF. (2) Simscape는 시작 때 Q를
  전도 상태로 맞춘다 (게이트가 꺼져 있어도) → `initial_charge_C`에 기록 t = 0의 Q를 넣어 비교.
- 앞 묶음 312x (docs/reports/312x-electrical-ldmos.md): N-Channel, P-Channel LDMOS FET (`LDMOSFET`, ldmos.jl, 표면
  전위 모델, PC 측정 3절). Simscape 14사례: 정적 i_D 3.1e-3, i_G 6.2e-3, 스위칭·역회복 4.3e-2. 드리프트 산화막 전하는 PC 식
  (V_DS ≈ 0만)을 넘어 Simscape i_G 기록에서 찾았다 (두 끝 평균, 바디 기준 정공 반전). 열린 것: ln_charge0 드레인 전류 4e-5 A
  (원인 모름), 스위칭 꺼짐 1.7 % (문턱 근처 채널 식). 배운 것: (1) 전하 상태의 내부 변수는 C_ox를 곱해 A 크기로 (nF에서
  V/s면 Newton 문턱을 못 넘음). (2) 내부 마디에 전하가 거의 없을 수 있으면 기생 용량을 넉넉히 (1 pF는 특이, 10 pF).
  (3) Simscape 기록 t = 0이 다른 시작값이면 첫 변화 전 시작 과도는 빼고 판정 (`LDMOS_START_S`).
  (4) 게이트 전류 기록 ig/(dV/dt)로 용량 곡선을 읽으면 숨은 전하 식을 찾을 수 있다.
- 앞 묶음 312w (docs/reports/312w-electrical-igbt-table.md, 312v와 같은 PR): N-Channel IGBT 표 방식
  (`parameterization=:table`, `EEIGBTTable`: 2·3차원 i_C 표, TT), 전압에 따라 변하는 용량 (`EEIGBTCapacitors`: C_ies·C_res·C_oes
  표, C_GE·C_GC·C_CE 표, 비선형 C_GC). Simscape 7사례: 표 안 2e-12, 용량 5.6e-4. 다른 것: 2차원 표 V_CE 끝 너머 Simscape
  규칙 (3.86 V 간격으로 기울기가 바뀜, 못 찾음). 배운 것: (1) 생성자에서 맞춤을 하는 부품은 NuriDiagram 블록 목록이
  해석 모드로 돌리므로 느리면 NuriDiagram 시험이 몇 시간 걸린다 (이분법 4겹 60 s → Illinois 할선법 12 ms).
  (2) 용량이 상태에 따라 바뀌는 부품의 내부 변수는 전류가 아니라 변화율 w = ẋ로 둔다 (공통 숨은 제약 풀이가
  ∂ẋ/∂z를 모드 준비 때 한 번만 구함). (3) R_G 1 mΩ 양단으로 재는 게이트 전류는 풀이기 허용 오차에 묶인다.
- 앞 묶음 312v (docs/reports/312v-electrical-n-channel-igbt.md): N-Channel IGBT 식 방식 (`NChannelIGBT`, igbt.jl,
  MOSFET + PNP, 용량은 바깥 단자). Simscape 11사례: 정적 8e-5, 스위칭 2.1e-4, 고온 2.3e-4. 다른 것 (STILL_DIFFERENT): K 맞춤
  9e-5, `:vcesat_eg` 온도 방식의 V_th 규칙. 배운 것: 접합 지수 부품은 `newton_step_scale`로 접합 전압 상승을 제한하고 지수
  접선을 x = 40에서 시작 (80이면 BDF 예측값에서 야코비안 10³¹ → LU 특이). 이상 전압원 사이 용량은 직렬 저항 0.
- 앞 묶음 312u (docs/reports/312u-electrical-rc-servo.md): RC Servo (`RCServo`, rc_servo.jl). 식은 PC 측정
  docs/problems/312t-pc-probe.md 5절. Simscape 18사례 각 1.3e-4도 이하. 모드 = 부품 memory 기록 (펄스 시작 시각, 신호 높음,
  폭, 제어 방향, 끝 멈춤), 감시 함수 3개 모두 상승. 회전자 관성 J_r·N (Simscape, docstring에 물리값 쓰는 법).
- 앞 묶음 312t (docs/reports/312t-electrical-mmc-simscape.md): MMC 3종을 PC Simscape 측정 (docs/problems/312t-pc-probe.md)에
  맞춤. 등가 모델은 팔마다 커패시터 하나 (`EEMMCArmEquivalent`), 다이오드 강하, 파형 하프 s = (1+ref)/2, ref == 0 막힘
  (`zero_reference=:half`가 예전 동작), 상세 vc는 ESR 강하 없음 (`EEMMCCapacitor`). Simscape 24사례 2.4e-5 이하.
  배운 것: 하프 PWM 음의 게이트는 전류 방향마다 s가 다르다 (i > 0: |G|). 상세 모델 커패시터와 ESR을 따로 두고 모듈을
  2개 이상 이으면 t=0에서 "inconsistent dependent states" → 커패시터와 ESR을 한 부품으로.
- 앞 묶음 312s (docs/reports/312s-electrical-magnetic-core-datasheet-mmc.md):
  (1) Magnetic Core `parameterization=:magnetic_characteristics` (B_r, H_c, B_m, H_m → JA, 고리가 B_r·H_c를 정확히 지남)와
  `:bh_curve` (내려가는 가지 표 → JA, 최소 제곱). Simscape 맞춤 기준은 알 수 없어 Simscape와 같은 JA 값은 안 나온다 (보고서).
  고리 적분은 Simscape가 맞춘 JA 값의 고리를 1e-5 T로 재현한다. 기본은 `:jiles_atherton` 그대로.
  (2) Modular Multilevel Converter Arm·Leg·(Three-Phase) (`modular_multilevel.jl`): 상세 (소자로 펼침), PWM 등가
  (`EEMMCSubmodule`, 모드 = 3 × 게이트 비트 + 다이오드 상태), 파형 제어 등가 (`EEMMCArmAverage`). 기준해 1.3e-9.
  문서에 회로·등가 식·게이트 순서가 없어 표준 MMC 가정이다 → **다음 일: PC Simscape 측정으로 가정 확인** (보고서 "명세와
  다른 점"에 확인할 목록).
  배운 것: 이상 전압원 꼴 부품을 직렬로 이으면 꺼짐 상태에서 가운데 마디가 정해지지 않는다 → 꺼짐은 i = 0이 아니라
  i = G_off v. Vf = 0, R_on 1e-6인 다이오드를 쓰면 상세 모델 시작에서 "inconsistent dependent states" (기본값은 됨).
- PC 312s 측정 요청 (2026-12-24 07:45Z, N-Channel IGBT, N/P-Channel LDMOS, SPICE NIGBT)은 이 PR 때 아직 결과 없음.
  결과는 PC 브랜치 claude/project-thread-pv715d의 docs/problems/312s-pc-probe.md로 온다 → 312t에서 반도체 4종.
- 앞 묶음 312r (docs/reports/312r-electrical-stepper-drivers-dynamic-load-magnetic-core.md): Stepper Motor Driver,
  Unipolar Stepper Motor Driver (Simscape 13사례 1.1e-7), Dynamic Load 직류·단상 (`DynamicLoad`, 8사례 2.7e-5; 기존 3상
  블록도 6사례 5.5e-8), Magnetic Core (`MagneticCore`, Jiles-Atherton: 작은 고리 1.4e-6, 포화 고리 4.3e-4, 열 4e-6).
  식은 PC 측정 docs/problems/312r-pc-probe.md. 열린 일: 맴돌이 켠 자심이 Simscape와 4 % 다름 (식 가설 3개
  시험, 보고서), 권선 구동 자심 M 2~3 % (Simscape가 기울기 규칙을 기록마다 다르게 고름, PC 측정).
  배운 것: 창 적분 (한 주기 이동 평균)은 회로망 부품에 지연이 없어서, 모드 기록 (부품 memory 벡터)에 고른 시각마다 적분 상태와
  도함수를 남기고 3차 Hermite로 지난 값을 보간한다 (`DynamicLoadAC`, `MagneticCore`). 사건 뒤 같은 순간에 모드를 다시
  맞춰야 하는 부품은 `rechecks_after_event`를 true로 둔다 (마이크로스텝 전류 제어). 두 감시 함수가 같은 순간에 지나면
  한쪽만 불리므로 `next_mode`에서 둘 다 확인한다.
- 앞 묶음 312q (docs/reports/312q-electrical-dc-dc-converter-thyristor.md): DC-DC Converter (`RegulatedDCDCConverter`,
  Simscape 22사례 4.4e-9), Thyristor (`Thyristor`: 기본 = SPICE BJT 2개 등가 회로 합성, 표 방식 = 모드 부품). 식은 PC 측정
  docs/problems/312q-pc-probe.md. 공통 고침 PR 332 뒤 기본 방식 3사례도 맞음 (BDF rtol 1e-8; 1e-9이면
  게이트 계단 뒤 "BDF step size too small"). 열린 일: th_eq_block 역방향 누설 3e-9 A 차이 (원인 모름).
  주의: Simscape 반도체 블록 V_t 상수는 k = 1.3806503e-23, q = 1.602176e-19 (SPICE 상수와 다름, I_s가 7e-4 달라짐).
  배운 것: 합성 부품은 겹칠 수 없어 SPICE 트랜지스터 합성을 `ee_flatten_transistor!`로 펼친다. 전류원에 바로 이은
  지수 다이오드는 내부 미지수를 전류로 두고 역함수를 쓴다 (전압으로 두면 기울기 1e-14 S라 특이).
- 앞 묶음 312p (docs/reports/312p-electrical-fuel-cell-electrolyzer.md): Fuel Cell (`FuelCell`, Simplified·Detailed),
  Electrolyzer (`Electrolyzer`, 상수·동적 pH). 식은 PC 측정 docs/problems/312p-pc-probe.md. Simscape 22사례 8.1e-6 이하.
  배운 것: 직렬 이상 다이오드는 Fischer–Burmeister 식 (min 꼴은 i = 0 근처에서 특이), 부품 온도 상태가 H 포트 온도를
  정하면 `momentum_states`로 알린다 (안 하면 온도원 연결 시 "singular"/"inconsistent dependent states").
  전해조는 Simscape처럼 전력을 보존하지 않는다 (문서에 적음). MathWorks 표 값 (물 밀도)은 공개 NIST 값으로 바꿨다.
- 앞 묶음 312o (docs/reports/312o-electrical-gate-multiplexer-node-arrays.md): Gate Multiplexer 5종 (`GateMultiplexer`,
  출력 = 변환기 게이트 입력 순서, 같은 NetworkBlock의 입력에 되먹임), Array of Electrical Nodes와 Battery 연결자 2종
  (`NodeArrayConnector`, 원소 단락). PC 측정 docs/problems/312o-pc-probe.md: 벡터 원소 k = 소자 k, Electrical 기준 포트는
  Simscape가 접지로 단락 (기본 `reference_ports=:grounded`, 물리 방식 `:floating`). Simscape 6펄스 7e-13.
  직류 전류 오류 (docs/problems/312o-network-self-loop.md)는 동시 스위치 전환 문제였고 PR #325가 고쳤다. 312p PR에서
  gate_multiplexer 시험·벤치마크에 직류 전류 비교를 되살렸다. 주의: 양쪽 방향 감시 함수 스위치 (Relay, SPMT, 차단기,
  고장 부품)는 같은 문제가 생길 수 있다. 새 스위치는 `threshold_guard`, `guard_directions` 1, `crosses_from_rest` true.
- 앞 묶음 312n (docs/reports/312n-electrical-overhead-line-frequency-dependent.md): Frequency-Dependent Overhead Line
  (Three-Phase)을 물리 이론 (내부 임피던스 Bessel 식, 거울 상, Carson 땅 귀로, 전위 계수)으로 만듦. Z(s)를 실수 s에서
  R₀ + sL∞ + Σ s a_k M_k/(s+a_k) (극 8개, M_k 음의 고유값 자름)로 맞추고 π 사다리 50구간. 기준해 1.4e-7, 이론 모드 1.2e-4
  (s=1e4에서 0.4 %), Simscape 모드 1.3 %, 도착 시각 1.7 %, 60 Hz 부하 실효값 1 % 안 → STILL_DIFFERENT. PC 측정
  docs/problems/312n-pc-probe.md.
- 앞 묶음 312m (docs/reports/312m-electrical-ac-cable-three-phase.md): AC Cable (Three-Phase), Simscape 11사례 1.1e-7 이하.
  π 한 구간, M_asa = L_s, R_g 모든 성분 (PC 측정 docs/problems/312m-pc-probe.md). g 단자는 물리 모델 (Simscape는 KCL 위반).
- 앞 묶음 312l (docs/reports/312l-electrical-dc-cable.md): DC Cable을 물리 이론 (껍질 분할 동축 R·L + 층 용량 + π 사다리
  100구간)으로 만듦. Simscape와 주 전파 모드·도착 시각은 2 % 안, 심선 전류는 다름 (Simscape 어드미턴스 비수동적,
  comparison_coverage STILL_DIFFERENT). 같은 틀 (dc_cable.jl의 `EECableSeries`, `ee_cable_shell_matrices`)로
  AC Cable (Three-Phase), Frequency-Dependent Overhead Line을 만들 수 있다 (도체 배치만 다름, 상호 인덕턴스는 다른 식 필요).
- 앞 묶음 312k (docs/reports/312k-electrical-field-circuit-measurement-simplified-motor.md): Synchronous Machine Field
  Circuit, 기계 측정 블록 3종 (`MachineMeasurement`, 포트 없는 회로망 부품, 입력 = 단자 값), Simplified Induction Motor.
  모두 Simscape 2.3e-8 이하. 식은 PC 측정 docs/problems/312k-pc-probe.md.
- 앞 묶음 312j (docs/tasks/312j-electrical-d-flip-flop-simscape-rule.md): D Flip-Flop Simscape 전환 규칙
  (`edge_rule=:simscape` 기본, 예전 문턱 모델은 `:threshold`, 유지 시간 `hold_time_s` 기본 min(5 ns, t_pd)).
  173 S1·S2 Simscape 8.9e-7, PC 탐침 39개 1e-5 안. 모드 = 붙잡은 값 기록 번호 (부품의 memory 벡터): 연속값을 붙잡아야
  하는 다른 블록의 본보기.
- 앞 묶음 312i: S-R Latch 되먹임 모델 (`output_feedback=true`), Synchronous Machine (Six-Phase) (기준 전력 묶음마다 S/2).
  PC 측정 docs/problems/312i-pc-latch-probe.md.
- 다음 작업 312k 후보: 아래 "그다음 후보" 블록 (Field Circuit, H-Bridge Unsmoothed, Simplified Synchronous Machine
  Measurement 등). 정확도 점검의 남은 차이는 고조파 필터 1e-4 (기생 값 추정), Accelerometer, Piezo Bender.
- 앞 묶음 312h: 173 ④ 24~29번과 D Latch (docs/tasks/312h). 남은 차이: 고조파 필터 1e-4 (기생 값 추정).
- 앞 묶음 312g: 173 ①~③ 1~23번 (작업 문서 docs/tasks/312g). 남은 차이: Accelerometer (회로망에 속도 미분 없음),
  Piezo Bender B1 1e-3.
- 다음 작업 312i 후보:
  1. S-R Latch S4: 연속 부분 (R ≤ V_IL이면 출력이 f(S)를 지연으로 따라감)은 기록과 맞다. 잡히는 순간의 규칙만 모른다
     (두 사건 v_Q 2.08 V·2.13 V, f(S) 0.44·0.59). PC에 내부 신호 탐침 (S를 계단·경사로 바꿔 잡히는 v_Q, f(S) 측정)을
     요청할 것. CSV는 점검 브랜치 claude/project-thread-3vghyk 커밋 283e215 (S1, S2, S4).
  2. D Flip-Flop 클록 전환점 (173 15번): 같은 탐침으로 클록 하강·상승 전환점과 D 전압의 관계를 잴 것.
  3. 아래 "그다음 후보" 블록.
- 앞 묶음 312e·312f (PR #261): 반도체 13가지 (171), 배터리 (172). SPICE MOS Simscape 비교는 벌크 전류 행 분모 하한 1e-10 A.
  냉각판 Simscape 비교는 t = 0 기록을 뺌 (공통 PipeTL이 압축성을 끌 수 없음).
- 앞 묶음 312b·312c:
  - 312b `induction_machine_single_phase.jl` (`InductionMachineSinglePhase`, `winding_type` 4가지, 기동 가지 끊김은 상승 감시
    함수 1개 + 잠긴 모드). Simscape 측정은 아직 요청 안 함.
  - 312c `SimplifiedSynchronousMachine` (synchronous_machines_wound.jl, 입력 E = 상 최댓값). PC Simscape C1·C2 통과 (3.5e-7).
    Round Rotor·Salient Pole 기준해도 PC Simscape 8건과 4e-7 이내로 맞다 (bench_synchronous_machines_wound.jl).
- PC 측정 (PR #240, docs/problems/311y-pc-probe.md, 스크립트 lib_electrical_311y_probe.m, CSV simscape_lib_electrical_311y_*):
  이미 병합. 아직 안 쓴 기록: N-Channel IGBT (I_s 식 확인, K 잔차 9e-5), Fully Differential Op-Amp (식 추정),
  Thyristor·N/P LDMOS (일부만 식별). 차동 Op-Amp는 312d에서 만듦.
- PC 원격 세션이 실제로 푸시하는 브랜치 이름은 claude/project-thread-r267gv (요청 이름과 다름). 커밋을 병합한 뒤 PC PR은
  주석을 달고 닫는다.
- 다음 PC 요청 후보 (한 번에 묶어서): Model 1.0 Simscape 기록,
  Field Circuit, Thyristor·LDMOS 추가 탐침.
- 312a: `synchronous_machines_subtransient.jl` (Model 2.1, GENTPJ). 고정자 전류가 단자 전압의 대수식이라 `LocalDual`로
  흐름 야코비안을 만든다 (같은 꼴 부품의 본보기).
- 311y (식은 docs/tasks/311y): Round Rotor·Salient Pole은 pu 자속 상태 (`EEWoundSynchronousMachine`, 계자 기준
  i_fd,b = L_adu I_fd0), Model 1.0은 SI 전류 상태 + 관성.
  주의: 정확도 비교 점검 스레드가 기존 전동기·반도체 Simscape 비교를 맡는다. 겹치지 않게 한다.
- 다음 작업 번호 312k (위). 그다음 후보: 위 PC 보고 블록,
  Field Circuit, Simplified Synchronous Machine Measurement, H-Bridge Unsmoothed (PC 보고: PWM 한 주기 정상 해 f(D, i)를
  1차 지연 2πT로, 출력 v = u − (R_on/100) i, u(0) = 1 V; Simscape 표 결함 때문에 듀티 0.1·0.6 정상값만 비교 가능, CSV 있음),
  Average-Value VSC (단상) (I_dc = 지난 1/F 주기 평균 전력/V_dc: 회로망 부품에 지연 기억이 없어 공통 지원이 먼저; CSV 있음),
  Magnetic Core (자기 영역 Jiles-Atherton: mmf 시간 미분이 필요해 공통 지원이 먼저), 문서 식 없는 블록의 PC 블랙박스 측정
  (Simplified Generator, DC-DC Converter).
- 311z: SRM 음 전류는 Simscape처럼 같은 식을 이어 쓴다 (기본 `negative_current=:extend`). SRM·PMSM·SynRel 기본값을
  Simscape에 맞춤. Universal Motor "직류 정격 전력" 매개변수화는 없음 (후보).
- 앞 묶음 311x (식은 docs/tasks/311x, PC 측정 스크립트 `lib_electrical_311x_probe.m`):
  - 3상 변압기 (311p·311q) `saturation=true`: 다리 R = n₁²/L_m 자리를 φ–i 표 (pu 기준 i_b = √2 (S/3)/V_w1, φ_b = √2 V_w1/(ω n₁))로.
    R_m이 있으면 포화 다리 + 맴돌이 고리를 자속 상태 부품 `EESaturableEddyLimb`로 묶는다 (기자력 미지수 `NonlinearReluctance`는
    표 꺾임에서 Newton 실패). 5다리 귀환 다리도 포화.
  - `h_bridge.jl` (`HBridge`): 모드 비트 (PWM 켜짐, 역방향, 제동)와 양방향 감시 함수 3개. 환류 막힘은 v 부호로 고르는 G_off.
  - `average_value_vsc.jl` (`AverageValueVoltageSourceConverterThreePhase`): 내부 미지수 j_a, j_b, j_c, v_0.
    주의: 중성점 누설 1e-6 S (Simscape)는 v_0 = Σj/G₀ 반올림 잡음 때문에 회로망 Newton (걸음 ≤ 1e-12 |z|)이 수렴하지 않아
    기본 1e-5 S로 둔다 (Simscape와 상대 1e-5 차이). 아주 작은 컨덕턴스로 내부 전압을 정하는 식은 이 문제를 만든다.
- 앞 묶음 311w: 310g `NonlinearInductor`에 Smooth 보간 (`interpolation=:smooth`, makima, 표 밖은 끝 마디 기울기)과
  Jiles-Atherton 히스테리시스 (`parameterization=:hysteresis`, 상태 H, M)를 더했다. 311v 변압기도 같은 키워드로 쓴다.
  PC Simscape 기록과 5e-7~7e-6로 맞음 (docs/tasks/311w). 블록 수는 그대로.
- 앞 묶음 311v: `nonlinear_transformers.jl` (`NonlinearTransformer`, `ThreeWindingNonlinearTransformer`, 합성).
  자화 가지는 310g `NonlinearInductor` (R_m 병렬, 1차 쪽), 권선 직렬은 R + (L ∥ G). 회로 연결은 PC 측정
  (`lib_electrical_nonlinear_transformer_probe.m`)으로 정했다 (docs/tasks/311v). 열린 권선은 L·G ≈ 1e-13 s라 BDF만 쓴다.
- PC 측정 요청은 PC 원격 세션에 start_remote_control instructions로 보내고, PC가 claude/pc-electrical-<작업> 브랜치에
  스크립트·CSV를 올리면 그 커밋을 병합해 비교한다.
- 앞 묶음 311t·311u: `tap_changing_transformer.jl` (`TapChangingTransformer`, 단상, 제어 입력, 모드 = 탭 − 최소 탭,
  상승 감시 함수 2개), `phase_shifting_transformer.jl` (`PhaseShiftingTransformer`, 12/18/24/48펄스 단권 변압기, 합성).
  둘 다 PC 측정 (`lib_electrical_shifting_tap_probe.m`)으로 식을 찾았다 (docs/tasks/311t, 311u). PC 문장의 "ΣN²"처럼
  모호한 식은 측정 행렬에 맞춰 보며 고른다 (여기서는 권수 제곱의 합).
- 앞 묶음 311r·311s: `earthing_transformer.jl` (`EarthingTransformer`), `zigzag_transformer.jl`
  (`ZigzagDeltaWyeTransformer`). 둘 다 문서에 배치·pu 기준이 없어 PC가 Simscape 단자 어드미턴스를 linmod로 재서
  (`benchmarks/matlab/lib_electrical_zigzag_probe.m`, CSV `simscape_lib_electrical_{earthing,zigzag}_transformer_admittance.csv`)
  식을 찾았다 (docs/tasks/311r, 311s). bench는 기준해 모델의 어드미턴스를 측정에 비교하고 (3e-12), Nuri를 시간 영역 기준해에
  비교한다. 이 방법 (PC 측정 → 기준해 모델 어드미턴스 맞추기 → 블록 구현)이 문서 식 없는 선형 블록에 빠르다.
  Simscape 지그재그는 누설 + R_m을 함께 켜면 멈춘다 (측정 불가).
- 앞 묶음 311q: 같은 파일에 `ThreeWindingTransformerThreePhase`. 자기 회로는 공통 `ee_transformer_parts(transformer, windings)`
  (권선 목록 사슬: T → 권선1 → m → 권선2 → l → 권선3 → s → 다리). 누설은 권선마다 변환기와 병렬 (사슬 꼴 가정, 문서 그림 못 읽음).
  기준해 W1~W3 6.1e-8 이하. PC Simscape W1~W3 통과 (누설 사슬 꼴 맞음). 다른 변압기도 `ee_transformer_windings`와
  `ee_transformer_parts`를 재사용한다.
- 앞 묶음 311p: `src/lib_electrical/transformers_three_phase.jl` (`TwoWindingTransformerThreePhase`, 합성 부품).
  상마다 다리: T → 1차 변환기 → m → 2차 변환기 → l → R = n₁²/L_m → e → 맴돌이 `EddyCurrent`(G = n₁²/R_m) → 아래 요크 "core"
  (`EECoreReference`로 mmf 0). 누설 R_l1 (m–T), R_l2 (l–m), 영상 R_0 (T–core). 접지 Y는 내부 "earth" + `ElectricalReference`.
  주의: 합성 부품 안의 "ground"는 전역 기준이 아니라 내부 마디 이름이 된다 (분야가 섞이면 오류). 기준 부품을 따로 둔다.
  기준해: X1·X3는 자기 회로에서 수치로 세운 인덕턴스 행렬 (`flux_matrix`) 상미분 방정식, X2 (Δ1, 기본 = 이상 변압기)는 닫힌 식.
  가정 (권선 수 = 권선 전압, Δ 연결 방향, pu 기준)은 docs/tasks/311p. 포화·시험 자료 매개변수화는 없다.
- 앞 묶음 311o: `src/lib_electrical/battery_single_particle.jl` (`BatterySingleParticle`). 식은 PC가 자기 말로 정리한 사양
  (요약은 프로젝트 메모리 battery-single-particle-spec.md). OCV 기본 표는 Nuri 곡선. 같은 PR에서 Timer 게이트 식을 고쳤다
  (q = min(1, c(A) + c(u)), Simscape T1 2.0e-8, T2 1.2e-8).
- Battery Single Particle Simscape S1·S2 통과 (DOPRI5 2.2e-9, CSV는 PR #152의 커밋, 이 PR에서 병합).
- 변압기 Simscape (PR #157의 기록): X1~X4 통과. PC가 찾은 차이: 5다리 + R_m이면 귀환 다리 (R_0 가지)에도 맴돌이
  고리가 직렬로 있다 (`eddy_return`). Δ 방향, pu 기준, 영상 릴럭턴스, 권선 수 가정은 맞음. Simscape 비교 때 시작 자속·전류는
  0으로 지정해야 한다 (블록 기본은 지정 안 함). 기준해 주의: 5다리 + R_m이면 L이 특이 → 영공간을 뺀 좌표로 푼다.
  기록이 오면 CSV를 병합하고 bench의 SIMSCAPE_LIMIT을 좁힌다. 차이가 나면 PC 보고의 원인대로 고친다.
- 3상 변압기 포화 선택지 참고 (문서 식 먼저 WebFetch:
  https://www.mathworks.com/help/sps/ref/<블록 이름 소문자 붙임>.html). 변압기 부품은 `composite_parts`에 상마다 다리를 더한다.
  Battery 남은 2개는 Array of Electrical/Thermal Nodes Connector (벡터 포트라 Gate Multiplexer와 함께 미룸).
  남은 다른 블록은 대부분 문서 식이 없어 PC 블랙박스 측정이 먼저다 (Fully Differential Op-Amp, Simplified Generator,
  DC-DC Converter 행동 모델). DC·AC Cable은 주파수 의존 (Dommel) 모델이라 미룸. Gate Multiplexer 5종은 벡터 포트라 미룸.
- 앞 묶음 311m: `src/lib_electrical/average_value_chopper.jl`. 문서 표가 깨져 class별 i₂ 부호 대응, 경계 0.1 mA,
  효율 규칙을 PC 블랙박스 측정으로 정했다. 같은 PR에서 311h 이중 능동 브리지 (2차 d → c, 직렬 L·R_l은 1차와 직렬,
  L은 L₁에 더함)와 311i 기생 컨덕턴스 (교류 포트)를 고쳤다.
- 앞 묶음 311l: `src/lib_electrical/switch_selector.jl` (고른 기존 부품을 돌려주는 생성 함수, 자기 식 없음).
- 앞 묶음 311k: `src/lib_electrical/push_pull_output.jl` (합성). BDF 최소 걸음 때문에 시험의 시간 척도를 1000배
  늘렸다. 작업 136부터 최소 걸음은 16 eps(|t|)라 t = 0에서 시작하는 ns·ps 척도 회로도 BDF·NDF로 풀린다. 새 시험은 척도를 늘리지 않는다.
- 앞 묶음 311j: `src/lib_electrical/power_loads_three_phase.jl` (두 블록 같은 식, P·Q를 매개변수 또는 입력으로).
  전압 측정 d·q 거르기와 전류 식은 311i와 같은 꼴 (가정). 같은 PR에서 PC 311g Simscape 기록 (T1 2.2e-10, T2 4.7e-10) 병합,
  한계 1e-9. Simscape 블록에는 보호 다이오드 "없음" 선택지가 없다 (`protection_diode=false`는 Nuri 확장).
- 앞 묶음 311i: `src/lib_electrical/ac_dc_converter.jl` (행동 모델, 문서 식 그대로). 상태 [v_dx, v_qx, (P_AC), (V_DC)].
  기생 컨덕턴스는 교류 포트에서 접지 (311m에서 고침). 최소 전압 아래 분모 하한은 Nuri 확장 (Simscape는 멈춤).
- 앞 묶음 311h: `src/lib_electrical/bidirectional_dc_dc.jl` (비절연형 + 이중 능동 브리지, `MutualInductor` 변압기).
  절연형 6스위치는 회로를 알 수 없어 없음. 기준해 = 311f 엔진 + 변압기 상태 (:M1, :M2).
  직렬 L은 L₁에 더하고 M은 그대로 둔다 (직렬 인덕터 부품을 따로 두면 전류 상태 두 개가 같아야 하는 제약이 생김).
- 앞 묶음 311g: `src/lib_electrical/three_level_converter.jl` (NPC, 포트 6개 a, b, c, +, 0, −, 상마다 S1~S4 + 클램프 2).
  팔 안 게이트 순서와 클램프 연결은 PC Simscape로 확인됨. 주의: 게이트 전환 시각이 기록 시각과 겹치면 기록 값이 갈린다 (문턱 ±0.45로 피함).
- 311g PR에서 PC Simscape (R2026a) 비교로 311d·311e·311f 13개 사례를 확인했다 (`benchmarks/matlab/lib_electrical_converters_simscape.m`,
  CSV는 `benchmarks/data/simscape_lib_electrical_{dc_dc_converters,choppers,three_phase_converters}_*.csv`, 열 순서는 기준해 행 순서).
  찾아서 고친 것: (1) 비동기형 Buck·Boost·반전 Buck-Boost 스위치에도 역병렬 보호 다이오드가 있다 (One-Quadrant Chopper는 없음).
  (2) Six-Pulse Gate Multiplexer 순서는 aH, aL, bH, bL, cH, cL. (3) Converter (Three-Phase) 꺼짐 컨덕턴스 기본 1e-6 S.
  나머지 회로 가정 (반전 출력 음수, 동기형·초퍼 다이오드 위치, class B, 기본 보호 다이오드 유무)은 맞았다.
  PC 세션 사용법: start_remote_control (C:\Users\miziyo\Desktop\julia)에 fixture 경로와 CSV 형식을 주면 worktree
  `Desktop\nuri_ee`에서 스크립트를 쓰고 브랜치를 push한다. 문서 회로가 그림뿐인 블록은 이렇게 일찍 확인한다.
- 앞 묶음 311f: `src/lib_electrical/three_phase_converters.jl` (3상 브리지 2종, 포트 5개). 기준해
  `three_phase_converters_fixtures.jl`은 가장 일반적인 꼴 (여러 L·C 상태 + 원천 진동자 + 스위치·다이오드 사건).
  주의: 정류기 마디는 다이오드가 다 꺼지면 접지 경로가 없다 → 시험 원천 L 누설 1e-6 S. 기준해 다이오드 감시 값 여유
  1e-9 V. 정류기는 강성이라 BDF만.
- 앞 묶음 311e: `src/lib_electrical/choppers.jl` (초퍼 3종 = 311d `DCDCConverter` + `push_converter_switch!`, 필터 없음).
- 앞 묶음 311d: `src/lib_electrical/dc_dc_converters.jl` (공통 합성 `DCDCConverter` = `SwitchingDevice` +
  `PiecewiseLinearDiode` + `Inductor` + `Capacitor` + 선택 RC 스너버). 문서 회로가 그림뿐이라 표준 회로 가정.
  기준해 틀 `dc_dc_converters_fixtures.jl` (게이트 시각 해석해 + 다이오드 사건 이분법 + 행렬 지수). 주의: 스위칭 회로는
  DOPRI5 최대 걸음을 주기의 1/10로 둔다 (보호 다이오드 짧은 사건을 놓침). IGBT는 v > V_f일 때만 켜지므로 t = 0에
  i_L = 0이면 게이트만으로 모드를 정할 수 없다.
- 앞 묶음 311c: `src/lib_electrical/connectors.jl` (Busbar 두 종 = `ElectricalShort` 조립, 측정 포트 없음;
  `CableAndConnectors` = 접점 R + 도체 R·L + 핀 누설). 기준해 틀 `connectors_fixtures.jl`은 연결표 + 원천 상태 (진동자,
  상수) + 행렬 지수의 일반 꼴이라 다른 선형 회로 블록에 그대로 쓸 수 있다.
- 앞 묶음 311b: `src/lib_electrical/solenoid.jl` (`Solenoid`, 상태 Ψ = L i, 행정 x, 질량 있으면 u). 질량이 0이면
  힘이 축 속도의 함수라 `is_linear = false`와 감쇠 야코비안을 준다. 멈춤 힘 식은 가정.
- 앞 묶음 311a: `src/lib_electrical/piezo_bender.jl` (`PiezoBender`, Euler-Bernoulli 유한 요소, 상태 q, q̇, v + 포트
  힘 내부 미지수). 포트를 접지하면 숨은 상태 제약은 공통 dependent_states가 처리한다 (외팔보 시험 통과). 문서 ε 역산
  식 계수 오타 (4 → 4/3)는 보고서.
- 앞 묶음 310z: `src/lib_electrical/piezo_stack.jl` (`PiezoStackCore` 집중 모델 α, k, C_S + 조립 `PiezoStack`).
  Piezo Linear/Rotary Actuator, Piezo Bender는 이 핵심을 재사용할 수 있는지 문서부터 본다. 다음 작업 번호는 310z 다음이라
  311a부터 쓴다.
- 앞 묶음 310y: `src/lib_electrical/wind_turbine.jl` (`WindTurbineMechanical`, 포트 R 하나 + 입력 V, β). 관성이 없으면
  토크가 축 속도의 비선형 함수라 `is_linear = false`와 ∂T/∂ω 야코비안을 준다. 토크 매끄럽게 하기 꼴과 기본 C_p 가운데
  행은 가정 (보고서).
- 앞 묶음 310x: `src/lib_electrical/passive_harmonic_filter.jl` (조립 블록 `PassiveHarmonicFilterThreePhase` = 가지마다
  Resistor·Inductor·Capacitor, 결선 4가지). C형은 문서 식 모순으로 없음. 주의: 떠 있는 중성점·델타 필터는 바깥에 접지
  경로가 없으면 공통 모드가 안 정해진다 (원천 L 누설 0이면 DOPRI5가 틀린 답, BDF는 t = 0 실패). 시험 원천에 누설 1e-4 S.
  기준해는 R·L·C 연결표 + 마디 전류 법칙 + 행렬 지수 (fixture의 `netlist`, `circuit`) → 다른 수동 회로 블록에 그대로 쓸 수 있다.
- 앞 묶음 310w: `src/lib_electrical/transmission_line_three_phase.jl` (조립 블록 `TransmissionLineThreePhase` = 구간마다
  `CoupledLinesThreePhase` + 끝 마디 `Capacitor` 대지·선간, 구간 사이 마디는 반 용량 합). 주의: 기본 기생 직렬 R 1e-6 Ω은
  시간 상수가 매우 짧아 DOPRI5로는 못 풀고 BDF만 된다. 임피던스 없는 원천에 바로 이으면 t = 0에 BDF 첫 걸음이 실패하므로
  원천 직렬 L을 둔다. 고장·두 구간 선택지는 없다.
- 앞 묶음 310v: `src/lib_electrical/load_flow_source.jl` (`LoadFlowSource` → `ThreePhaseVoltageSource`). Swing (위상 0,
  임피던스 없음)과 직렬 임피던스 원천만. PV·PQ는 회로망 load-flow 초기화가 생기면 추가.
- 앞 묶음 310u: `src/lib_electrical/programmable_sources.jl` (`ProgrammableWaveform`을 기존 `WaveformVoltageSource`,
  `ThreePhaseVoltageSource`에 넣는다). 변화 함수 꼴은 Specialized Power Systems 방식 가정 (보고서). External 입력은 없다.
- 앞 묶음 310t: `src/lib_electrical/variable_gap_capacitor.jl` (상태 Q, x, 내부 미지수 전류, 힘은 상태의 함수로
  R → C 흐름). 문서 주소는 uk.mathworks.com/help//simscape/ref/variablegapcapacitor.html만 열렸다. 변위·힘 부호는
  가정 (보고서), Simscape 비교로 확인할 것.
- 앞 묶음 310s: `src/lib_electrical/machine_mechanical_power.jl` (`MachineMechanicalPower`, 입력 전력/속도 토크 +
  관성·감쇠, `ee_stamp_rotor!` 사용). 기본 D_pu가 문서의 SI 기본값과 맞고, H는 반올림 차이 6e-4다.
- 앞 묶음 310r: `src/lib_electrical/spice_mos.jl` (합성 `SpiceMOS` = rd, rs + 핵심 `SpiceMOSCore`). 채널 전류는
  `LocalDual` 이중수로 미분한다 (Level 3 식이 길어서). 용량 가지가 고리를 만들기 때문에 "용량으로 이어진 마디 묶음의
  뿌리 기준 전압"을 상태로, dv/dt를 내부 미지수로 둔다 (`spice_mos_charge_nodes`). 고리가 생기는 다른 블록에도 쓸 수 있다.
  빠진 것: 내재 게이트 용량 (Meyer, 전하 보존), 매개변수 온도식 (문서 절을 못 읽음).
- 앞 묶음 310q: `src/lib_electrical/spice_jfet.jl` (합성 `SpiceJFET` = rd, rs + 핵심 `SpiceJFETCore`). 310p 틀을
  그대로 썼다 (채널 전류 + 게이트 접합 2개, 전하 상태 v_gs, v_gd). PJFET 문서는 v_sg로 쓰고 VTO 기본값도 −2 V라
  극성만 바꾼다 (VTO 부호를 뒤집지 않는다). MOS도 P형 문서의 부호 관례부터 확인할 것.
- 앞 묶음 310p: `src/lib_electrical/spice_bjt.jl` (합성 `SpiceBipolarTransistor` = rc, re + 핵심 `SpiceBipolarCore`).
  핵심은 비선형 베이스 저항 (내부 미지수 i_rb)과 접합 전하 (상태 = 접합 전압, 내부 미지수 = 전하 전류, 제약
  p (V_+ − V_−) − u = 0)를 가진다. 다른 SPICE 반도체 (JFET, MOS, IGBT)도 이 틀 (정적 전류 + 전하 상태)을 쓰면 된다.
  주의: 전하 모드에서는 pnjlim 걸음 제한을 끈다. 시험은 µF 용량을 쓴다 (작업 136 앞에는 pF 용량이 BDF 최소 걸음보다 빨랐다. 기준해 DOPRI5에는 지금도 느린 용량이 필요하다).
  기준해 Newton은 수렴 실패 시 NuriCore.ConvergenceError를 던져 DOPRI5 시험 걸음을 거부하게 한다.
- 앞 묶음 310o: `src/lib_electrical/pmsm_multiphase.jl` (공통 부품 `EEMultiphasePMSM` = 회전 짝 + 고정 행 변환,
  별·다각·개방 끝 결선). 4상·5상·6상 PMSM, PMLSM은 이 부품의 생성자다. 다른 다상 기계 (Synchronous Machine
  (Six-Phase) 등)도 이 틀로 만들 수 있다.

### 다음 작업 (추천 순서)
1. 남은 것 중 문서 식이 분명한 것부터. 확인한 결과: Piezo Linear·Rotary Actuator (등가 회로 그림만, 초기화 식 없음),
   Generic Linear/Rotary Actuator (PWM 모드 식, V = 0 전류 식 없음), Simplified Induction Motor (토크 식만, 정격 값 대응·
   P·Q 식 없음)는 식이 모자라 미룸. Generic Linear/Rotary Actuator,
   Simplified Induction Motor (문서 식 확인부터). 변압기 (Two-Winding Transformer (Three-Phase) 등)는 자기 저항 회로망
   그림과 pu 기준이 문서에 없어 뒤로 (twowindingtransformerthreephase 문서는 자기 저항 식 R = n₁²/L_m 등만 있다).
   변환기는 Buck·Boost·Buck-Boost·H-Bridge를 304a 이상 스위치로 조립하는 방향. Constant Power Load (Three-Phase)·Dynamic Load는 한 주기 전압 위상 추정기와
   전압 시간 상수 식이 문서에 없어 미룸. Environment Parameters는
   SPICE 블록이 온도·GMIN을 생성 때 상수로 접어 넣기 때문에 회로망 영역 매개변수 (domain_parameters.jl)로 다시 짜야 해서
   미룸 (공통 파일 변경). Simplified Generator는 문서에 식이 없다 (전원 뒤 임피던스 + 처짐 제어라고만 씀).
   미룬 것: SPICE NIGBT (Hefner 모델, 문서에 정의 없는 기호 μn, μp, μc, Q, Cmin, Cbcj → Hefner & Diebolt, IEEE TPEL
   9(5), 1994 함께 봐야 함). N-Channel IGBT (데이터시트 값에서 Is, K를 푸는 식이 문서에서 깨져 읽힘). Gate Multiplexer
   5종 (벡터 전기 포트 G와 순서가 문서에 없음 → Converter (Three-Phase)와 함께). 310r Meyer·전하 보존 용량
   (spicenmos 문서 offset 100000 이후).
2. 변환기 24개: 평균값 Chopper는 전류 부호 대응, Gate Multiplexer는 순서, Average-Value VSC는 식이 문서에 없다
   (확인 필요). Buck·Boost·Buck-Boost·H-Bridge는 304a 이상 스위치로 조립하는 방향.
3. 변압기 8개 (Two-Winding Transformer (Three-Phase)는 pu 기준이 문서에 없다), 선로 4개.
4. 동기기 11개, Battery Single Particle은 문서 식이 부족해 뒤로 미룬다 (Battery는 PC .ssc 명세 필요).

### 일하는 법
- 식 출처: ee_lib는 암호화 .sscp → WebFetch로 MathWorks 문서 식. batt_lib는 PC (local/ssc) 원본을 원격 세션이
  제 말로 옮긴 명세 (저장소에 넣지 않는다).
- 묶음마다: src 파일 + `case_registry_3NN.jl` (CLI 등록) + index.jl include·export, `benchmarks/lib_electrical/<이름>_fixtures.jl`
  (블록 코드와 따로 쓴 기준해, DOPRI5 rtol 1e-12) + `bench_<이름>.jl` (DOPRI5·BDF rtol 1e-10, 한계 = 관측 최대 × 2 안팎),
  `test/lib_electrical/<이름>.jl` (index.jl에 include), docs/tasks·reports, inventory benchmark 칸, 이 문서 표.
- 시험: 새 파일 하나 `julia --project=. /tmp/one_run.jl <절대 경로>` (모듈로 감싸 include), 작업 폴더 전체
  (test/lib_electrical/index.jl, 약 9분), 정리 규칙 `julia --project=. -e 'using Test; const ROOT = pwd(); include("test/cleanup.jl")'`
  (`if !(`, `== true/false` 금지, 한 글자 변수는 정해진 기호만, 공개 함수 docstring).
- 통과하면 PR을 만들고 바로 병합한 뒤 코디네이터에 알린다. docs/progress.md, handoff.md, plan.md는 고치지 않는다.
- 회로망 주의는 아래 "식의 출처" 다음 절들과 메모 참고: 회로망 입력 순서 = 부품 추가 순서, 용량 고리는 singular,
  강성 회로는 BDF만.

## 진행

| 항목 | 값 |
|---|---|
| 전체 블록 | 301 |
| 끝난 블록 | 245 (Electrical) + Battery 14 |
| Simscape 비교 대기 | 300 P1~P8, 301 W1~W3, 301b Q1, 302 X1~X4, 303a M1, 304a D1~D4, 303b T1~T5, 303c O1~O3, 303d R1~R4, 303e S1~S4, 304b B1~B4, 304c E1~E4, 304d Q1~Q6, 306a H1~H7, 302b S1·S2·B1·B2, 304e M1·M2, 308a D1~D7, 306b T1~T6, 305a A1~A4, 305b L1~L8, 305c S1~S4, 305d O1~P3, 307a X1~D2, 309a T1~L2, 309b C1~C2, 310a D1~I2, 310b M1~M4, 310c I1~I4, 310d S1~S3, 310e B1~B3, 310f V1~V3, 310g N1~N4, 310h W1~W2, 310i R1~E2, 310j T1~T3, 310k A1~A2, 310l F1~F3, 310m S1~S3, 310n C1~C3, 320a E1~E3, 320b K1~K5, 320c H1~H3, 320d F1~F3, 320e Q1~Q3, 310o F1~F6·D1·S1, 310p N1~P2, 310q J1~P2, 310r M1~P2, 310s G1·M1·L1, 310t V1·D1·I1, 310u S1~T2, 310v W1·Z1, 310w P1·S1, 310x S1·D1·H1·N1, 310y W1·I1, 310z D1·M1, 311a B1·B2, 311b P1·Z1, 311c B1·D1·C1, 311k U1·U2 (매개변수 이름표를 받은 뒤 비교 스크립트를 쓴다) |

## 제안 작업 순서 (같은 식 블록을 묶는다)

- 300 수동 소자 기본 (Capacitor, Inductor, 가변·비선형 소자, 부하). Foundation 전기 소자 식을 다시 쓴다.
- 301 파형 원천 20개 (Sources 8, SPICE 파형 원천 12). 301b SPICE 다항식 제어 원천 8개. 3상 원천은 306에서 한다.
- 302 스위치·차단기·퓨즈·계전기 (Switches & Breakers 12, SPICE Passives 3) = 15개. Circuit Breaker (with arc)는 뒤로 미룸.
- 303 센서·변환기 24개: 303a 측정 센서 8, 303b 전기-열 변환기 5 (Thermistor, PTC, Thermocouple, Peltier, Strain Gauge),
  303c 광·압력 (LED, Photodiode, Pressure Transducer), 303d 회전 위치 센서 (Resolver, 엔코더 2, 유도형), 303e 나머지 (가속도계, 자이로, 근접, PS Sensor).
- 304a 이상 스위칭 반도체 6개 (Ideal Semiconductor Switch, MOSFET·IGBT (Ideal, Switching), GTO, Thyristor (Piecewise Linear), Half-Bridge).
- 304 나머지 반도체 (다이오드, MOSFET, IGBT, BJT, JFET 물리 모델)와 SPICE 반도체 8개.
- 305 집적 회로와 논리 21개.
- 306 변압기·선로 18개, 3상 연결 (Connectors & References 14개).
- 307 변환기 27개 (평균값 모델 먼저).
- 308~ 전기 기계 56개 (직류 전동기 → 유도기 → 동기기·PMSM → 스테퍼·릴럭턴스 → 압전·솔레노이드). dq 변환 공통 코드를 먼저 만든다.
- 끝: Simscape Battery 16개.

작업 폴더 스레드가 식을 보고 묶음을 더 나누거나 합쳐도 된다. 바꾸면 이 목록을 고친다.

## 묶음 (라이브러리, 절, 그룹별 블록 수)

| 라이브러리 | 절 | 그룹 | 블록 |
|---|---|---|---|
| Simscape Electrical | Additional Components | SPICE Passives | 3 |
| Simscape Electrical | Additional Components | SPICE Semiconductors | 8 |
| Simscape Electrical | Additional Components | SPICE Sources | 20 |
| Simscape Electrical | Connectors & References | - | 14 |
| Simscape Electrical | Electromechanical | Asynchronous | 7 |
| Simscape Electrical | Electromechanical | Brushed Motors | 5 |
| Simscape Electrical | Electromechanical | - | 5 |
| Simscape Electrical | Electromechanical | Mechanical | 2 |
| Simscape Electrical | Electromechanical | Mechatronic Actuators | 9 |
| Simscape Electrical | Electromechanical | Permanent Magnet | 10 |
| Simscape Electrical | Electromechanical | Reluctance & Stepper | 7 |
| Simscape Electrical | Electromechanical | Synchronous | 11 |
| Simscape Electrical | Integrated Circuits | - | 10 |
| Simscape Electrical | Integrated Circuits | Logic | 11 |
| Simscape Electrical | Passive | - | 24 |
| Simscape Electrical | Passive | Lines | 7 |
| Simscape Electrical | Passive | RLC Assemblies | 6 |
| Simscape Electrical | Passive | Thermal | 4 |
| Simscape Electrical | Passive | Transformers | 11 |
| Simscape Electrical | Semiconductors & Converters | Converters | 27 |
| Simscape Electrical | Semiconductors & Converters | - | 23 |
| Simscape Electrical | Semiconductors & Converters | Semiconductor Switch Selector | 1 |
| Simscape Electrical | Sensors & Transducers | - | 24 |
| Simscape Electrical | Sources | - | 20 |
| Simscape Electrical | Switches & Breakers | - | 11 |
| Simscape Electrical | Switches & Breakers | Relays | 2 |
| Simscape Electrical | Utilities | - | 3 |
| Simscape Battery | Cells | - | 4 |
| Simscape Battery | Cells | Electrochemical | 1 |
| Simscape Battery | Connectors | - | 1 |
| Simscape Battery | Cyclers | - | 3 |
| Simscape Battery | HIL | - | 3 |
| Simscape Battery | Thermal | - | 4 |

## 식의 출처

ee_lib 블록 원본은 PC 설치 폴더에서도 암호화된 `.sscp`다 (2026-12-18 PC 원격 세션 확인). 그래서 Electrical은
문서 식과 SPICE 정의로 구현하고 Simscape 결과 CSV로 검증한다. batt_lib의 `.ssc`는 PC `local/ssc/battery`에 평문으로 있다.

## 끝난 작업

| 작업 | 블록 수 | 병합 | Simscape 비교 |
|---|---|---|---|
| 300 수동 소자 기본 | 10 | PR #18 | 대기 |
| 301 파형 원천 | 20 | PR #18 | 대기 |
| 301b SPICE 다항식 제어 원천 | 8 | PR #18 | 대기 |
| 302 스위치·차단기·퓨즈·계전기·SPICE 스위치 | 15 | PR #18 | 대기 |
| 303a 측정 센서 | 8 | PR #18 | 대기 |
| 304a 이상 스위칭 반도체 | 6 | 대기 | 대기 |
| 303b 전기-열 변환기, Strain Gauge | 5 | 대기 | 대기 |
| 303c LED, Photodiode, Pressure Transducer | 3 | 대기 | 대기 |
| 303d 회전 위치 센서 | 4 | 대기 | 대기 |
| 303e 신호형 센서 (PS Sensor, Gyro, Accelerometer, Proximity) | 4 | 대기 | 대기 |
| 304b Gate Driver, Half-Bridge Driver, Current Limiter, Optocoupler | 4 | 대기 | 대기 |
| 304c Diode, SPICE Diode | 2 | 대기 | 대기 |
| 304d NPN·PNP Bipolar Transistor, N·P-Channel JFET, N·P-Channel MOSFET | 6 | 대기 | 대기 |
| 306a Mutual Inductor, Three-Winding Mutual Inductor, Thermal Resistor, Cauer·Foster Thermal Model, Heatsink | 6 | 대기 | 대기 |
| 302b Solar Cell, Battery (Sources) | 2 | 대기 | 대기 |
| 304e NMOS·PMOS Capacitor | 2 | 대기 | 대기 |
| 308a DC·Shunt·Universal·Compound Motor, Machine Inertia | 5 | 대기 | 대기 |
| 306b 3상 원천 4, RLC (Three-Phase), Wye·Delta-Connected Load, 3상 연결 8 | 15 | 대기 | 대기 |
| 305a Finite-Gain·Band-Limited Op-Amp, Multiplier, Comparator | 4 | 대기 | 대기 |
| 305b CMOS NOT·Buffer·AND·NAND·OR·NOR·XOR, Schmitt Trigger | 8 | 대기 | 대기 |
| 305c D Flip-Flop, D Latch, S-R Latch | 3 | 대기 | 대기 |
| 305d OTA, Voltage-Controlled Oscillator, Controlled PWM Voltage | 3 | 대기 | 대기 |
| 307a Crystal, Supercapacitor, Diffusion Resistor | 3 | 대기 | 대기 |
| 309a Center-Tapped Transformer, Transmission Line (집중 정수) | 2 | 대기 | 대기 |
| 309b Coupled Lines (Pair), Coupled Lines (Three-Phase) | 2 | 대기 | 대기 |
| 310a Average-Value DC-DC Converter, Rectifier·Inverter (Three-Phase) | 3 | 대기 | 대기 |
| 310b PMSM, Synchronous Reluctance Machine | 2 | 대기 | 대기 |
| 310c Induction Machine Squirrel Cage, Wound Rotor | 2 | 대기 | 대기 |
| 310d Stepper Motor, Unipolar Stepper Motor | 2 | 대기 | 대기 |
| 310e BLDC | 1 | 대기 | 대기 |
| 310f Wye·Delta-Connected Variable Load, Wye-Connected Variable Load (lagging) | 3 | 대기 | 대기 |
| 310g Nonlinear Inductor | 1 | 대기 | 대기 |
| 310h Winding | 1 | 대기 | 대기 |
| 310i Nonlinear Reluctance, Eddy Current | 2 | 대기 | 대기 |
| 310j Battery (Table-Based) (ee_lib Sources) | 1 | 대기 | 대기 |
| 310k Circuit Breaker (with arc) | 1 | 대기 | 대기 |
| 310l Fault, Fault (Three-Phase) | 2 | 대기 | 대기 |
| 310m Switched Reluctance Machine, (Multi-Phase) | 2 | 대기 | 대기 |
| 310n Constant Current Load (Three-Phase) | 1 | 대기 | 대기 |
| 310o PMSM Four·Five·Six-Phase, PMLSM, PMSM (DQ0), PMSM (Single-Phase) | 6 | 대기 | 대기 |
| 310p SPICE NPN, SPICE PNP | 2 | 대기 | 대기 |
| 310q SPICE NJFET, SPICE PJFET | 2 | 대기 | 대기 |
| 310r SPICE NMOS, SPICE PMOS | 2 | 대기 | 대기 |
| 310s Machine Mechanical Power | 1 | 대기 | 대기 |
| 310t Variable Gap Capacitor | 1 | 대기 | 대기 |
| 310u Programmable Voltage Source, (Three-Phase) | 2 | 대기 | 대기 |
| 310v Load Flow Source | 1 | 대기 | 대기 |
| 310w Transmission Line (Three-Phase) | 1 | 대기 | 대기 |
| 310x Passive Harmonic Filter (Three-Phase) | 1 | 대기 | 대기 |
| 310y Wind Turbine (Mechanical) | 1 | 대기 | 대기 |
| 310z Piezo Stack | 1 | 대기 | 대기 |
| 311a Piezo Bender | 1 | 대기 | 대기 |
| 311b Solenoid | 1 | 대기 | 대기 |
| 311c Busbar, Busbar (DC), Cable and Connectors | 3 | 대기 | 대기 |
| 311d Buck, Boost, Buck-Boost Converter | 3 | PR #103 | 통과 (최대 7.8e-9, 비동기형 보호 다이오드 추가 뒤) |
| 311e One-, Two-, Four-Quadrant Chopper | 3 | PR #107 | 통과 (최대 3.3e-9) |
| 311f Converter (Three-Phase), Rectifier (Three-Phase) | 2 | PR #114 | 통과 (정류기 1.9e-6, 인버터 5.9e-10) |
| 311g Three-Level Converter (Three-Phase) | 1 | PR #122 | 통과 (최대 5.1e-10, T2는 Foundation 소자 회로) |
| 311h Bidirectional DC-DC Converter | 1 | PR #125 | 통과 (최대 2.6e-8, 311m에서 이중 능동 브리지 고친 뒤) |
| 311i AC-DC Converter (Three-Phase) | 1 | PR #127 | 통과 (2.5e-10, 311m에서 기생 컨덕턴스 고친 뒤) |
| 311j Constant Power Load·Dynamic Load (Three-Phase) | 2 | PR #131 | 통과 (8.4e-10) |
| 311k Push-Pull Output | 1 | PR #134 | 대기 |
| 311l Semiconductor Switch Selector (Switch) | 1 | PR #137 | 해당 없음 (기존 블록을 고름) |
| 311m Average-Value Chopper | 1 | PR #142 | 통과 (7.0e-15) |
| 311n Timer | 1 | PR #146 | 통과 (T1 2.0e-8, T2 1.2e-8, 311o에서 게이트 식 고친 뒤) |
| 320a Battery Equivalent Circuit (batt_lib) | 1 | 대기 | 대기 |
| 320b Charger, Discharger, Cycler | 3 | 대기 | 대기 |
| 320c Active·Passive·Passive Balancing Interface | 3 | 대기 | 대기 |
| 320d Fuel Cell Equivalent Circuit | 1 | 대기 | 대기 |
| 320e Edge Cooling, Parallel Channels, U-shaped Channels | 3 | 대기 | 대기 |
| 311o Battery Single Particle (batt_lib) | 1 | PR #150 | 통과 (2.2e-9, 도금 전환 4가지 확인) |
| 311p Two-Winding Transformer (Three-Phase) | 1 | PR #155 | 통과 (X1~X4, 5.7e-8 이하, 5다리 귀환 다리 맴돌이 고리 추가 뒤) |
| 311q Three-Winding Transformer (Three-Phase) | 1 | PR #162 | 통과 (W1~W3, 6.1e-8 이하) |
| 311r Earthing Transformer | 1 | 단자 어드미턴스 2.1e-13 | 통과 (기준해 모델 대 측정) |
| 311s Zigzag-Delta-Wye Transformer | 1 | 단자 어드미턴스 3e-12 (10가지) | 통과 (누설 + R_m 조합은 Simscape가 멈춰 없음) |
| 311t Tap-Changing Transformer | 1 | 어드미턴스 8e-16, 탭 논리 6가지 | 통과 |
| 311u Phase-Shifting Transformer | 1 | 어드미턴스 6.4e-11 (48펄스 7.5e-6) | 통과 |
| 311v Nonlinear Transformer, Three-Winding Nonlinear Transformer | 2 | 어드미턴스 2.5e-15, 무부하 7사례 2.1e-5 | 통과 |
| 311w Nonlinear Inductor·Transformer Smooth·히스테리시스 (선택지) | 0 | 무부하 5사례 7.0e-6 이하 | 통과 |
| 311x 3상 변압기 포화 (선택지), H-Bridge, Average-Value VSC (Three-Phase) | 2 | 포화 3.1e-6, H-Bridge 1.0e-7, VSC 2.7e-6 | 통과 |
| 311y Synchronous Machine Round Rotor, Salient Pole, Model 1.0 | 3 | Round·Salient 8사례 4.0e-7 (312c), Model 1.0 대기 | 기준해 1.8e-7 |
| 311z SRM 음 전류 식 (Simscape 방식), 전동기 기본값 | 0 | SRM S1~S3 9.5e-9 | 통과 |
| 312a Synchronous Machine Model 2.1, GENTPJ | 2 | 대기 (PC) | 기준해 4.0e-10 |
| 312b Induction Machine (Single-Phase) | 1 | 대기 (PC) | 기준해 1.8e-9 |
| 312c Simplified Synchronous Machine | 1 | C1~C2 3.5e-7 | 기준해 2.9e-9 |
| 312d Fully Differential Op-Amp | 1 | G1~G6 6사례 6.0e-6 (5사례 BDF 대기) | 같음 (PC 식) |
| 312i Synchronous Machine (Six-Phase) | 1 | S1~S2 1.2e-7 | 기준해 2.7e-9 |
| 312k Field Circuit, 측정 블록 3종, Simplified Induction Motor | 5 | F1~F2 1.9e-9, 측정 6.3e-11, M1~M2 2.3e-8 | 기준해 3.4e-9 |
| 312l DC Cable (물리 이론) | 1 | 주 모드·도착 시각 2 % 안, 심선 전류 다름 | 기준해 1.3e-7 |
| 312m AC Cable (Three-Phase) | 1 | 11사례 1.1e-7 (g 단자 전류 제외) | 기준해 7.4e-8 |
| 312p Fuel Cell, Electrolyzer | 2 | 22사례 8.1e-6 (PC 측정 식) | 문서 식 1e-9 |
| 312q DC-DC Converter, Thyristor | 2 | DC-DC 22사례 4.4e-9, 표 방식 10사례 3e-6, 기본 방식 일부 다름 | PC 측정 식 |
| 312r Stepper 구동기 2종, Dynamic Load, Magnetic Core | 4 | 구동기 13사례 1.1e-7, 부하 14사례 2.7e-5, 자심 작은 고리 1.4e-6 (맴돌이·권선 구동 다름) | PC 측정 식 |
| Battery, Battery (Table-Based) (batt_lib/Cells): batt_lib에 파일이 없어 ee_lib 302b·310j 구현을 가리킴 | 2 | 302b, 310j | 대기 |
| Floating Reference, Open Circuit (ee_lib/Connectors & References): MathWorks 문서상 Foundation 블록과 같은 블록이라 055a 구현을 가리킴 | 2 | 055a | 대기 |

## 남은 선택지 (블록은 끝났지만 일부 선택지가 빠짐)

- 냉각판 3종: 관 동적 압축성 끔 (Nuri PipeTL에 아직 없음), 두 면 판 온도 출력은 평균 대신 시트별. U자 채널 막힌 관은 원본 연결대로 (MATLAB 유량 0 확인 대기).
- Fuel Cell Equivalent Circuit: 이상 다이오드 (I ≤ 0 차단), 단자 전압 범위 경고, 관측 변수 (손실 열, 경계 물 흐름, 평균 저항). I ≤ I₀은 Simscape 오류 대신 직선 연장.
- Battery Equivalent Circuit: 높이 분포 열 모델, 사이클·달력 노화, 고장, 보외 Error, 전압 범위 경고.
- Constant Current Load (Three-Phase): 행동 (전력) 고장, 조류 계산. 떠 있는 Y 중성점 기준 전류는 가정.
- Switched Reluctance Machine: 기하·표 자속 방식, 철손 (자화 저항, 철손 표), 열 포트. 상 순서 (θ_k = θ − (k−1)θ_st)와 음 전류 홀함수 확장은 가정.
- Fault: 행동 (전압·전류 범위와 실패 시간) 조건, 보고 Warn/Error. 3상은 합성 포트 대신 (a, b, c, g).
- Circuit Breaker (with arc): 전기 제어 포트 선택지. 다시 닫을 때 g₀ 되돌림 여부 (문서에 없음, Simscape 비교로 확인).
- Battery (Table-Based): 열 포트 (온도 상태), 노화 (fade), 달력 노화, 보외 Error, 단자 전압 범위 경고. 온도 표는 고정 모의 온도만.
- Accelerometer: 동특성 없음 (회로망이 속도의 시간 미분을 주지 않음, 공통 코드 필요), PWM 출력.
- Power Sensor: 주기 평균 선택지.
- LED, Photodiode, Optocoupler: 접합 용량, 온도 의존성, 열 포트 (304 Diode 작업에서).
- Gate Driver, Half-Bridge Driver: 고장 (State fault) 선택지.
- 직류 브러시 전동기: 열 포트, 고장, 권선 계자 DC Motor의 stall·rated 매개변수화, Universal 교류 정격값, Compound 데이터시트, 인덕턴스 0.
- 3상 원천·부하: 고장, 정격 전력 모드의 정상 상태 시작, 직렬 구조 정격 전력.
- Op-Amp·Comparator: 잡음, Comparator 입력 용량·전파 지연.
- Average-Value DC-DC Converter: Average value 구현 (LC 동특성).
- H-Bridge (311x): Unsmoothed 평균 모드, 외부 전원, 열 포트.
- Average-Value VSC (Three-Phase) (311x): 크기·위상 입력, ENA (정류기) 모드, 손실 표 (Profile), 열 포트, 합성 3상 포트.
- 3상 변압기 (311p·311q): 시험 자료 매개변수화, 열 포트. 포화는 311x에서 더함.
- Busbar·Busbar (DC)·Cable and Connectors (311c): 측정 포트, 재료 표, 열, 고장, 배열 포트. 핀 누설 위치는 가정.
- Buck·Boost·Buck-Boost Converter (311d): Averaged Switch, 전기 게이트 포트, 전하 동특성 다이오드. 회로 연결은 표준 회로 가정.
- Converter·Rectifier (Three-Phase) (311f): 합성 3상 포트, 등가 PWM 모델, Averaged Switch, 열 포트, 전하 동특성 다이오드. 게이트 순서는 Simscape로 확인.
- Push-Pull Output (311k): Quadratic 출력 모델. 원천 뒤집기·다이오드 꺼짐 컨덕턴스 가정.
- Constant Power Load·Dynamic Load (Three-Phase) (311j): 개방 고장, 합성 3상 포트. 전압 측정 거르기 가정.
- AC-DC Converter (Three-Phase) (311i): 합성 3상 포트, 주파수-시간 모의. 최소 교류 전압 아래는 Simscape가 멈춤 (Nuri는 분모 하한 확장).
- Bidirectional DC-DC Converter (311h): 절연형 6스위치, 등가 PWM 모델, Averaged Switch, 전하 동특성 다이오드.
- Three-Level Converter (311g): 합성 3상 포트, Averaged Switch, 열 포트, 전하 동특성 다이오드. 팔 안 게이트 순서 가정.
- 초퍼 3종 (311e): Averaged Switch, 전기 게이트 포트, 전하 동특성 다이오드, PWM 등가 모델, 열 포트. 회로 연결 가정.
- Solenoid (311b): 열 포트. 멈춤 힘 식, 인덕턴스 상수 항 없음은 가정 (보고서).
- Piezo Bender (311a): 관성 끈 준정적 모델, 에너지 정보. ε 역산 계수와 부호 관례는 보고서.
- Piezo Stack (310z): 히스테리시스 (문서도 없음). 적층 집중 계수 유도와 데이터시트 용량 = 자유 용량은 가정 (보고서).
- Wind Turbine (Mechanical) (310y): 추력, case 포트. 토크 매끄럽게 하기 꼴, 기본 C_p 가운데 행은 가정 (보고서).
- Passive Harmonic Filter (Three-Phase) (310x): C형 고역, 복합 3상 포트. 가지 배치와 가지 전압 V 해석은 가정 (보고서).
- Transmission Line (Three-Phase) (310w): 고장, 두 구간 모델, 복합 3상 포트. 가운데 마디 대지 용량은 g1 (가정).
- Load Flow Source (310v): PV·PQ 모선, 임피던스 있는 Swing (load-flow 초기화 필요), Expanded 포트.
- Programmable Voltage Source (310u): External 입력, 잡음, Expanded 포트. 변화 함수 꼴은 가정 (보고서).
- SPICE NMOS·PMOS (310r): Meyer·전하 보존 내재 용량, 매개변수 온도식, NSUB·TOX 유도 매개변수, 잡음, 열 포트. 기본값은 SPICE3 값 (보고서).
- SPICE NJFET·PJFET (310q): 잡음, 열 포트. RD·RS 연결 위치는 SPICE 관례 (보고서).
- SPICE NPN·PNP (310p): 잡음, 열 포트. 기판 전하 위치, τ_F의 VTF·I_be 해석은 가정 (보고서). pF 용량 기본값은 작업 136 뒤로 시험하지 않았다.
- 다상·선형·dq0·단상 PMSM (310o): 표 선택지, 철손, 열 포트, 합성 포트. 4상 오프셋, 6상 z 행, DQ0 포트 전류, 단상 정지 위치는 가정 (보고서).
- PMSM·Synchronous Reluctance Machine·BLDC: 표 Ld·Lq·PM, 철손, 열 포트, 개방 끝 권선, 델타 권선 배치 확인.
- 유도 기계: per-unit 매개변수, 포화, 열 포트, pu 출력, 부하 조류 시작, 영상 자속 식 확인.
- 스테핑 전동기: Averaged 방식, 열 포트, 단극 반 권선 결합.
- Nonlinear Inductor: (311w에서 Smooth·히스테리시스 더함) 열 포트·고장 없음.
- Winding: 권선 고장, 열 포트.
- Nonlinear Reluctance·Eddy Current: 히스테리시스, Smooth 보간, 열 포트.
- Coupled Lines (Three-Phase): 고장 (Faults).
- Transmission Line: 지연 기반 (무손실·손실), 분포 정수 모델.
- Diffusion Resistor: 열 포트, 무작위 공차, 동작 한계, 고장, 열 잡음.
- Controlled PWM Voltage: Discrete-time 사건 방식. VCO 위상식 가정 (Simscape 비교로 확인).
- CMOS 논리·Schmitt Trigger·순차 논리: Quadratic 출력 모델. D Flip-Flop Invalid 포트 (설정·유지 시간).
- Diode: 전하 동특성 (Lauritzen-Ma, 역회복), 표 I-V, 열 손실·열 포트, 고장.
- MOS Capacitor: 표 (Cgb(T, Vgb)) 선택지, PMOS 식 확인.
- Solar Cell: 열 포트. Battery: 온도 (T2), 노화 (fade), 달력 노화, 열 포트.
- 결합 인덕터·열 모델: 공차·동작 한계·고장, Foster 정상 상태 시작 (Simscape 기본값 On), Cauer의 Foster 계수 변환, Heatsink 표 보간 규칙 확인.
- 트랜지스터: BJT 전송 시간 (TF, TR), 두 번째 측정 온도 데이터시트 방식, MOSFET 표면 전위 모델·4단자·몸체 다이오드·표 용량, 열 포트, 고장.
