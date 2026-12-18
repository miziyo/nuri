# 306b Electrical 3상 원천, RLC·부하, 3상 연결

3상 합성 포트 (~)는 상마다 따로 포트 (a, b, c)로 펼친다 (Expanded three-phase ports). 상 위상은 a 0, b −2π/3, c +2π/3.

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Voltage Source (Three-Phase) | `ThreePhaseVoltageSource` | v_k = V₀[sin(ωt + φ + θ_k) + Σ r_h sin(h(ωt + φ + θ_k))], V₀ = √2 V_LL/√3, 직렬 R·L (X/R, R, L, RL, 없음) |
| Current Source (Three-Phase) | `ThreePhaseCurrentSource` | i_k = √2 I sin(ωt + φ + θ_k), n → 상 |
| Controlled Voltage Source (Three-Phase) | `ControlledThreePhaseSource(quantity=:voltage)` | 순시 입력 [v_a v_b v_c] 또는 사인 (V_t, φ) |
| Controlled Current Source (Three-Phase) | `ControlledThreePhaseSource(quantity=:current)` | 순시 [i_a i_b i_c] 또는 사인 (I, φ), 병렬 누설 G |
| RLC (Three-Phase) | `RLCThreePhase` | 상마다 R, L, C 직렬·병렬 11가지 구조 + 기생 소자 |
| Wye-Connected Load | `ThreePhaseLoad(connection=:wye)` | 가지 상 → n. 정격 전력: R = V²/P, L = V²/(ω Q_L), C = −Q_C/(ω V²) |
| Delta-Connected Load | `ThreePhaseLoad(connection=:delta)` | 가지 a→b, b→c, c→a. 정격 전력: R = 3V²/P 등 |
| Electrical Reference | `ElectricalReference` | v = 0 |
| Open Circuit (Three-Phase) | `OpenCircuitThreePhase` | 전류 0 |
| Grounded Neutral (Three-Phase) | `GroundedNeutral` | v_a = v_b = v_c = 0 |
| Floating Neutral (Three-Phase) | `FloatingNeutral` | v_a = v_b = v_c, 기준으로 누설 G |
| Neutral Port (Three-Phase) | `NeutralPort` | 세 상을 n에 단락, n에서 누설 G |
| Delta Reference (Three-Phase) | `DeltaReference` | v_a + v_b + v_c = 0, 각 상에 같은 전류 |
| Phase Splitter | `PhaseSplitter` | 상마다 단락 |
| Phase Permute | `PhasePermute` | a1 → c2, b1 → a2, c1 → b2 단락 |

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 문서에 식이 없어 가정한 것:
- 부하 정격 전력 매개변수화는 단일 소자와 병렬 구조에서만 쓴다 (직렬 구조의 전력 정의가 문서에 없다).
- 부하와 RLC의 처음 인덕터 전류, 축전기 전압은 0이다 (Simscape 정격 전력 모드는 정격 단자 전압의 정상 상태에서 시작한다).
- 원천 고조파 h의 상 위상은 h θ_k (θ_b = −2π/3, θ_c = +2π/3)다.
- Delta Reference: v_a + v_b + v_c = 0이고 세 상에 같은 전류가 기준으로 나간다 (문서에 식 없음).
- 고장 (Fault) 선택지는 없다.

## 시험 모델 (`benchmarks/lib_electrical/three_phase_fixtures.jl`)

T1 원천 기본값 (X/R) → Y 직렬 RL, T2 고조파 원천 + 직렬 RL → Δ 병렬 RC + Delta Reference, T3 3상 전류 원천 → RLC 병렬 RL
→ Grounded Neutral, T4 제어 전압 원천 (사인, 위상 입력 변화) → R → Y 병렬 RLC (정격 전력), T5 제어 전류 원천 (순시) →
Phase Permute → Y R + Electrical Reference, T6 이상 원천 → Phase Splitter (+ Open Circuit) → R → Floating Neutral.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)의 결과가 기준해와 상대 오차 1e-8 안에 든다.
- 단위 시험: 원천 임피던스와 파형, RLC 가지 구조와 부하 값, 연결 블록 (Phase Permute, Neutral Port, Grounded Neutral,
  Delta Reference), 케이스 파일 등록.
