# 051a 부하 의존 효율과 가변 효율 기어: Simscape 시험 기록

시험 스크립트: `gear_probe.m` (051 시험에 물리 신호 입력 'S'를 더함), `run_probes.m`, `run_probes2.m`, `run_probes3.m` (배치 MATLAB R2026a, ode15s RelTol 1e-10, 2 s).
자료: `data/probe_<이름>.csv` (열: t, 포트마다 (속도, 센서 값), 신호 포트는 (신호 값, 0), 온도가 기록되면 끝에 T [K]).
부품으로 들어가는 토크는 센서 값의 반대 부호다 (t = −센서). 051과 같다.

## 0. 범위

- 051a: Simple Gear의 `loadDependent`, `temperatureLoad`, Harmonic Drive (링 고정)의 같은 두 모델, Simple Gear with Variable Efficiency.
- 051b로 미룸: Simple Gear 백래시 (충돌 모드), Limited-Slip Differential (클러치 잠김). 두 블록은 사건 모드가 있는 다른 종류의 법칙이다.
- 고장 (fault): 문서 (R2026b)의 Simple Gear에 "Faulted efficiency", "Faulted angle range"가 있다. 고장은 블록 대화상자가 아니라 Simulink Fault Analyzer로 붙인다. 이 컴퓨터에는 Fault Analyzer가 설치되어 있지 않다 (`ver`에 없음, `Simulink.fault.addFault` 없음, 라이선스 시험은 1). 따라서 시험하지 못했다. 뒤로 미룬다.
- Harmonic Drive 링 회전은 부하 의존 모델을 제공하지 않는다 (문서, 대화상자).

## 1. 부하 의존 효율 (`loadDependent`)

기호: g 기어비, s 방향 (opposite −1, same +1), ω_B = s g ω_F. τ_i 무부하 입력 토크 (`T_noload`), T_n 정격 출력 토크 (`T_nom`), η 정격 효율 (`efficiency_nom`), ω_th 속도 문턱 (`w_thr`).
t_B, t_F는 점성 토크를 뺀 맞물림 토크다 (t_B = 포트 토크 − μ_B ω_B, t_F = 포트 토크 − μ_F ω_F, LD4 3.3e-10, HL2 2.2e-11).

    t_id = −s g t_B                        (t_B에서 동력 보존으로 옮긴 F 쪽 토크)
    th = tanh(4 ω_F / ω_th),   a = |th|
    t_id = c t_F − g τ_i th
    c = 1 / (1 − a (1 − η_o))       F가 출력 (t_F ω_F < 0, B가 구동)
    c = 1 / (1 + a (1/η_i − 1))     F가 입력 (t_F ω_F > 0, F가 구동)
    1/η_o = 1/η − g τ_i / T_n,   η_i = η + g τ_i / T_n

- 포화 (a = 1)에서 손실 L = t_F − t_id는 |t_F|에 대해 아핀이다: F 출력 |L| = g τ_i + k |t_F| (k = 1/η − 1 − g τ_i/T_n), F 입력 |L| = g τ_i + k' |t_F| (k' = 1 − η − g τ_i/T_n). 두 방향 모두 |t_F| = T_n에서 효율이 η다.
- 문서의 효율 식 η = τ_F/(g τ_idle + (k + 1) τ_F)는 F 출력 방향의 포화 식이다. 반대 방향 식과 문턱 아래 식은 문서에 없다 (시험으로 정함).
- 잔차 (모든 점, 포화와 문턱 아래 포함): LD1 2.4e-10, LD3 1.9e-8, LD5 4.6e-10, LD6 6.3e-10, LD7 1.2e-9. LD6은 same, g = 3. LD7은 g = 0.5.
- Harmonic Drive 링 고정 (HL1, HL2): Simple Gear (g = n_E/(n_C − n_E), opposite, B = wave generator, F = flexspline)와 같은 식. HL1 상대 3.5e-9 / 9.5 N·m, HL2 상대 2.2e-11.
- 꺾임: t_F = 0에서 c가 바뀌고 (값은 연속, 기울기 불연속), ω_F = 0에서 a = |th|의 기울기와 방향이 바뀐다. 따라서 사분면 (sign ω_F, sign t_F)이 모드다.

### 유효 범위 (Simscape 컴파일 검사, run_probes3.m)

- τ_i ≥ 0 (0 허용), τ_i < T_n ("Input shaft torque at no load must be less than Nominal output torque"), T_n > 0.
- 0 < η < 1 − g τ_i / T_n (오류 문장 그대로). 즉 η_i < 1, k' > 0.
- ω_th > 0.

## 2. 온도·부하 의존 효율 (`temperatureLoad`)

- η(T, L) = 2차원 표 (행 온도 `temperature_TLU`, 열 부하 `load_TLU`)의 쌍선형 보간. 표 밖은 끝값으로 자른다 (TL3: T 270~459 K, 표 280~340 K. 부하 −10.8~21.4, 표 1~10).
- 부하 L = t_B (B의 맞물림 토크, **부호 그대로**). 음의 부하는 표의 첫 열 값이 된다 (TL1, TL2. |t_B|, −t_B, |t_F|로는 0.05 이상 틀림).
- 식은 1절에서 τ_i = 0, η_o = η_i = η(T, t_B)로 둔 것이다: t_id = c t_F, c = 1/(1 − a(1 − η)) (F 출력), 1/(1 + a(1/η − 1)) (F 입력).
- 잔차: TL1 1.4e-8, TL2 9.3e-9, TL3 2.6e-10 (점성 포함).
- Harmonic Drive (HT1): 부하는 wave generator (B) 토크, 같은 식 (상대 2.6e-7, 온도를 사다리꼴 적분으로 재구성한 오차).
- 열: H로 가는 열 = 부품으로 들어온 동력의 합 = (t_B − λ) ω_B + μ_B ω_B² + μ_F ω_F² (λ = t_id/(−s g)). 단열 시험에서 온도 = T₀ + ∫P dt / m (TL1 3.9e-6, TL3 8.8e-5, 사다리꼴 오차).
- 처음 온도는 `temperature_specify = on`, priority High가 있어야 적용된다 (Simple Gear `temperature`, Harmonic `T_init`).

### 유효 범위

- 표 효율 > 0, 1 허용 (tl_eff1 OK, tl_eff0 오류). 부하 표는 엄격히 증가, 0과 음수 허용. 표 크기 = 온도 수 × 부하 수. ω_th > 0.

## 3. Simple Gear with Variable Efficiency

- 포트: LConn(1) E (물리 신호, 효율), LConn(2) B, RConn(1) F, 열 포트 선택 시 H.
- 051 통합 손실 식 그대로, 손실 포트 B (051 Simple Gear와 같다): t_B c(x) = λ, x = 4 t_B ω_B / p_th, η_d = η_r = clamp(E, η_min, 1).
- VE1 (E 0.1~1.1, 위쪽 자름) 9.1e-10, VE2 (E −0.1~0.9, η_min 0.2 아래쪽 자름, 점성, 열 포트) 2.2e-10.
- 열 포트 (`thermal_port = model`): 효율은 온도와 무관 (E만 씀). 열 = 들어온 동력의 합 (VE2 4.1e-6).
- 유효 범위 (run_probes4.m): η_min > 0 (0은 오류, 1과 1.1은 통과), p_th > 0, ratio > 0. η_min > 1은 Simscape가 받지만 뜻이 모호하므로 Nuri는 0 < η_min ≤ 1로 제한한다.
- Harmonic Drive 링 회전에 `friction_model = loadDependent`를 주어도 오류가 없다 (링 회전은 `friction_model_cs_rotate`를 쓰고 `friction_model`은 무시한다).

## 4. 비교 모델 7개 (benchmarks/matlab/simscape_gears_load.m, models.jl)

바깥 포트마다 관성, 감쇠, 토크 bias + amp sin(w t). 4 s, 기록 201개. 열 모델은 H → 2 K/W → 295 K.

| 모델 | 블록 | 내용 |
|---|---|---|
| SL1 | Simple Gear 부하 의존 | g 3 opposite, τ_i 0.05, T_n 5, η 0.85, ω_th 0.05, μ [0.01, 0.02] |
| SL2 | Simple Gear 부하 의존 | g 2 same, τ_i 0.1, T_n 3, η 0.8, ω_th 0.1. 두 원천이 순수 사인: ω_F와 t_F가 모두 0에서 시작 |
| ST1 | Simple Gear 온도·부하 | g 2 opposite, 부하표 [0.5, 2, 5], 4×3 행렬, ω_th 0.1, μ [0.01, 0.02], m 2, T₀ 299 |
| HL1 | Harmonic 부하 의존 | 100/102, τ_i 0.002, T_n 5, η 0.85, ω_th 0.05, μ [0.001, 0.01] |
| HT1 | Harmonic 온도·부하 | 100/102, 부하표 [0.02, 0.1, 0.2], ω_th 0.05, μ [0.001, 0.01], m 1, T₀ 299 |
| VE1 | Variable Efficiency | g 2 opposite, η_min 0.15, p_th 0.5, μ [0.01, 0.02], E = 0.6 + 0.5 sin 2t (위아래 자름) |
| VE2 | Variable Efficiency + 열 | g 3 same, η_min 0.3, p_th 0.5, μ [0.01, 0.02], E = 0.55 + 0.35 sin 1.5t, m 2, T₀ 299 |

- 독립 기준해 (`reference.jl`): 상태 ω_F (와 T). 우변마다 a_F에 대한 손실 식을 Newton으로 푼다. 모드를 고정하고 기록 간격을 적분한 뒤 감시 함수 부호가 바뀌면 이분법으로 교차를 찾고 다시 시작한다. 속도 0에서 다시 시작하면 DOPRI5의 첫 걸음 추정이 무너져서 (상태 크기 0, atol 1e-15) 시각을 상태로 하나 더했다.
- 기준해 자체 오차 (rtol 1e-12 해와 비교): 최대 1.8e-12 (VE2).
- 기준해 대 Simscape: SL1 5.6e-10, SL2 5.0e-10, ST1 1.2e-9, HL1 6.2e-10, HT1 4.8e-10, VE1 5.5e-10, VE2 3.1e-10.
- 기준해 사건 수: SL1 7, SL2 5, ST1 17, HL1 0, HT1 7, VE1 5, VE2 2.

## 5. Nuri 시제품 (nuri_proto.jl, measure.jl)

LoadGearP (부하 의존, 표)와 VarGearP (가변 효율). 내부 미지수 t_B, λ. 모드와 감시 함수는 파일 머리 주석.
기준해 상대 오차 (rtol 1e-6, 1e-8, 1e-10, atol 1e-3 rtol), rtol 1e-10의 Simscape 차이, 사건 수:

| 모델 | DOPRI5 | BDF | NDF | Simscape (D/B/N) | 사건 |
|---|---|---|---|---|---|
| SL1 | 3.96e-07, 2.34e-09, 2.34e-11 | 4.63e-06, 7.81e-08, 1.33e-09 | 3.12e-06, 7.39e-08, 1.25e-09 | 5.43e-10, 1.59e-09, 1.39e-09 | 7 |
| SL2 | 3.62e-08, 1.48e-09, 5.80e-11 | 3.56e-06, 7.58e-08, 1.57e-09 | 2.02e-06, 5.63e-08, 1.47e-09 | 4.84e-10, 1.84e-09, 1.74e-09 | 5 |
| ST1 | 1.53e-07, 3.57e-09, 2.42e-11 | 7.05e-06, 9.22e-08, 1.41e-09 | 5.27e-06, 9.49e-08, 1.44e-09 | 1.21e-09, 1.69e-09, 1.43e-09 | 17 |
| HL1 | 1.24e-08, 5.01e-09, 1.85e-11 | 7.65e-06, 1.24e-07, 3.22e-09 | 5.73e-06, 1.25e-07, 3.23e-09 | 6.27e-10, 3.21e-09, 3.22e-09 | 0 |
| HT1 | 2.57e-07, 1.82e-08, 8.84e-11 | 8.92e-06, 1.01e-07, 2.29e-09 | 4.09e-06, 8.48e-08, 1.87e-09 | 5.39e-10, 2.16e-09, 1.74e-09 | 7 |
| VE1 | 1.69e-05, 2.09e-08, 1.96e-11 | 3.50e-06, 5.39e-08, 1.25e-09 | 2.56e-06, 6.71e-08, 1.28e-09 | 5.56e-10, 1.15e-09, 1.18e-09 | 5 |
| VE2 | 3.25e-05, 1.52e-07, 9.72e-10 | 3.15e-06, 1.03e-07, 1.56e-09 | 3.33e-06, 6.97e-08, 2.71e-09 | 9.44e-10, 1.55e-09, 2.74e-09 | 2 |

- 세 방법의 사건 수가 기준해와 같다. SL2 (두 꺾임면 위에서 시작)는 Nuri의 시작 탐침 (`start_mode!`의 probe)으로 모드가 정해진다.
- 열 질량을 기어 바로 뒤에 더하도록 순서를 바꾼 뒤 다시 쟀다 (패키지 `ThermalGear`와 같은 순서). ST1, HT1은 같고 VE2 NDF만 반올림 수준으로 바뀌었다 (위 표는 바꾼 뒤 값).
- 희소·조밀 (DOPRI5 rtol 1e-10): 7개 모델 모두 차이 0, 사건 수 같음 (`sparse.jl`).
- 정적 기대값 (`static.jl`): 시제품 회로망과 BigFloat 직접 풀이 차이 최대 1.1e-16.
- 모드 1에서 clamp(E)를 쓰면 VE1 DOPRI5 rtol 1e-10 오차가 2.0e-11 → 9.8e-10으로 나빠진다. 모드 안에서는 E를 그대로 쓴다.
- 시작 풀이 한계: E 0.15 (051 Simple Gear η 0.15와 같은 식), ω_B 2, u 1에서 0부터 시작하는 회로망 Newton이 수렴하지 않는다. t_B c(x)가 단조가 아니다. η 0.3이면 수렴한다.

## 6. 속도 시험 (1회차, alternating_timing.jl gears_load)

21개 쌍 모두 합격, 점 최대 0.44 (VE2 dopri5). 느슨한 허용치에서 BDF·NDF 몇 점이 "inconsistent dependent states"로 멈췄다:
SL1 BDF 3.2e-5, NDF 1e-4, 3.2e-5; ST1 BDF·NDF 1e-4; VE2 NDF 1e-4. rtol 3.2e-15 점은 모두 "BDF step size too small".
- 원인 (dbg 스크립트로 확인): 속도 0에서 다시 시작한 걸음에서 상태가 차분 하한 (atol/rtol)보다 작다. 차분 Jacobian에 반올림 잡음이 들어가 종속 상태가 제약에서 벗어난다 (SL1: x_F = −1.82e-9, x_B ≈ 0. 기록값은 대수 풀이로 맞춘 마디 속도라 어긋남이 보이지 않는다). 어긋남은 한 번 생기고 그대로 남는다.
- 사분면 모드 때문에 사건마다 모드를 다시 준비하고 일관성 검사 (1e-9 · max(1, scale))가 돈다. 속도 0 사건에서는 scale이 0에 가까워 절대 1e-9 문턱이 된다.
- 병합된 051 CD1도 BDF·NDF rtol 1e-4에서 상태가 1e-8 벗어난다 (모드가 없어 검사가 돌지 않음). 기존 결함이다.
