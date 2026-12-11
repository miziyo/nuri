# 051 기어 손실 블록: Simscape 시험 기록

시험 스크립트: `gear_probe.m` (포트마다 원천 → 센서 → 포트, ode15s RelTol 1e-10, 2 s). 분석: `fit_all.py` (두 포트), `fit_three.py` (세 포트), `fit_directional.py`. 자료: `data/probe_<이름>.csv` (열: t, 포트마다 (속도, 센서 값), 열 모델이면 끝에 T [K]).
부품으로 들어가는 토크·힘은 센서 값의 반대 부호다 (t = −센서). 050과 같다.

## 1. 소스

- 공개 (`.ssc`): `differential.ssc`, `differential_limited_slip.ssc`, `planet_planet.ssc`, `+brakes/+rotational/rotational_friction.ssc`.
- 암호화 (`.sscp`): Simple Gear, Rack & Pinion, Worm Gear, Leadscrew, Cycloidal Drive, Harmonic Drive, Sun-Planet Bevel, Sun-Planet Worm Gear, Simple Gear with Variable Efficiency. 법칙은 시험으로 정했다.
- MathWorks 문서에는 손실 식이 없다 ("hyperbolic tangent"라는 말만 있다).

## 2. 통합 손실 식 (모든 시험에서 확인)

손실 포트 L의 토크 t_L, 그 포트의 속도 ω_L (세 포트 부품은 아래 표의 속도), 이상 토크 t_L,ideal (다른 포트에서 동력 보존으로 옮긴 값):

    t_L c(x) = t_L,ideal,   x = 4 t_L ω_L / p_th
    c(x) = (η_d + 1/η_r)/2 + (η_d − 1/η_r)/2 tanh x

- η_d: L이 구동할 때 (x > 0, L로 동력이 들어감)의 효율. η_r: 다른 포트가 구동할 때의 효율.
- x → +∞: t_L = t_ideal/η_d. x → −∞: t_L = η_r t_ideal.
- η_d = η_r = η이면 050의 Trq 식과 같다: t_L − Trq(t_L, ω_L) = t_ideal.
- 효율이 음수여도 식은 그대로다 (WG6: η_GW = −0.3, 잔차 2.6e-15). 자기 잠김.
- 온도 의존: η는 표의 선형 보간 (밖은 끝값), 같은 식 (SGT 1.7e-11, CDT 1.9e-11).

| 블록 | 포트 (Simulink 순서) | 운동학 | 손실 포트 L, ω_L | η_d / η_r | 점성 | 시험 잔차 |
|---|---|---|---|---|---|---|
| Simple Gear | L1 B, R1 F | ω_B = s g ω_F (s = −1 opposite) | B, ω_B | η / η | μ_B ω_B, μ_F ω_F (접지) | SG1 9.7e-12, SG2 6.4e-13 |
| Rack & Pinion | L1 P, R1 R | v_R = r ω_P | P, ω_P | η / η | μ_P ω_P, μ_R v_R | RP1 1.9e-11 |
| Worm Gear | L1 W, R1 G | ω_W = ±R ω_G (+ 오른나사) | G, ω_G | η_GW / η_WG | μ_W ω_W, μ_G ω_G | WG1 7.8e-15, WG2 8.7e-15 |
| Leadscrew | L1 S, R1 N (직선) | ω_S = ±(2π/L) v_N (+ 오른나사) | N, v_N | η_NS / η_SN | μ_S ω_S | LS1 4.5e-13, LS2 2.7e-13 |
| Cycloidal (링 고정) | L1 B, R1 F | ω_F = −r ω_B, r = (n_R − n_C)/n_C | B, ω_B | **eff_FB / eff_BF** | 없음 | CD1 8.1e-12 |
| Cycloidal (링 회전) | L1 B, L2 R, R1 F | ω_F = −r ω_B + (1 + r) ω_R | B, **ω_B (절대)** | eff_FB / eff_BF | 없음 | CDR1 1.8e-11 |
| Harmonic (링 고정) | L1 B, R1 F | ω_B = −r ω_F, r = n_E/(n_C − n_E) | B, ω_B | η / η | μ_B, μ_F | HD1 5.6e-13 |
| Harmonic (링 회전) | L1 B, R1 F, R2 C | Planetary Gear (rs = r, 해 B, 링 F, 운반대 C) | Planetary와 같음 | `efficiency_wffr` → [SP, RP] | `mu_visc` 그대로 | 블록 대 블록 1e-14 |
| Sun-Planet Bevel | L1 C, R1 P, R2 S | ω_S = ±g ω_P + ω_C (+ Left) | S, ω_S − ω_C | η / η | μ (ω_S − ω_C), S–C | BV1 1.8e-12, BV2 2.3e-13, BV3 8.2e-12 |
| Sun-Planet Worm | L1 C, R1 W, R2 S | ω_S = ω_W/R + ω_C | S, ω_S − ω_C | η_GW / η_WG | μ_WC ω_W (**접지**), μ_SC (ω_S − ω_C) (S–C) | SW1 8.4e-15, SW2 8.4e-11 |

- 이상 토크: 운동학 ω_k = Σ a_j ω_j에서 동력 보존으로 정한다. 세 포트 부품은 t_C = −t_S (Bevel, Sun-Planet Worm, 점성 포함), 회전 링 Cycloidal은 t_B + t_R + t_F = 0.
- Cycloidal의 효율 이름: 문서는 "base drives follower = eff_BF"라고 쓰지만, 시험에서는 B가 구동할 때 eff_FB를 쓴다 (CD1: B 구동 t_B = t_ideal/0.4, F 구동 0.8 t_ideal, eff_BF 0.8, eff_FB 0.4). 열 표도 같다 (CDT).
- Worm Gear, Sun-Planet Worm, Leadscrew 기하 매개변수: η_WG = (cos α − k tan λ)/(cos α + k/tan λ), η_GW = (cos α − k/tan λ)/(cos α + k tan λ). 음수인 η_GW는 0으로 자른다 (WG5: 식 −0.433, 맞는 값 0, 잔차 8.9e-15). η_WG는 자르지 않는다 (WG7 λ = 87°: −1.32 그대로 6.2e-15). Leadscrew는 α가 나사산 반각, λ가 리드각 (LS2 2.7e-13).
- 효율을 직접 줄 때 (`efficiencies`) 음수 η_GW는 자르지 않는다 (WG6).

## 3. 합성 블록 (소스에서 읽음)

- Differential (`differential.ssc`): 왼쪽 Sun-Planet Bevel (assembly left, ratio 1, 마찰 모델, efficiency(1), 점성 2 μ(1), 열 질량 m/2, pwr_thr(1)), 오른쪽 Sun-Planet Bevel (assembly right, ratio 1, 마찰 없음), base Simple Gear (rotation_direction = −3 + 2 driveshaft_location: left(1) → −1 opposite, right(2) → +1 same, ratio cd_ratio, efficiency(2), 점성 [μ(2) 0], 열 질량 m/2, pwr_thr(2)/cd_ratio). 연결: base B = D, base F = 두 bevel C (= 운반대), 두 bevel P 공유, 왼쪽 S = S1, 오른쪽 S = S2, H 공유. 관성: S1, S2에 J_sun, 운반대에 J_C + m_P r_S², 유성 마디에 J_P.
- Limited-Slip (`differential_limited_slip.ssc`): Differential (열 질량 m/2) + `rotational_friction` (S1 = B, S2 = F, N = preload · nS, 운동 마찰은 속도표). 051a로 미룬다.

## 4. 추가 시험 (2026-12-12)

- Sun-Planet Worm 왼나사 (SW3, R = 3): ω_S = −ω_W/R + ω_C (잔차 2.4e-15), 손실 식은 같다 (S, η_d = η_GW, 8.4e-15). 오른나사의 부호만 바뀐다: ω_S = σ ω_W/R + ω_C.
- Sun-Planet Bevel은 ratio 1과 0.5를 받는다 (BVR1 ω_S = ω_P + ω_C, BVR0.5 ω_S = 0.5 ω_P + ω_C). Differential의 ratio 1 bevel과 같다.
- Harmonic Drive 관성 옵션 시험 (HDI, HDRI, 속도 원천 + 관성)은 MATLAB에서 30분 넘게 끝나지 않았다. 토크 원천 비교 모델 HD3, HD4로 배정을 확인했다 (6절).

## 5. 열 법칙 (16개 비교 모델에서 확인)

- 열 포트 H로 가는 열: Q = (t_L − t_L,ideal) v_rel + Σ 점성 열. v_rel은 손실 식의 속도 (표의 ω_L)다.
- 링 고정 부품과 운반대 기준 부품에서는 Q가 부품으로 들어온 동력 합과 같다.
- 링 회전 Cycloidal에서는 다르다: 동력 합 = (t_B − r t_F)(ω_B − ω_R)이지만 Simscape는 (t_B − r t_F) ω_B를 쓴다. 동력 합으로 열을 계산하면 CD2 끝 온도가 381.0 K, Simscape는 394.4 K (차이 3.5 %). Q 식으로는 상대 차이 2.9e-10.
- 링 회전 Cycloidal + 열 포트의 Simulink 포트 순서는 LConn (B, H, R), RConn (F)다 (열 포트가 끝이 아니다).

## 6. 비교 모델 16개 (benchmarks/matlab/simscape_gears.m, models.jl)

독립 기준해 (reference.jl, DOPRI5 rtol 1e-13, rtol 1e-12 해와 차이 최대 8.0e-13)와 Simscape (ode15s 1e-10)의 열별 최대 상대 차이는 모두 1.6e-9 이하다
(SG1 6.4e-10, RP1 3.3e-10, RP2 1.5e-9, WG1 4.5e-10, WG2 3.6e-10, LS1 1.2e-10, CD1 1.3e-9, CD2 2.9e-10, HD1 3.9e-10, HD2 4.4e-10,
HD3 3.1e-10, HD4 4.2e-10, BV1 6.6e-10, SW1 3.6e-10, DF1 3.7e-10, DF2 1.9e-10).

- HD3, HD4: Harmonic 관성 옵션 배정 확인. B ← wave generator, F ← flexspline, C ← circular spline (링 회전). 속도 원천을 쓴 HDI 시험은 멈췄지만 토크 원천 모델은 1 s 안에 풀린다.
- RP2: Rack & Pinion 이 수 매개변수 + 음의 방향 + 일정 효율. v_R = β r ω_P (β = −1), 같은 손실 식.

### 효율 범위 (Simscape 컴파일 검사, valid051)

- Worm, Sun-Planet Worm: 0 < η_WG ≤ 1, η_GW ≤ η_WG (η_GW = 0, −1, −1.5 허용), ratio ≥ 1, 각도 < 90°, 마찰 계수 > 0.
- Simple Gear, Bevel: 0 < η ≤ 1. Cycloidal: 두 효율 > 0, n_ring > n_cycloid. Harmonic: n_circle > n_ellipse. Leadscrew: lead > 0, 표 효율 > 0.
- 표: 효율 > 0, 온도 엄격히 증가. pwr_thr > 0, mu_visc ≥ 0.

## 7. 남은 일

- 부하 의존 효율 (Simple Gear, Harmonic 링 고정), 온도·부하 2차원 표, Simple Gear with Variable Efficiency, Simple Gear 백래시, Limited-Slip, 고장: 051a 이후.
