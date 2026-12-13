# 051b Simple Gear 백래시: 조사 기록 (2026-12-13)

MATLAB 스크립트는 MATLAB에서 `backlash_equiv(<data 폴더>)`처럼 부른다 (이 폴더를 path에 넣는다). 결과 CSV는 `data/`에 있다.
Simple Gear 소스는 암호화 (`simple_gear.sscp`)라서 검은 상자 시험으로 법칙을 정한다.

## 1. 매개변수 (R2026a, `enable_backlash = true`)

| 이름 | 뜻 (메시지 카탈로그) | 기본값 | 보이는 조건 |
|---|---|---|---|
| `hardstop_model` | Hard stop model | smooth | 늘 |
| `backlash_distance` | Linear backlash | 1e-3 mm | 늘 |
| `r_base` | Base (B) gear radius | 0.1 m | 늘 |
| `transition` | Transition region | 1e-4 mm | smooth |
| `backlash_stiffness`, `backlash_damping` | Linear stiffness, damping | 1e6 N/m, 1e3 N·s/m | smooth, fullundamped, fulldamped |
| `coeff_rest`, `v_tol`, `f_tol` | 반발 계수, 정지 접촉 속도 문턱, 정지 접촉 해제 힘 문턱 | 0.7, 1e-3 m/s, 1e-3 N | modechart |
| `tau` | Hard stop thermal time constant | 0.1 s | modechart |
| `x_backlash`, `f_hardstop`, `v_backlash` | 상태 초기값 (위치 mm, 힘 N, 속도 m/s) | 0 | 늘 |

Hard stop 모델 이름은 Foundation Hard Stop과 같다 (`simscape.enum.hardstop.smooth | fullundamped | fulldamped | modechart`).
`enable_backlash`의 값은 `'true'`/`'false'`다 (`'on'`은 무시되고 경고만 난다).

## 2. 법칙: B 쪽 반지름 r_base의 직선 Hard Stop (`backlash_equiv.m`)

등가 모델: J_B → 바퀴 (r_base) → Foundation Translational Hard Stop (경계 ±d/2) → 바퀴 (r_base) → 백래시 없는 Simple Gear → J_F.

| 경우 (rtol 1e-10, 최대 걸음 1e-4) | max \|Δω_B\| | max \|Δω_F\| | 비고 |
|---|---|---|---|
| smooth, 손실 없음 | 3.0e-6 | 3.0e-6 | 충돌 순간의 보간 차이 (시간 대부분 1e-8) |
| fullundamped, 손실 없음 | 9.0e-6 | 9.0e-6 | 같음 |
| fulldamped, 손실 없음 | 1.7e-9 | 1.7e-9 | |
| modechart, 손실 없음 | 1.4e-7 | 7.0e-8 | |
| modechart, 일정 효율 | 6.7e-7 | 1.4e-7 | |
| smooth / full, 일정 효율 | 1.6e-4 / 1e-5 | 2.3e-4 / 1e-5 | 법칙 차이: 3절 |
| B 대신 F 쪽에 Hard Stop (반지름 2 r_base) | — | 7e-2 ~ 1e-1 (손실 있음) | F 쪽이 아니다 |

- 경계는 x ∈ [−d/2, d/2]다 (modechart에서 x 범위가 정확히 ±0.5 mm).
- x의 미분: dx/dt = r_base (ω_B − s g ω_F) (s = −1 opposite, g = 2). 잔차 2.3e-4 (차분 기울기의 오차).
- 힘 부호: x > d/2에서 f > 0. B 축 토크 t_B = r_base f (일정 효율에서 4.4e-16).

## 3. 손실 식의 속도: B 축 속도 (백래시 바깥)

일정 효율 `t_F / t_B = g c(4 t_B ω / p_th)`를 기록 (tB, tF, B.w, F.w)에 맞추었다 (p_th = 1 W, smooth):

| ω 후보 | 잔차 max |
|---|---|
| B 축 속도 ω_B (백래시 바깥) | 4.6e-10 |
| 맞물림 속도 s g ω_F (백래시 안) | 0.41 |

그래서 등가 모델 (기어가 맞물림 속도를 봄)이 p_th가 클수록 더 벌어진다 (p_th 1 W에서 1.9e-2).
점성 마찰 μ_B도 B 축 속도를 쓴다 (`damperB.w = ω_B`, 1e-13; `damperB.t = μ_B ω_B`, 1e-15). 손실 식 잔차 4.4e-11 (`visc_smooth`).

## 4. 부하 의존 효율 (`loadDependent`)과 백래시 (`backlash_probe2.m`의 `ld_modechart`)

- 등가 모델과 0.3 rad/s까지 다르다 (첫 충돌부터).
- 기록으로 정한 법칙:
  - B 축 토크 = r_base f + s τ_i tanh(4 ω_F / ω_th). 무부하 토크는 백래시를 거치지 않고 B 축에 바로 걸린다 (B 운동 방정식 잔차 2.6e-4, 차분 기울기 오차; r f만 쓰면 0.1).
  - 무부하 토크의 속도는 ω_F다 (잔차 1.1e-15; ω_B/(s g)는 0.1).
  - Hard Stop 힘은 효율 부분만 나른다: r_base f = c λ (사분면 c는 051a와 같음). t_F = g λ, F 운동 방정식 J_F ω̇_F = −t_F − D ω_F (잔차 2e-4).
  - 자유 구간 (f = 0)에서 t_F = 0 (5e-10). F는 무부하 토크를 받지 않는다.
- 051a 잔차 `t_B − c λ − s τ_i th`에서 t_B를 B 축 토크로 읽으면 그대로 맞는다 (잔차 2.1e-10).
- smooth + loadDependent, smooth + temperatureLoad: Simscape가 "연속 영교차 1000번"으로 멈춘다 (1.009 s, 0.968 s). Simscape 비교 모델에서 이 조합은 뺀다.

## 5. 충돌 순간 (modechart)

충돌마다 충격량 비 P_F/P_B를 쟀다 (P_B = −J_B Δω_B, P_F = J_F Δω_F). 모든 충돌은 ω_F < 0 (또는 첫 충돌 ω_F = 0)이고 두 벽 (x 부호 ±)이 모두 있다.

| 경우 | 벽 + | 벽 − | 첫 충돌 (ω_F = 0) |
|---|---|---|---|
| 손실 없음 (`x0_modechart`) | −2.000000 (31번) | −2.000000 (27번) | −2.0 |
| loadDependent (`ld_modechart`) | −2.380952 = −g/η_i (29번) | −2.380952, −1.652893 = −g η_o (30번) | −2.0 (tanh = 0) |
| temperature η 0.9 (`temp_modechart_tau01`) | −2.011111, −2.2223 | −2.011111, −1.79904 | −2.011111 |

- 충격량은 손실 계수 c를 거친다. 비는 연속 접촉의 g c (일정·온도 효율) 또는 g/c (부하 의존)와 같은 꼴이다.
- −2.011111 = −g (η + 1/η)/2 = −g c(x = 0)다. 자유 구간에서 t_B = 0이라 x = 4 t_B ω_B/p_th = 0이다. 충돌 직전 상태로 c를 계산한다는 가설과 맞는다. −2.2223, −1.799는 접촉 중의 재충돌 (t_B ≠ 0)로 본다.
- loadDependent의 토크 부호는 자유 구간에서 λ = 0이라 정해지지 않는다. 충돌 순서 (`ld_modechart`, 60번)를 보면 비는 벽과도, 동력 방향과도 맞지 않는다.
  거의 모두 −g/η_i이고, 두 번 (0.9628 s, 1.9604 s, 벽 −)만 −g η_o다. 자유 구간의 기록 t_F에 −6.9e-18 같은 반올림 값이 있다.
  결론: Simscape는 충돌 직전 λ (= 0 ± 반올림)의 부호로 분기를 고른다. 이것은 Simscape의 결함이다 (049의 미끄럼 부호와 같은 종류).
  결정: loadDependent + modechart는 Simscape와 비교하지 않고 독립 기준해로만 검증한다. Nuri는 충격량의 방향 (벽)으로 토크 부호를 정한다.
- 상대 속도 반발: v⁺ = −e v⁻ (e = 0.7, 모든 충돌).

## 6. tau: 충돌 손실의 열 시간 상수 (`tau_probe.m`)

- tau는 modechart와 열 모델 (temperature, temperatureLoad)을 함께 쓸 때만 결과를 바꾼다. 열 모델이 없으면 tau 0.001, 0.1, 10에서 ω가 12자리까지 같다.
- 법칙: 충돌 i에서 Hard Stop이 흩뜨린 에너지 E_i가 저장소에 들어가고, 열 흐름 Q = E_저장/τ로 열 질량에 간다.
  C (T − T₀) = Σ E_i (1 − exp(−(t − t_i)/τ)). τ = 1 s에서 1 s 뒤 0.6315 = 1 − e⁻¹ (효율 1, 잔차 6.9e-9 J).
- E_i는 운동 에너지 감소가 아니라 Hard Stop 자리의 소산이다: E_i = ½ m_eff (1 − e²) v⁻², 1/m_eff = r²/J_B + c (g r)²/J_F (c는 충격량 비의 손실 계수).
  완전 비탄성 한 번 충돌 (e = 0, τ = 0.01 s, ω_B 10 rad/s, v⁻ = 1 m/s)로 확인했다:

| η | 운동 에너지 감소 [J] | 열 C ΔT [J] | ½ m_eff v² (c = (η + 1/η)/2) [J] |
|---|---|---|---|
| 1 | 0.166667 | 0.166667 | 0.166667 |
| 0.9 | 0.165436 | 0.166052 | 0.166052 |
| 0.7 | 0.152827 | 0.159817 | 0.159817 |

  일반 회로망에서는 E_i = P (v⁻ + v⁺)/2 = P (1 − e) v⁻/2 (P는 Hard Stop의 충격량, v는 Hard Stop 자리의 상대 속도)로 쓴다. 효율이 1보다 작으면 충격량 전달이 운동 에너지를 만들 수 있다 (c(0) > 1). 이것은 Simscape의 동작이며 그대로 따른다.
- 연속 손실은 바로 열이 된다: fulldamped + temperature에서 C ΔT = ∫ (t_B ω_B + t_F ω_F) dt (맞물림 손실 + Hard Stop 감쇠, 2.0438e-2 대 2.0438e-2).

## 6a. 방향과 기어비 (`data/same3`, `same`, 기어비 3)

- 등가 모델 (손실 없음): fulldamped 3.8e-10, modechart 3.7e-8. dx/dt = r_base (ω_B − s g ω_F) (잔차 2.4e-4, 차분 오차; 부호를 바꾸면 5.3).
- 일정 효율: t_F = −s g c(4 t_B ω_B/p_th) t_B (4.9e-11). 점성: damperB의 속도 = ω_B (1e-13).
- loadDependent: B 축 무부하 토크 s τ_i tanh(4 ω_F/ω_th) (1.1e-15), λ = −t_F/(s g), 051a 잔차 8.6e-16.

## 7. 초기 조건

- `x_backlash` 초기값 (0.3 mm, 우선순위 High)이 그대로 쓰인다. f(0) = 0.

## 8. Limited-Slip Differential (소스 공개) — 051c로 나눔

- `differential_limited_slip.ssc` = Differential (열 질량 m/2) + `rotational_friction` (S1 = B, S2 = F, N = preload · nS, 기하 = 유효 반지름, force_min = 0, μ_visc = 0).
- 클러치 마찰 모델 = 2 ceil(fm/2): 기어 손실 없음·일정 효율 → "속도 표 운동 마찰 계수" (기본 μ_w [0 100 1000] rad/s, μ_k [0.3 0.22 0.19]), 온도 → "속도·온도 표".
- Nuri의 마찰 클러치 (032~042)는 "고정 운동 마찰 계수"만 있고 열 포트가 없다. 표 마찰 모델 (속도, 온도, 속도·온도; 보간 linear/smooth, 외삽 linear/nearest)은 6개 블록이 같이 쓴다:
  Loaded-Contact Rotational·Translational Friction, Cone Clutch, Disc Friction Clutch, Synchronizer, Double-Sided Synchronizer.
- 결정: 051b는 백래시만 한다. 표·열 마찰 모델과 Limited-Slip은 051c로 한다 (LSD 기본값부터 속도 표가 필요하다).

## 9. 충돌 열의 기어 몫 (`heat_probe.m`)

F 쪽이 움직이는 한 번 충돌 (J_B 0.01 ω 10, J_F 0.02 ω wF0, 기어비 2, 외부 토크 없음, 효율 표 일정)로 쟀다.

| 경우 | C ΔT [J] | P (v⁻ + v⁺)/2 [J] | 차이 [J] | P r s g (1 − κ) ω_F⁻ [J] |
|---|---|---|---|---|
| ω_F0 = 0, e 0.5, η 0.9 | 0.12453875 | 0.12453875 | 0 | 0 |
| ω_F0 = 3, e 0.5, η 0.9 | 0.32147602 | 0.31881919 | 2.6568e-3 | 2.657e-3 |
| ω_F0 = 3, same, η 0.9 | 0.01926199 | 0.01992620 | −6.642e-4 | −6.642e-4 |
| ω_F0 = 0, 5번 충돌 합 | 0.16708087 | 0.16588950 | 1.1914e-3 | 1.1914e-3 |

- 충돌 열 = Hard Stop 자리 소산 P (v⁻ + v⁺)/2 (저장소 → Q = E/τ) + 기어 충격 손실 P r s g (1 − κ) ω_F⁻ (바로 열 질량).
- 기어 몫은 저장소를 거치지 않는다: τ = 1 s, 충돌 뒤 1.19 ms에서 C ΔT = 3.0352e-3 J (바로 들어간다는 예측 3.0354e-3, 저장소 예측 3.8e-4).
- ω_F⁻는 충돌 직전 F 속도다 (평균 속도가 아니다). 그래서 효율 < 1이면 운동 에너지 감소와 열이 조금 다르다. Simscape의 정의로 보고 따른다.
- 아래 벽 (P < 0), 온도 의존 효율 표에서도 같다 (예측 대 측정 3.02889039e-3 대 3.02889050e-3).

## 10. Simscape 결함: 붙음 뒤 첫 충돌의 열 (`hidden_probe.m`)

BL5 (온도 효율 + modechart + 열)에서 붙음 → 떨어짐 뒤 첫 튐 충돌마다 열에 큰 음수가 τ로 들어간다.

- 원인: Foundation Hard Stop 소스 (`foundation/+translational/+elements/hardstop.ssc`, modechart)의 에너지 계산이다.
  FREE entry에서 `energy += 0.5 (mom − mom_previous)(v_rel + v_rel_previous)`이고, IMPACT에서 `mom = −integ(f)`다.
  `mom_previous`는 FREE entry에서만 갱신된다. CONTACT와 RELEASE는 `mom = mom_previous`로 묶는다.
  그래서 다음 IMPACT의 `mom − mom_previous`에 붙음 중 접촉력의 적분 ∫f dt가 섞인다. Simple Gear (보호 파일)도 같은 식으로 보인다.
- 예측 X = ½ (∫_붙음 f dt)(v⁻ + v⁺) [J] 대 측정 (BL5, 1e-10):

| 붙음 구간 [s] | ∫f dt [N s] | X 예측 [J] | X 측정 [J] |
|---|---|---|---|
| 0.1302 – 1.1542 | 20.19607 | −0.26214 | −0.26219 |
| 1.2505 – 2.2412 | −19.76823 | −0.25086 | −0.25201 |
| 2.3395 – 3.2463 | 15.66209 | −0.19617 | −0.19793 |

- X는 τ (0.2 → 0.05), 열 질량 (2 → 4), 효율 (1, 0.9 일정), 점성 (0)에 관계없이 남는다.
- 붙음 중 상대 속도가 0이라 접촉력은 일을 하지 않는다. 그래서 이것은 결함이다 (열이 음수로 들어간다).
- 결정: BL5 (와 modechart + 열 모델 전체)는 물리 기준해로 판정한다. 기준해의 결함 재현판 (`simscape_defect = true`: 충돌 에너지 (P + F_I)(v⁻ + v⁺)/2, 붙음 진입·떨어짐 충격량은 F_I에만 더함)은 Simscape와 ω 1.0e-9, T 1.6e-8 K로 맞는다. 그래서 진단과 나머지 법칙을 함께 확인한다.
- 물리판의 규칙: 튐 충돌과 붙음 진입은 P (v⁻ + v⁺)/2를 저장소에 더한다. 떨어짐 (∓v_tol을 주는 인위적 충격량)은 열이 없다. 기어 몫은 모든 충격량에 바로 더한다.

## 11. 부하 의존 사분면의 부호 감시는 B 축 속도

- 효율 식 c의 tanh(4 ω/ω_th) 안은 ω_F다 (ω_B/(s g)로 바꾸면 BL6 1.3e-4로 나빠진다).
- 사분면을 바꾸는 부호 sw는 B 축 속도 ω_B/(s g)의 부호다. ω_F 부호로 하면 붙음 중 ω_F = 0을 지날 때 BL6 8e-6 rad/s, BL9 1.2e-4 차이가 생긴다. B 축 부호로 하면 BL6 4.2e-10, BL9 1.5e-10이다.
- 백래시가 없으면 ω_B = s g ω_F라 051a와 같다. Simscape 세 풀이기 (ode15s 1e-11, ode23t, ode15s 1e-8)는 1.38 s 값이 1e-8까지 같아 풀이기 오차가 아니다.

## 12. 떨어짐 충격량의 선형화

- 붙음 → 떨어짐에서 상대 속도를 ∓v_tol로 만드는 충격량의 비 κ = dλ/dt_B는 떨어지기 직전 상태 (f = ∓f_tol)에서 계산한다.
- BL4 1.1116 s: 측정 κ = 1.02588, c(x) + x c'(x) (x = 4 r f ω_B/p_th, f = −1e-3 N) = 1.02589, c(0) = 1.025. c(0)을 쓰면 ω 4e-6 차이, 고치면 1e-9.
- 자유 상태에서 오는 튐 충돌과 붙음 진입은 f = 0이라 κ = c(0)이다.

## 13. 기준해 (`reference.jl`)와 Simscape (`benchmarks/matlab/simscape_gears_backlash.m`) 비교

- 감시 함수 부호는 1e-4 s마다 본다. 기록 간격 (0.02 s) 끝에서만 보면 경계를 두 번 지나는 짧은 이탈 (BL2 0.215 s, 1 ms 미만)을 놓친다.
- smooth 전이 다항식은 [0, 1]로 자른다 (고정 모드로 경계 너머를 적분할 때 뒤집히지 않게).
- Hard Stop 열은 Foundation `hardstop.ssc`의 powerExternalThermal과 같다 (15절).
- Simscape 설정: 커밋된 빌더 그대로 (ode15s, RelTol 1e-10, AbsTol 1e-12, 최대 걸음 없음). 기준해: rtol 1e-12, atol 1e-14.
- 상대 오차 max|Δω|/max|ω|, 온도는 max|ΔT| [K]:

| 모델 | 손실 | Hard Stop | ω_B | ω_F | T [K] | 판정 |
|---|---|---|---|---|---|---|
| BL1 | 일정 | smooth | 2.0e-9 | 1.8e-9 | | Simscape |
| BL2 | 없음 | fulldamped | 1.8e-9 | 2.6e-9 | | Simscape |
| BL3 | 온도 | fullundamped | 8.3e-9 | 7.8e-9 | 1.6e-9 | Simscape |
| BL4 | 일정 | modechart | 1.3e-8 | 1.1e-8 | | Simscape |
| BL5 | 온도 | modechart, τ | 2.6e-4 | 2.6e-4 | 0.25 | 기준해 (10절). 결함 재현판 1.0e-9, 1.6e-8 K |
| BL6 | 부하 의존 | fulldamped | 8.2e-10 | 2.1e-9 | | Simscape |
| BL7 | 부하 의존 | smooth | 5.7e-9 | 5.3e-9 | | Simscape |
| BL8 | 부하 의존 | modechart | 9.7e-3 | 9.7e-3 | | 기준해 (14절). 재생판 3.4e-9 |
| BL9 | 온도·부하 | fulldamped | 2.0e-9 | 2.0e-9 | 2.4e-9 | Simscape |
| BL10 | 온도 | smooth | 5.0e-9 | 4.6e-9 | 3.6e-8 | Simscape |

- 기준해 자체 수렴: rtol 1e-10 대 1e-12 최대 3.7e-11, 감시 간격 2.5e-5 대 1e-4 최대 6.5e-13 (10개 모델).
- v_tol 여유 min | |v⁻|/v_tol − 1 |: BL4 0.071, BL5 0.068, BL8 0.130 (e 0.6이면 0.033이라 0.55로 바꿨다).
- BL7 (smooth + loadDependent)은 4절의 "연속 영교차 1000번" 조합인데 이 모델에서는 Simscape가 끝까지 풀었다. 그래도 같은 위험이 있으니 Nuri는 f = 0 동안 토크 부호 감시를 끈다 (049와 같음).
- 시험하지 않은 조합: temperatureLoad + modechart. 구성 요소는 BL8 (사분면 충돌), BL5 (충돌 열), BL9 (표)가 따로 덮는다.

## 14. BL8: 부하 의존 + modechart의 충격량 비

- Simscape 기록 (e 0.55): 튐 충돌 29번의 κ = 0.850575 = 2 − 1/η_i 전부. 사분면 식에서 a = sw tanh = −1 (속도 부호와 tanh 부호가 반대)인 비물리 분기다. 5절의 결함 (λ = 0 ± 반올림)과 같은 뿌리다.
- 붙음 해제 3번의 κ = 1.149425 = 1/η_i. 해제 직전 붙음 상태 (f = ∓f_tol)의 실제 사분면과 맞는다. 그래서 해제는 12절 규칙 (직전 상태에서 선형화)을 그대로 따른다.
  기준해가 해제에도 충격량 방향 규칙을 쓰면 η_o (0.8647)가 되어 틀린다 (고쳤다).
- 재생판: 튐 충돌·붙음 진입의 κ만 Simscape 기록에서 순서대로 가져오면 Simscape와 3.4e-9로 맞는다. 그래서 분기 선택 말고는 기준해가 확인됐다.
- Nuri와 판정 기준해: 자유 상태에서 오는 충격량은 충격량 방향으로 토크 부호를 정한다 (st = sign(−s · 벽), sw = sign(ω_B/(s g))).

## 15. Hard Stop 열의 정의 (Foundation `hardstop.ssc`)

- smooth: 전이 구간 powerExternalThermal = (f + blend k gap) v_rel, 그 뒤 (f + k gap) v_rel. f = blend · force · (force ≥ 0).
  열로 쓰면: 힘이 미는 모드 c_eff v² (c_eff = blend c 또는 c), 힘이 0으로 잘린 모드 −F_spring v (탄성 에너지가 열로 나간다).
  잘린 모드의 열을 0으로 두면 BL10 온도가 6.8e-6 K 틀리고, 넣으면 3.6e-8 K다.
- fullundamped: 다가갈 때만 c v² (−damping v_rel² le(v_rel, 0)). fulldamped: c v².
- modechart: 충돌 에너지만 (10절).

## 16. "Simscape를 따름"과 "결함" 구분 규칙

| 규칙 | 뜻 | 예 |
|---|---|---|
| Simscape를 따른다 | 물리 법칙과 모순되지 않는 모델 선택 (근사, 선형화 위치, 수치 정의) | 충격 열의 ω_F⁻ (9절), 해제 선형화 (12절), 잘린 모드 열 (15절), 사분면 부호 B 축 (11절) |
| 결함으로 본다 | 일을 하지 않는 힘이 열이 되거나, 반올림 잡음이 분기를 고르는 것 | 붙음 접촉력 적분 열 (10절), λ = 0 ± 반올림 분기 (5, 14절) |
| 결함 모델의 판정 | 독립 기준해 (물리판). 결함 재현판 또는 재생판이 Simscape와 1e-8 수준으로 맞아야 진단을 인정한다 | BL5d 1.0e-9, BL8r 3.4e-9 |
