# 051c 준비 기록: 표·열 마찰 모델

## Simscape 소스 (R2026a, 읽을 수 있음)

- `sdl/+brakes/+rotational/rotational_friction.ssc`, `+translational/translational_friction.ssc`,
  `+clutches/disk_friction_clutch.ssc`, `cone_clutch.ssc`, `synchronizer.ssc`, `double_sided_synchronizer.ssc`,
  `+gears/differential_limited_slip.ssc`는 평문이다.
- 암호화: `fundamental_clutch.sscp` (열 질량과 열 흐름), `rot_damper_th.sscp`, `trans_damper_th.sscp`,
  `dog_clutch.sscp`, `translational_detent.sscp`.

### 마찰 모델 (`friction_model_TLU_thermal`: fixed 1, velocity 2, temperature 3, velocity_temperature 4)

- μ_k: fixed `mu_coulomb`, velocity `tablelookup(mu_w_vector, mu_coulomb_vector, velocity)`,
  temperature `tablelookup(temperature_TLU, mu_coulomb_temp_vector, H.T)`,
  velocity_temperature `tablelookup(temperature_TLU, mu_w_vector, mu_coulomb_matrix, H.T, velocity)`.
- μ_s: fixed·velocity는 `mu_static`, 온도 모델 둘은 `tablelookup(temperature_TLU, mu_static_vector, H.T)`.
- velocity = |ω_B − ω_F| (mu_w_vector(1) ≥ 0), 그 밖은 ω_F − ω_B (부호 있음).
- 토크 한계: tK = (N − N_min)⁺ r μ_k, tP = (N − N_min)⁺ r μ_s, tM = −tP. 감싸개는 032와 같다.
- 열 모델 (3, 4)만 열 포트 H가 있다. 점성 감쇠기도 열 감쇠기로 바뀐다.
- 검사: μ_k > 0 (표 모든 값), μ_s > μ_k (velocity: mu_static > 모든 값, temperature: 원소별,
  velocity_temperature: mu_static_vector > 행렬 첫 행), 축 순오름차순, 길이 ≥ 2 (linear) 또는 ≥ 3 (smooth).
- Cone Clutch: 안쪽 rotational_friction에 같은 매개변수를 넘긴다 (점성 0). conserving 연결이고 열 모델이면
  연결 소산 b_l v_S² + (멈춤 접촉 중) c v_S²도 H로 간다.
- Limited-Slip Differential: Differential + rotational_friction (S1 = B, S2 = F, N = preload nS, N_min = 0,
  점성 0, 반지름 r_eff). 차동 손실 none·efficiency → 클러치 velocity, temperature → velocity_temperature.
  열 질량은 차동과 클러치가 반씩 (thermal_mass/2, 같은 H에 이어져 합은 thermal_mass [J/K]).
  Loaded-Contact의 thermal_mass 단위는 kJ/K다.
- Synchronizer·Double-Sided: 원뿔 클러치에 마찰 모델을 넘긴다. 열 모델이면 도그 클러치 (최대 토크의 온도 표,
  암호화)와 디텐트 (열 포트, 암호화)도 열 부품이 되고 열 질량을 3등분한다.

## 검은 상자 시험 (friction_probe.m, data/)

B를 땅에 묶고 F를 속도 원천으로 돌린다. N = 100 N, N_min = 1 N, r = 0.13 m (μ = |τ| / (99 · 0.13)).

| 시험 | 내용 | 결과 |
|---|---|---|
| V1~V4 (p, n) | 속도 표 [0 100 400 1000] → [.3 .22 .2 .19], 보간 linear/smooth × 외삽 linear/nearest, 정·역 회전 | friction_table.jl과 최대 5e-16 |
| V5 (p, n) | 부호 있는 표 [−500 0 300 500] (첫 값 < 0) | 부호 있는 속도 ω_F − ω_B로 1.5e-15. 절댓값이면 0.15 |
| T1 | temperature 모델, C = 50 J/K, 점성 0.1, ω = 10 | C dT/dt = |τ ω| (마찰 + 점성 일률) 상대 7.5e-6 (중앙 차분 오차), μ(T) 1.2e-15 |
| VT1~VT4 | 4×4 속도·온도 표, T 270 → 327 K (양쪽 외삽), ω 0.5 → 1500 | friction_table.jl과 최대 4.3e-13 (기록 온도 보간 오차) |

규칙 (friction_table.jl 머리 주석에 자세히):

- 1차원 linear 외삽은 끝 구간 직선, smooth 외삽은 끝 makima 기울기 직선, nearest는 끝 값.
- 2차원 smooth는 MATLAB `griddedInterpolant(..., 'makima')`와 같다 (2.5e-14). 한 칸 안은 쌍삼차 에르미트 (잔차 3e-16).
  격자점 f_x, f_y는 1차원 makima, f_xy는 Akima (1974) 가중 평균 (16개 격자점 상대 2.6e-7 = 출력 자릿수).
  차례대로 보간 (속도 먼저, 온도 먼저), ppform 계수 보간, 단순 교차 미분은 모두 1e-4 수준으로 틀렸다.

### 추가 확인

| 시험 | 내용 | 결과 |
|---|---|---|
| flat_1~3 | 2차원 smooth에서 격자선이 평평한 표 (makima 가중치 합 0) | 그 격자점의 f_xy = 0이면 MATLAB과 4.2e-15. 가중치를 같게 두면 1.3e-3 |
| lsd_axis_probe.m | LSD 안쪽 클러치의 온도 축 | LSD `temperature_TLU`를 바꿔도 토크가 같다. 클러치 축은 기본값 [280 300 320] K에 고정 |

## 범위 결정 (2026-12-13)

사용자 결정 "기본적 형태에 대해서 완성하는 쪽": 051c는 Limited-Slip Differential만 한다 (기본 클러치가 속도 표 마찰).
다른 블록의 표·열 마찰, 동기화기 열, Dog Clutch·Detent 열 포트, 고장 (예전 053)은 ROADMAP 옵션 목록이다.
이 폴더의 규칙 (friction_table.jl)은 옵션 작업에서 그대로 쓴다.
