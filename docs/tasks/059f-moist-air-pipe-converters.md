# 059f — 습공기 (MA) 관, 병진·회전 기계 변환기

묶음 8 (유체)의 아홉 번째 작업이다. Codex 사용량 한도 (2026-12-19까지) 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
습공기 분야의 남은 블록 셋을 만든다: Pipe (MA), Translational Mechanical Converter (MA), Rotational Mechanical Converter (MA).

## 공통 정리 (`moist_air_elements.jl`, `moist_air_moisture_sources.jl`)

- `moist_air_condensation_rate(air, V, RH_ws, τ, p, T, x_w)`: 체적실 응결 ṁ_cond를 체적 V의 함수로 뗀다 (체적실, 관, 변환기가 함께 쓴다).
- `moist_air_volume_rates(air, V, p, T, x_w, ṁ_tot, Φ_tot, ṁ_w,tot; volume_rate_m3_s)`: 응결을 뺀 합으로 (ṗ, Ṫ, ẋ_w)를 푼다.
  체적 변화율 dV/dt가 있으면 질량 식에 −ρ dV/dt, 에너지 식에 −p dV/dt가 붙는다 (Simscape 식과 같다).
- `moist_air_volume_outputs`: W와 F 9개 (체적실과 같은 출력).
- `stamp_moist_air_source_port!`, `moist_air_source_inflow`: S 포트 식 (T_S = T, x_w,S = x_w)과 상수·S 포트 원천의 유입 (059e3b의 체적실 코드를 뗀다).
- `moist_air_port_convection`에 길이 척도 키워드 `length_scale_m`을 더한다 (기본 √(4S/π)).

## 블록

### Pipe (MA) — `PipeMA`

- 포트 (A 셋, B 셋, H), `moisture_trace_gas_source = :controlled`이면 S 포트 둘이 뒤에 온다. 상태 p_I, T_I, x_w,I. V = S L.
- 포트 X마다 내부 미지수 [ṁ_X, Φ_X, ṁ_w,X, p_X, p_X,ch, T_XI] (들어가는 쪽이 양), 다음에 Q_H, S 포트이면 [Φ_S, ṁ_w,S].
- 포트 식 (Simscape `pipe.ssc`, 기체 관 059d와 같은 꼴):
  - 단열: h(T_XI, x_w,I) + (R_I T_XI/p_X)²(ṁ_X/S)²/2 = ht_I, ht_I = h_I + (R_I T_I/p_I)²(ṁ_X/S)²/2.
  - 운동량: p_X − p_I = δv⁺ ṁ_X/S + Δp_f(ṁ_X), δv = (T_I/p_I − T_XI/p_X) R_I ṁ_X/S.
  - 막힘: p_X,ch − p_I = δv⁺ min(ṁ_X, 0)/S + Δp_f(ṁ_ch), ṁ_ch = −√(γ p_X,ch²/(R_I T_XI)) S.
  - 이음: p_X − p_I = blend(Δp_un, Δp_ch, 0.99|Δp_ch|, |Δp_ch|, −Δp_un) (choked_tol 0.01).
  - 포트 대류: 길이 척도 min(L, 3√(4S/π)).
- 마찰 Δp_f: 층류 f_s, 난류 Haaland, Re_lam~Re_tur blend, 유효 길이 (L + L_add)/2, 물성 ρ_I, μ_I.
- 벽 열: Gnielinski 대류 (NTU ≤ 30, 물성은 들어오는 절점과 관 안의 평균), 전도 Q_cond = k_I S_H/D_h (T_H − T_I).
  μ, k, Pr은 몰분율 혼합, c_p는 질량분율 혼합이다.
- 벽 응결 (`wall_condensation = true`): HR = (1 − x_ag)/x_ag, 벽 포화 HR_s(p_I, T_H), HR_wall = min(HR_in, HR_s),
  Q_comb = Σ ṁ_ag⁺ (h̄(T_H, HR_wall) − h̄(T_in, HR_in)) ε, ṁ_w,conv = Σ ṁ_ag⁺ (HR_in − HR_wall) ε, ε = 1 − e^(−NTU),
  h̄ = h_a + HR (h_w + h_w_vap,ref). Q_H = Q_comb + ṁ_w,conv (h_d(T_H) + h_w_vap,ref) + Q_cond.
- 합: ṁ_tot = ṁ_A + ṁ_B + ṁ_w,S − ṁ_cond − ṁ_w,conv, Φ_tot = Φ_A + Φ_B + Q_H + Φ_S − ṁ_cond h_d(T_I) − ṁ_w,conv h_d(T_H).
- 출력: W = ṁ_cond + ṁ_w,conv, F 9개.
- 매개변수: `length_m`, `area_m2`, `hydraulic_diameter_m`, `added_length_m`, `roughness_m`, `laminar_reynolds`, `turbulent_reynolds`,
  `shape_factor`, `laminar_nusselt`, `wall_condensation`, `saturation_humidity`, `condensation_time_constant_s`, 시작 상태, 습기 원천 키워드 (체적실과 같다).

### Translational / Rotational Mechanical Converter (MA) — `MechanicalConverterMA{D}`

- 포트 (A 셋, R, C, H), `:controlled`이면 S 포트 둘. 상태 p_I, T_I, x_w,I, 변위가 계산이면 변위 d.
- V = V_dead + G d, G = S s (병진) 또는 D s (회전), s = ±1 (방향). dV/dt = G (e_R − e_C) (포트 속도).
  변위 입력 (`displacement_spec`/`rotation_spec = :input_signal`)이면 V는 입력 d로 정하고 dV/dt는 그래도 포트 속도로 정한다 (Simscape 식과 같다).
- R에서 C로 흐르는 힘 (토크) G (p_env − p_I). 환경 압력은 대기 또는 지정.
- 내부 미지수 [ṁ_A, Φ_A, ṁ_w,A, Q_H], S 포트이면 [Φ_S, ṁ_w,S]. 응결과 습기 원천은 체적실과 같다 (V는 지금 체적).
- 매개변수는 기체 변환기 (059d)와 같은 이름에 체적실의 습도·응결·습기 원천 키워드를 더한다.

## 사례 파일

- `pipe_ma`, `translational_mechanical_converter_ma`, `rotational_mechanical_converter_ma`. `:controlled`이면 `nodes`의 마지막이 S 절점이다.

## 범위 밖

- 미량 기체와 물방울 (옵션 목록 ⑯).
- Simscape의 실행 중 검사 (관 안 압력·온도 범위, 변환기 체적 > 0).

## 벤치마크와 시험

- MA6 (동적, 관 둘): 입력 압력 저장조 (2e4 sin(πt/2 + 0.3) + 101325 Pa, 305 K, RH 0.8) → Pipe 1 (5 m, 1e-3 m², D_h 0.0357 m, 벽 응결,
  벽 → 열 저항 0.05 K/W → 열 질량 2 kg·500 J/(kg·K), 285 K) → Pipe 2 (2 m, 상수 습기 원천 2e-5 kg/s) → 대기 저장조. 흐름이 뒤집힌다.
- MA7 (동적, 변환기 둘): 입력 압력 저장조 (3e4 sin(πt + 0.3) + 1.2e5 Pa) → 유동 저항 → 병진 변환기 (질량-스프링-감쇠기, 열 저항 → 열 질량,
  S 포트에 입력 Moisture Source) → 유동 저항 → 회전 변환기 (음 방향, 각도 입력 sin(πt/2) − 1, 지정 환경 압력 1.5e5 Pa, 상수 습기 원천, 관성-감쇠기 축).
- 기준: 독립 기준해 (`moist_air_basic_reference.m` MA6, MA7, ode89 RelTol 1e-13), Simscape 모델 (ode15s RelTol 1e-10). 출력 각 20개.
- 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/moist_air_pipe_converters.jl`)

1. 닫힌 병진 변환기의 질량과 수증기 보존 (1e-9).
2. 관의 상수 모드와 S 포트 + 상수 Moisture Source의 일치 (1e-10).
3. 벽 응결: 찬 벽에서 W가 커지고 관 안 습도가 낮아진다.
4. 매개변수 검사, 포트·내부 미지수·상태·입력 개수.
5. 야코비안 (관 두 방향, S 포트 관, 병진 변환기, S 포트·각도 입력 회전 변환기).
6. MA6, MA7 독립 기준해 (rtol 1e-10 한계).
7. 사례 파일과 API의 일치 (`examples/system/moist_air_pipe.toml`, `moist_air_converters.toml`)와 잘못된 매개변수.

## 허용 의존성

없음 (표준 라이브러리만).
