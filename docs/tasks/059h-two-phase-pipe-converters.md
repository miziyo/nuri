# 059h — 2상 유체 (2P) 관, 병진·회전 기계 변환기

묶음 8 (유체)의 마지막 작업이다. Codex 사용량 한도 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
2상 유체 분야의 남은 블록 셋을 만든다: Pipe (2P), Translational Mechanical Converter (2P), Rotational Mechanical Converter (2P).
식의 출처는 Simscape R2026a의 `pipe.ssc`, `translational_mechanical_converter.ssc`, `rotational_mechanical_converter.ssc`
(2상 유체)이고, 본문은 `local/059g/ssc/`에만 둔다.

## 공통

- 시작 에너지 지정 (`:temperature`, `:quality`, `:void_fraction`, `:enthalpy`, `:internal_energy`)의 검사를 체적실에서 떼어
  `two_phase_initial_energy_parameter`로 둔다. 시작 상태 [p, u, ρ_c]는 `two_phase_initial_volume_states`다.
- 포트 대류의 길이 척도 (`length_scale`)는 2상 포트 대류 식에 쓰이지 않는다. 그래서 키워드를 더하지 않는다.

## 블록

### Pipe (2P) — `Pipe2P`

- 포트 (A, A 에너지, B, B 에너지, H). 상태 p_I, u_I, ρ_c (V = S L, m = ρ_c V), 관성이면 ṁ_A, ṁ_B를 더한다.
- 포트 X마다 내부 미지수 [ṁ_X (관성이면 관성 압력 I_X), Φ_X, u_X], 마지막에 Q_H.
- 포트 식:
  - 운동량: p_X − p_I − I_X = |δv| ṁ_X/S + Δp_f(ṁ_X), δv = (V/m − v_X) ṁ_X/S, v_X = v(ũ(u_X, p_X), p_X).
    포트 압력은 절점 압력이다 (막힘 없음).
  - 포트 쪽 내부 에너지: u_X + p_X v_X − (u_I + p_I V/m) = (V/m − v_X) |V/m + v_X| (ṁ_X/S)²/2.
  - 포트 대류: ht_I = u_I + p_I V/m + (ṁ_X L/m)²/2, 면적 S.
- 마찰: μ_I = ν(ũ_I, p_I)/v_I (ν 끝값 외삽), Re_X = |ṁ_X| D_h/(S μ_I),
  Δp_lam = ṁ (V/m) μ_I f_s L_eff/(4 D_h² S), Δp_tur = ṁ |ṁ| (V/m) f L_eff/(4 D_h S²), L_eff = L + L_add,
  f = Haaland (Re ≥ 1로 자름), Δp_f = blend(Δp_lam, Δp_tur, Re_lam, Re_tur, Re_X).
- 열: Q_H = h_c S_H (T_H − T_I), S_H = 4 S L/D_h. h_c는 단상 Gnielinski (Re ≥ 1000, 분모 ≥ 1e-6, Nu ≥ Nu_lam)와
  2상 상관식 (포화 액체 물성, Nu_mix ≥ Nu_lam)을 기공률 [0, Δ]와 ũ [1 − Δ, 1]의 blend로 잇는다 (`two_phase_pipe_heat_coefficient`).
  NTU 식은 없다 (기체·습공기 관과 다르다).
- 관성: dṁ_X/dt = (2S/L) I_X. 에너지 식에는 운동 에너지 항이 없다.
- 질량·에너지: 체적실과 같다 (`two_phase_chamber_rates`, Σṁ = ṁ_A + ṁ_B, ΣΦ = Φ_A + Φ_B + Q_H).
- 매개변수: `length_m`, `area_m2`, `hydraulic_diameter_m`, `added_length_m`, `roughness_m`, `laminar_reynolds`, `turbulent_reynolds`,
  `shape_factor`, `laminar_nusselt`, `fluid_inertia`, 시작 에너지 키워드 (체적실과 같다), `initial_pressure_Pa`, `initial_mass_flow_kg_s`,
  `time_constant_s`.

### Translational / Rotational Mechanical Converter (2P) — `MechanicalConverter2P{D}`

- 포트 (A, A 에너지, R, C, H). 상태 p_I, u_I, ρ_c, 변위가 계산이면 변위 d.
- V = V_dead + G d, G = S s (병진) 또는 D s (회전), dV/dt = G (e_R − e_C). R에서 C로 흐르는 힘 (토크) G (p_env − p_I).
- 질량 m = ρ_c V_ref, V_ref = V_dead + G d₀. dρ_c/dt = ṁ_A/V_ref.
- 압력: ((∂ρ/∂p) ṗ + (∂ρ/∂u) u̇) V + (dV/dt)/v_I = ṁ_A + (m − V/v_I)/τ. 에너지: m u̇ + ṁ_A u_I = Φ_A + Q_H − p_I dV/dt.
- p_A = p_I, T_H = T_I. 포트 대류 ht_I = u_I + p_I V/m + (ṁ_A V/(m S_A))²/2.
- 내부 미지수 [ṁ_A, Φ_A, Q_H].
- 변위 입력 (`:input_signal`): Simscape는 시작 방정식 ρ_c(0) = V(0)/v₀/V_dead로 시작 질량을 V(0)/v₀ (V(0)은 t = 0의 입력으로 정한
  체적)로 둔다. Nuri 망의 시작 상태는 입력을 모른다. 그래서 `initial_displacement_m`/`initial_angle_rad`를 t = 0의 입력값으로 받아
  V_ref = V_dead + G d₀로 쓴다 (값이 같으면 식이 같다). 입력에서 시작값을 자동으로 정하는 것은 옵션 목록에 둔다.
- 매개변수: 기체 변환기 (059d)와 같은 이름에 시작 에너지 키워드와 `time_constant_s`를 더한다.

## 사례 파일

- `pipe_2p`, `translational_mechanical_converter_2p`, `rotational_mechanical_converter_2p` (Simscape 매개변수 이름).
- 예제 `two_phase_pipe.toml`은 TP6에서 관 2의 관성만 끈 망이다. 이유: 예제 구조 검사가 상태 (관성이 있으면 질량 유량)를 임계 유량 너머로 흔든다 (문제 기록 059h 5번).
- 예제 둘의 허용 오차는 rtol 1e-12, atol 1e-15다. 이유: 희소·조밀 경로 비교의 한계 1e-9 (문제 기록 059h 6번).

## 범위 밖

- Simscape의 실행 중 검사 (관과 변환기의 압력·내부 에너지 범위, 변환기 체적 > V_min).
- 변위 입력의 시작 질량을 입력에서 자동으로 정하기 (옵션 목록 ⑰).

## 벤치마크와 시험

- TP6 (동적, 관 둘): 저장조 (2e5 Pa, 건도 0.6) → 압력 원천 (입력 Δp = 3e4 sin(πt) + 1e4 Pa, 일률 없음) → 유량 센서
  → Pipe 1 (3 m, S 3e-4 m², D_h 0.0195 m, 벽 → 열 저항 0.002 K/W → 온도 원천 20 sin(πt/2) + 420 K) → Pipe 2 (2 m, 관성, 열 포트 비움)
  → 저장조 (2e5 Pa, 건도 0.3). 흐름이 뒤집힌다. 관 시작 2e5 Pa, 건도 0.5.
- TP7 (동적, 변환기 둘): 저장조 (2e5 Pa, 건도 0.5) → 압력 원천 (입력 5e4 sin(πt + 0.3) Pa, 일률 없음) → 유량 센서 → 유동 저항
  → 병진 변환기 (S 1e-3 m², V_dead 2e-4 m³, x₀ 0.01 m, 질량-스프링-감쇠기, 벽 → 열 저항 2 K/W → 열 질량 400 K) → 유동 저항
  → 회전 변환기 (음 방향, 각도 입력 sin(πt/2) − 1, θ₀ = −1, 지정 환경 압력 1.5e5 Pa, 열 포트 비움, 관성-감쇠기 축)
  → 유동 저항 → 배출 저장조 (1e5 Pa, 건도 0.5). 배출구는 회전 변환기 쪽 유동 저항의 흐름을 한 방향으로 둔다.
- 출력: 유량 센서 (ṁ, Φ)와 절점 둘의 (p, T, u). 기준: 독립 기준해 (`two_phase_basic_reference.m` TP6, TP7, ode89 RelTol 1e-13),
  Simscape 모델 (ode15s RelTol 1e-10). 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/two_phase_pipe_converters.jl`)

1. 닫힌 병진 변환기 (A를 막음, 단열)와 질량-스프링: 유체 내부 에너지 + 기계 에너지 + p_atm V가 일정하다 (1e-9).
2. 정상 흐름 관 (2.05e5 → 2e5 Pa, 관성, 단열): 들어오는 ṁ, Φ와 나가는 ṁ, Φ가 같다 (1e-6).
3. 관 마찰의 층류·난류 극한 (Re < Re_lam, Re > Re_tur)과 식 값의 일치, 열전달 계수의 단상 극한.
4. 매개변수 검사, 포트·내부 미지수·상태·입력 개수.
5. 야코비안 (관 관성 있음·없음, 병진 변환기, 각도 입력 회전 변환기).
6. TP6, TP7 독립 기준해 (풀이기 3개, rtol 1e-10 한계).
7. 사례 파일과 API의 일치 (`examples/system/two_phase_pipe.toml`, `two_phase_converters.toml`)와 잘못된 매개변수.
8. 관성이 있는 TP6 우변의 구조 검사 (해가 있는 유량 폭 ±0.05 kg/s).

## 허용 의존성

없음 (표준 라이브러리만).
