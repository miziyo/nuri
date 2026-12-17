# 059g3 — 2상 유체 (2P) 원천 2개

묶음 8 (유체)의 작업이다. Codex 사용량 한도 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).
059g1 계획의 나눔 (g1 분야와 기본 블록 10개, g2 물성 센서 4개, g3 원천 2개)을 따른다.
기체 원천 (059c, `PressureSourceG`, `FlowRateSourceG`)과 같은 꼴이고, 물성은 059g1의 2상 표를 쓴다.

## 블록

두 블록 모두 포트 A, B (절점 p와 짝 절점 u)를 가진다. ṁ은 A로 들어가는 질량 유량이고 B로 같은 양이 나간다 (ṁ_A + ṁ_B = 0).
두 포트의 대류 (059g1의 `two_phase_port_convection`, 포트마다 면적 S_A, S_B)는 하나의 내부 전엔탈피 ht_I를 같이 쓴다.
에너지 균형은 Φ_A + Φ_B + P = 0이다. P는 유체에 더하는 일률 [W]이다.

### 일률 (`power_spec`)

- `:isentropic` (기본): 내부 미지수 u_outA, u_outB, u_inA, u_inB [J/kg]를 더한다.
  - 나가는 상태: ht(u_outA, p_A, ṁ, S_A) = ht_I, ht(u_outB, p_B, ṁ, S_B) = ht_I.
    ht(u, p, ṁ, S) = u + p v + v |v| (ṁ/S)²/2, v = v(ũ(u, p), p) (선형 외삽).
  - 등엔트로피 관계: s(u_outB, p_B) = s(u_inA, p_A), s(u_outA, p_A) = s(u_inB, p_B) (s는 선형 외삽).
  - P = ṁ (ht_I − ht(u_inA, p_A, ṁ, S_A)) (ṁ ≥ 0), P = −ṁ (ht_I − ht(u_inB, p_B, ṁ, S_B)) (ṁ < 0).
- `:none`: P = 0.

### Pressure Source (2P) — `PressureSource2P`

- p_B − p_A = Δp. `source_type`: `:controlled` (기본, 입력 u [Pa]) 또는 `:constant` (`pressure_differential_Pa`).
- 매개변수: `area_A_m2`, `area_B_m2` (기본 0.01). 면적 > 0을 검사한다.

### Flow Rate Source (2P) — `FlowRateSource2P`

- `flow_type`: `:mass` (기본) ṁ = 지정값 [kg/s], `:volumetric` V [m³/s]이면 V ≥ 0에서 ṁ = V/v_outB, V < 0에서 ṁ = V/v_outA.
  v_out = v(ũ(u_out, p), p)는 나가는 쪽 상태의 비체적이다. `:none` 일률이어도 부피 유량이면 나가는 상태 u_outA, u_outB를 미지수로 둔다.
- `source_type`: `:controlled` (기본, 입력 u) 또는 `:constant` (`mass_flow_kg_s`, `volumetric_flow_m3_s`).
- 매개변수: `area_A_m2`, `area_B_m2` (기본 0.01).
- 부피 유량이 포트 전도 항 G (G² = q_rev S²/(2 v(ũ = 0.5, p)))만큼 작으면 식의 해가 둘일 수 있다 (작은 ṁ에서 나가는 상태가 맞은편 상태와 섞임).
  시험 망은 ṁ ≫ G가 되게 잡는다.

## 사례 파일

- `pressure_source_2p` (`source_type`, `pressure_differential` [Pa], `power_spec`, `area_A`, `area_B` [m²]).
- `flow_rate_source_2p` (`source_type`, `flow_type`, `mass_flow` [kg/s], `volumetric_flow` [m³/s], `power_spec`, `area_A`, `area_B`).
- 선택값은 문자열이다 (`"constant"`, `"controlled"`, `"mass"`, `"volumetric"`, `"isentropic"`, `"none"`).

## 벤치마크와 시험

- P3 (정적 확인): 원천 가지 9개 (압력 원천: 등엔트로피 정방향·역방향, 일률 없음 / 질량 유량 원천: 등엔트로피 ±, 일률 없음 /
  부피 유량 원천: 등엔트로피 ±, 일률 없음). 가지마다 유량 센서의 ṁ, Φ. Simscape와 반올림 수준 (1e-12)에서 같아야 한다. 단위 시험에서 검사한다.
- TP4 (동적, 끓이개): 액체 저장조 (1e5 Pa, 300 K) → 압력 원천 (입력 Δp, 등엔트로피, S_B 2e-3) → 유동 저항 → 2포트 체적실 (5e-3 m³, 가열)
  → 부피 유량 원천 (입력 V, 등엔트로피) → 유량 센서 → 대기 저장조. 출력: ṁ, Φ, 체적실 쪽 절점 p·T·u, 펌프 출구 절점 p·T·u.
- TP5 (동적, 응축과 흐름 뒤집힘): 증기 저장조 (2e5 Pa, 과열 20 K) → 압력 원천 (상수 5e4 Pa, 일률 없음) → 유동 저항 → 3포트 체적실 (냉각)
  → 질량 유량 원천 (입력 ṁ, 등엔트로피, S_B 5e-4, 흐름이 뒤집힘) → 유량 센서 → 혼합물 저장조. 체적실 C → 부피 유량 원천 (상수 −2e-4 m³/s, 일률 없음) → 저장조.
- 기준: 독립 기준해 (`two_phase_basic_reference.m`, ode89 RelTol 1e-13)와 같은 블록의 Simscape 모델 (ode15s RelTol 1e-10).
- 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/two_phase_sources.jl`)

1. P3 기록과 Nuri 출력 (1e-12).
2. 물리 관계: 일률 없음이면 Φ_A + Φ_B = 0, 액체 펌프의 등엔트로피 일률 ≈ ṁ v Δp (비압축 근사, 1e-2), 등엔트로피 관계 (s 같음).
3. 매개변수 검사 (면적 ≤ 0, 잘못된 기호).
4. TP4, TP5 독립 기준해 (rtol 1e-10 한계).
5. 사례 파일과 API의 일치 (TP4 사례 파일 `examples/system/two_phase_sources.toml`).

## 허용 의존성

없음 (표준 라이브러리만).
