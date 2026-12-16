# 059d — Pipe (G)와 기계 변환기 2개 (G)

묶음 8 (유체)의 네 번째 작업이다. 059c의 기체 영역 (동반 절점 `#T`, 완전 기체 물성, 포트 대류, `LocalDual`)과
059b의 관 마찰·벽 대류 함수를 그대로 쓴다.
Codex 사용량 한도 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).

## 블록

| Simscape 블록 | Nuri 타입 | 사례 파일 type | 포트 | 상태 | 내부 미지수 |
|---|---|---|---|---|---|
| Pipe (G) | `PipeG` | `pipe_g` | A, B, H | p_I, T_I (관성이면 ṁ_A, ṁ_B 추가) | 포트마다 6개 (아래), 마지막에 Q_H |
| Translational Mechanical Converter (G) | `TranslationalMechanicalConverterG` | `translational_mechanical_converter_g` | A, R, C, H | p_I, T_I (변위 계산이면 x 추가) | ṁ_A, Φ_A, T_out, Q_H |
| Rotational Mechanical Converter (G) | `RotationalMechanicalConverterG` | `rotational_mechanical_converter_g` | A, R, C, H | p_I, T_I (각도 계산이면 θ 추가) | 같음 |

식은 각 타입의 docstring에 있다. 출처는 Simscape R2026a의 `pipe.ssc`, `pipe_friction.ssc`, `pipe_convection.ssc`,
`translational_mechanical_converter.ssc`, `rotational_mechanical_converter.ssc` (기체)다. 완전 기체 갈래만 쓴다. 요점은 아래와 같다.

### Pipe (G)

- 관 안 기체 (V = S L, ρ_I = ρ(T_I, p_I), h_I = h(T_I)): 059c 체적실과 같은 2 × 2 식에 운동 에너지 변화율 Ė_k를 더한다.
  질량 ṗ V ρ/p − Ṫ V ρ/T = ṁ_A + ṁ_B, 에너지 ṗ V (h/(Z R T) − 1) + Ṫ V ρ (c_p − h/T) + Ė_k = Φ_A + Φ_B + Q_H.
- 포트 X (A, B)마다 미지수 ṁ_X (관성이면 상태), Φ_X, T_out,X, 막힘을 포함한 포트 압력 p_X, 막힘 압력 p_X,ch, 단열 온도 T_XI,
  관성이면 관성 압력 I_X (그때 ṁ_X는 상태). 식은
  1. 단열: h(T_XI) + (ṁ_X/(S ρ_XI))²/2 = h(T_I) + (ṁ_X/(S ρ_I))²/2, ρ_XI = ρ(T_XI, p_X).
  2. 운동량: Δp_XI = δv⁺_X ṁ_X/S + Δp_f(ṁ_X), δv_X = (1/ρ_I − 1/ρ_XI) ṁ_X/S, δv⁺ = max(δv, 0).
     Δp_f는 059b 관 마찰 (유효 길이 (L + L_add)/2, 물성 ρ_I, μ)이다.
  3. 막힘 압력: Δp_X,ch = δv⁺_X ṁ⁻_X/S + Δp_f(ṁ_X,ch), ṁ⁻ = min(ṁ, 0), ṁ_X,ch = −ρ(T_XI, p_X,ch) a(T_XI) S,
     Δp_X,ch = p_X,ch − p_I − I_X.
  4. 이음: Δp_XI = blend(Δp_un, Δp_X,ch, 0.99 |Δp_X,ch|, |Δp_X,ch|, −Δp_un), Δp_un = p_node − p_I − I_X,
     Δp_XI = p_X − p_I − I_X. 관성이 없으면 I_X = 0이다.
  5. 포트 대류 (059c와 같다): 관 쪽 전엔탈피 ht_I = h_I + (ṁ_X/(S ρ_I))²/2, 대류 면적 S.
- 관성 있음: dṁ_X/dt = (2S/L) I_X. 운동 에너지 E_k = (ṁ_A² + ṁ_B²) L/(4 S ρ_I),
  Ė_k = (ṁ_A I_A + ṁ_B I_B)/ρ_I − E_k (ṁ_A + ṁ_B)/(ρ_I V). 관성이 없으면 Ė_k = 0이다.
- 벽 열전달 Q_H = Q_conv + Q_cond는 059b와 같은 식이다. 완전 기체라서 μ, k, Pr은 상수 (μ_ref, k_ref, Pr = c_p μ/k)다.
  Q_cond = k S_H/D_h (T_H − T_I), Q_conv는 A 절점 온도 (ṁ_avg)와 B 절점 온도 (−ṁ_avg)의 `pipe_wall_convection`을
  Re_avg의 ±Re_lam/100에서 잇는다.

### 기계 변환기 (G)

- 기체 체적 V = V_dead + G d, G = S s (병진) 또는 D s (회전), dV/dt = G (e_R − e_C) (변위가 입력이어도 포트 속도로 구한다).
- 질량: ṗ V ρ/p − Ṫ V ρ/T + ρ dV/dt = ṁ_A. 에너지: ṗ V (h/(Z R T) − 1) + Ṫ V ρ (c_p − h/T) + ρ h dV/dt = Φ_A + Q_H.
- p_A = p_I, T_H = T_I. R에서 C로 흐르는 힘 (토크)은 G (p_env − p_I)다. p_env는 기체 물성의 p_atm 또는 지정값이다.
- 포트 A의 대류 면적: 병진은 `area_A_m2` (Simscape에서 접면 면적과 따로 있다), 회전도 `area_A_m2`. ht_I = h_I + (ṁ/(S_A ρ_I))²/2.
- 시작값: 압력 p_I(0), 온도 T_I(0) (Simscape 변수 탭의 기본값 0.101325 MPa, 293.15 K), 변위 x(0) 또는 θ(0).

## 범위 밖 (옵션 목록 ⑮에 추가)

- 압축성 없는 모드 (`dynamic_compressibility = false`, 관만 있음)는 059b와 같은 이유로 미룬다. 지정하면 `ArgumentError`를 낸다.
- 반완전·실제 기체, 물성 범위 검사, 변환기의 최소 체적 실행 검사 (V > 1e-4 V_dead).

## 벤치마크 (`benchmarks/bench_gas_pipe.jl`)

기본 공기 (Simscape 기본 물성).

- GP1: 입력 압력·온도 저장조 (0.6e5 ~ 6e5 Pa, 1 Hz; 320 K) → 관 1 (L 5 m, S 1e-3 m², 벽은 열 저항과 열 질량) →
  관 2 (L 0.5 m, S 1e-4 m², 관성, 단열) → 유량 센서 → 대기 저장조. 흐름이 뒤집히고 관 2 출구가 막힌다.
  층류, 이음, 난류, NTU 상한을 지난다.
- GC1: 입력 압력 저장조 (1e5 ~ 5e5 Pa, 2 Hz) → 고정 국부 조임 → 병진 변환기 (질량-스프링-감쇠기, 벽 → 열 저항 → 열 질량)
  → 고정 국부 조임 → 회전 변환기 (음 방향, 각도 입력, 지정 환경 압력 1.5e5 Pa, 단열, 관성-감쇠기 축).
- 기준: MATLAB ode89 독립 기준해 (`gas_pipe_reference.m`, RelTol 1e-13)와 같은 블록의 Simscape 모델
  (`simscape_gas_pipe.m`, ode15s RelTol 1e-10).
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/gas_pipe.jl`)

1. 매개변수 검사 (압축성 없는 모드 포함).
2. 관의 부품 야코비안과 중심 차분 (막힘·막히지 않음, 두 방향, 관성 있음·없음), 변환기의 야코비안.
3. 정상 유량: 짧은 관의 층류·난류 마찰 닫힌 식, 긴 관 출구 막힘에서 출구 Mach 1 (ṁ = ρ_BI a_BI S).
4. 닫힌 관에 열을 줄 때 질량과 에너지 보존 (059c 체적실과 같은 닫힌 식).
5. 병진 변환기의 정상 힘 평형 k x = S (p − p_atm), 막힌 변환기 단열 압축 p V^γ = 일정 (가역 단열, 포트 흐름 0).
6. GP1, GC1 독립 기준해 (rtol 1e-10).
7. 사례 파일 (`examples/system/gas_pipe.toml`, GC1)과 API의 일치, 잘못된 값의 오류.
