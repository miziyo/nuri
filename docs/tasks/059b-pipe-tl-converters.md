# 059b — Pipe (TL)와 기계 변환기 2개 (TL)

묶음 8 (유체)의 두 번째 작업이다. 059a의 열액체 영역 (동반 절점 `#T`, 물성표, 포트 대류)을 그대로 쓴다.
Codex 사용량 한도 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).

## 블록

| Simscape 블록 | Nuri 타입 | 사례 파일 type | 포트 | 상태 | 내부 미지수 |
|---|---|---|---|---|---|
| Pipe (TL) | `PipeTL` | `pipe_tl` | A, B, H | p_I, T_I (관성이면 ṁ_A, ṁ_B 추가) | ṁ_A, Φ_A, T_cA, ṁ_B, Φ_B, T_cB, Q_H (관성이면 ṁ 없음) |
| Translational Mechanical Converter (TL) | `TranslationalMechanicalConverterTL` | `translational_mechanical_converter_tl` | A, R, C, H | p_I, T_I (변위 계산이면 x 추가) | ṁ_A, Φ_A, T_c, Q_H |
| Rotational Mechanical Converter (TL) | `RotationalMechanicalConverterTL` | `rotational_mechanical_converter_tl` | A, R, C, H | p_I, T_I (각도 계산이면 θ 추가) | 같음 |

식은 각 타입의 docstring에 있다. 출처는 Simscape R2026a의 `pipe.ssc`, `pipe_friction.ssc`, `pipe_convection.ssc`,
`translational_mechanical_converter.ssc`, `rotational_mechanical_converter.ssc`다. 요점은 아래와 같다.

### Pipe (TL)

- 관 안 액체: (ṗ/β − Ṫα)ρV = ṁ_A + ṁ_B, ṗ(ρh/β − Tα)V + Ṫ(c_p − hα)ρV + Ė_k = Φ_A + Φ_B + Q_H, V = S L.
- 벽 마찰 (A, B 각각, 유효 길이 (L + L_add)/2, 물성은 (T_I, p_I)): Re = |ṁ| D_h/(S μ).
  층류 Δp = ṁ μ f_s L/(2 ρ D_h² S), 난류 Δp = ṁ|ṁ| f L/(2 ρ D_h S²), Haaland f (Re는 1 이상으로 자름).
  Re_lam ~ Re_tur 사이는 3u² − 2u³ 이음이다.
- 관성 없음: p_A − p_I = Δp(ṁ_A), p_B − p_I = Δp(ṁ_B).
  관성 있음: p_A − p_I − Δp(ṁ_A) = (L/(2S)) dṁ_A/dt (B도 같음), 운동 에너지 E_k = (ṁ_A² + ṁ_B²) L/(4Sρ)의 변화율을 에너지 식에 넣는다.
- 벽 열전달 Q_H = Q_conv + Q_cond.
  - Q_cond = k_I S_H/D_h (T_H − T_I), S_H = 4 S L/D_h.
  - 한 방향 흐름의 대류: R = max(|Re|, 1000), Gnielinski Nu_tur, Nu = Nu_lam과 Nu_tur의 이음, NTU = Nu S_H/(|Re| S Pr) (30 이하),
    Q = Re (S/D_h) Pr k (T_w − T_in)(1 − e^−NTU).
  - Q_AB (A 온도로 들어오는 흐름 ṁ_avg = (ṁ_A − ṁ_B)/2)와 Q_BA (B 온도, −ṁ_avg)를 Re_avg의 ±Re_lam/100에서 잇는다.
    물성은 입구 값과 관 안 값의 평균이다 (압력은 p_I).
- 포트 대류는 059a와 같고 길이 척도는 L/2다. 그래서 G = k_cv S/min(L/2, 5√(4S/π))다 (`port_conductance` 3인수).

### 기계 변환기 (TL)

- 액체 체적 V = V_dead + G d, G = S s (병진, s = ±1 방향) 또는 D s (회전).
- 체적 변화율 dV/dt = G (e_R − e_C) (기계 포트의 상대 속도). 변위 d가 입력 신호여도 dV/dt는 포트 속도로 구한다 (Simscape와 같다).
- 질량: (ṗ/β − Ṫα)ρV + ρ dV/dt = ṁ_A. 에너지: ṗ(ρh/β − Tα)V + Ṫ(c_p − hα)ρV + ρh dV/dt = Φ_A + Q_H.
- p_A = p_I, T_H = T_I. R에서 C로 흐르는 힘 (토크)은 G (p_env − p_I)다. p_env는 대기압 또는 지정값이다.
- 포트 A의 대류 면적: 병진은 S, 회전은 `area_m2`. 길이 척도는 √(4S_A/π)다.

## 풀이 보강 (공통 코드)

- 희소 블록 삼각 LU (`NuriCore.factorize_block_triangular!`)의 결합 블록 피벗 검사를 블록 전체 최대값 기준에서 피벗 열의 최대값 기준
  (|U_kk| ≤ 1e-12 · max_i |a_ik|)으로 바꾼다. 정지 유체 (ṁ = 0)에서 열액체 2포트 부품의 u_I 열은 전도 계수 G (포트 면적 1e-4 m²에서 1.3e-6)만
  가진다. 같은 블록의 ṁ 열은 1e5 크기라서 예전 기준은 종속 상태가 없는데도 조밀 풀이로 넘어갔다. 진짜 특이 행렬은 여전히 거부한다.

## 범위 밖 (옵션 목록에 추가)

- 압축성 없는 모드 (`dynamic_compressibility = false`)는 관과 두 변환기 모두 뒤로 미룬다. 이 모드는 t = 0의 대수 풀이로 정한
  p_I(0)이 필요하다. 지금 망에는 대수 풀이 결과로 상태 시작값을 정하는 경로가 없다. 지정하면 `ArgumentError`를 낸다.
- 관 벽 마찰의 표 매개변수화, 관 대류의 표 매개변수화, 변환기의 기계 경계 (hard stop)는 Simscape에도 없거나 다른 블록이다.

## 벤치마크 (`benchmarks/bench_thermal_liquid_pipe.jl`)

기본 물 표 (IAPWS, 11×12), 공기 0.5 %, 용해 없음.

- P1: 저장조 (3e5 Pa, 340 K) → 관 1 (L 10 m, 압축성, 벽은 열 질량) → 관 2 (L 0.1 m, 관성, 단열) → 유량 센서 → 입력 압력 저장조
  (0.5e5 ~ 5.5e5 Pa, 1 Hz). 흐름이 뒤집혀 층류, 이음, 난류, NTU 상한을 모두 지난다. 관 1의 대류 길이 척도는 5√(4S/π)로 잘린다.
- C1: 입력 압력 저장조 (1e5 ~ 5e5 Pa, 2 Hz) → 고정 국부 조임 → 병진 변환기 (질량-스프링-감쇠기, 벽 → 열 저항 → 열 질량)
  → 고정 국부 조임 → 회전 변환기 (음 방향, 각도 입력, 지정 환경 압력 1.5e5 Pa, 단열, 관성-감쇠기 축).
- 기준: MATLAB ode89 독립 기준해 (`thermal_liquid_pipe_reference.m`, RelTol 1e-13)와 같은 블록의 Simscape 모델
  (`simscape_thermal_liquid_pipe.m`, ode15s RelTol 1e-10, AbsTol 1e-10).
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/thermal_liquid_pipe.jl`)

1. 매개변수 검사 (압축성 없는 모드 포함), 시작 압력 < p_min 오류.
2. 벽 마찰: 층류와 난류의 닫힌 식, 층류·이음·난류·역방향의 기울기와 중심 차분.
3. 벽 열전달: 다섯 인수 편미분과 중심 차분 (Re_avg 이음, 층류, Gnielinski 이음, 난류, NTU 상한), 흐름 0에서 전도만 남음.
4. P1, C1 망의 해석 야코비안과 중심 차분.
5. 병진 변환기의 정상 힘 평형 k x = S (p − p_atm). 막힌 회전 변환기에 축 속도를 준 경우와 상태 식의 RK4 적분.
6. P1, C1 독립 기준해 (rtol 1e-10).
7. 사례 파일 (`examples/system/thermal_liquid_pipe.toml`, C1, BDF rtol 1e-10)과 API의 일치, 잘못된 값의 오류.

NuriCore `block_triangular.jl` 시험에 열 크기가 1e14 다른 정칙 2×2 결합 블록의 분해를 더한다.
