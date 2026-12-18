# 501d — Fluids Pipe (IL) 유연 벽, 높이·중력 신호 입력

작업 501c `FluidsPipeIL`에 유연 벽과 EL, G 신호 입력을 더한다. 규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

MathWorks 문서 (Pipe (IL))의 벽 식. 원본은 암호화 파일이다. 문서에 없는 부분은 아래 "추정"에 적는다.

## 구현

- `wall`: `:rigid` (기본), `:area` (S_N + K_ps p_g), `:area_table` (S_N + ΔS(p_g) 표), `:diameter` (D_N + K_pd p_g),
  `:linear_elastic`, `:multilinear_elastic` (얇은 원통, σ_h = p_g D/(2t), σ_l = σ_h/2).
- 분할마다 벽 변수 (면적 또는 직경)가 상태이고 ẇ = (w_static(p_g) − w)/τ다.
- 질량 식에 ρ V̇를 더한다: V ρ′ ṗ + ρ V̇ = q_in − q_out.
- `elevation_input`, `gravity_input`: 신호 입력 EL [m], G [m/s²] (이 순서)가 상수 Δz, g를 대신한다.

## 추정 (문서에 없음)

| 항목 | Nuri |
|---|---|
| 벽 변수 시작값 | 공칭값 (S_N 또는 D_N) |
| 마찰과 관성의 단면 | 공칭 단면 (S_N, D_N) |
| 벽 식의 압력 | 분할 압력의 계기압 p_g = p_i − p_env |
| 직경 방식의 체적 | V = S_N (D/D_N)² L/N (원이면 π D² L/(4N)) |
| 면적 표 | 선형 보간, 끝 밖 선형 연장 |
| 다선형 곡선 | 첫 점 아래 σ/E, 표 사이 선형, 끝 밖 선형 연장. 편차 후프 응력 S_hh = σ_h/2 |
| 최대 응력 검사 (경고·오류) | 하지 않음 |

## 벤치마크 (`bench_il_pipes.jl`, P2)

- P2: 사인 압력 입구 (1~7 bar) → 유량 센서 → 관 1 (다선형 탄성, E 1 GPa, 벽 0.1 mm, 2분할, 주변 대기압. Pipe (IL)에는 주변 압력 매개변수가 없다) → n2
  → 관 2 (면적 표, EL = 0.5 sin 2πt m) → 유량 센서 → 출구 (2 bar). 출력: 입구 ṁ, 출구 ṁ, n2의 p.
  관 1은 소성 구간 (σ_v > 1 MPa)을 지난다.
- 독립 기준해: 벽 법칙과 체적 식을 따로 쓰고 DOPRI5 (rtol 1e-12)로 적분한다.
- Simscape 비교: `simscape_lib_fluid_systems_il_pipes.m`의 P2. 벽 매개변수 이름은 추정이다.

## 단위 시험 (`il_pipes.jl`에 더함)

매개변수 검사 5개, 시작 상태, 입력 수, 벽 정적 법칙 6개 (손으로 계산한 값), 벽 5방식의 정상 유량 = 강체 벽 (rtol 1e-9),
상수 EL, G 입력 = 상수 높이 (rtol 1e-12), P2와 독립 기준해 (< 4e-9).
