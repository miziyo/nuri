# 311r Earthing Transformer

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Earthing Transformer | `EarthingTransformer` | a, b, c, n | 없음 |

`src/lib_electrical/earthing_transformer.jl` (합성 부품). 케이스 파일 type `earthing_transformer`.

## 식 출처

MathWorks 문서 (earthingtransformer)의 자기 회로 식: R_L = 2n²/L_l, R = 9n²/L_m, L_eddy = 9n²/R_m, 상 인덕턴스
L₁₁ = n²(2/R_L + 6/R), L₁₂ = −3n²/R. 문서에 없는 배치와 pu 기준은 PC Simscape (R2026a) 단자 어드미턴스 측정
(4가지 설정, 60·600 Hz, linmod)으로 정했다.

- pu 기준 Z_b = V²/S (V = 선간 전압). R_w, X_l, R_m, X_m 모두.
- 상 k: 단자 → R_w → 다리 k 반권선 (+) → 다리 k+1 반권선 (−) → 중성점 n. 반권선 권수 n = V/√3 (단자 식에서 약분).
- 반권선마다 누설 R_L 병렬. 다리 위 마디 사이는 Δ로 R과 맴돌이 고리가 직렬.
- 결과: Z₀ = R_w + jX_l (자화 가지 안 봄), Z₁ = Z₂ = R_w + jX_l + (R_m ∥ jX_m).

## 시험 모델 (`benchmarks/lib_electrical/earthing_transformer_fixtures.jl`)

10 kVA, 400 V, 60 Hz. 불평형 접지 사인 전압원 → a, b, c, 중성점은 0.5 V²/S로 접지. E1 pu, E2 SI.
기록: 선전류 3개, 중성점 전압.

## 합격 기준

- 기준해 (자기 회로에서 세운 고리 인덕턴스 행렬 ODE, DOPRI5 rtol 1e-12) 대비 DOPRI5 1e-7, BDF 2e-7.
- 기준해 모델의 단자 어드미턴스 대 Simscape 측정 1e-10 (관측 2.1e-13).
