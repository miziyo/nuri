# 311t Tap-Changing Transformer

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Tap-Changing Transformer | `TapChangingTransformer` | 1+, 1−, 2+, 2− | c (제어) |

`src/lib_electrical/tap_changing_transformer.jl` (단일 부품, 모드 = 탭 위치 − 최소 탭). 케이스 파일 type
`tap_changing_transformer`.

## 식 출처

MathWorks 문서 (tapchangingtransformer): n = n₀(1 + δp/100) (탭 1차) 또는 n₀/(1 + δp/100) (탭 2차), 문턱 ±t 규칙.
문서에 없는 것은 PC Simscape (R2026a) 측정으로 정했다 (단자 어드미턴스 탭 −5·0·+3 × 1차·2차, 제어 계단 열 6가지).

- 등가 회로: 1+ (G_p 병렬) → R_p + L_p → 자화 가지 R_m ∥ L_m (1차 쪽) → 이상 변압기 n → L_s + R_s → 2+ (G_s 병렬).
- f = 1 + δp/100. 탭 1차: n₀f, R_p f, L_p f², R_m f², L_m f². 탭 2차: n₀/f, R_s f, L_s f². G_p, G_s는 그대로.
- 탭 논리: c가 +t를 넘어 오르는 순간 +1, −t 아래로 내려가는 순간 −1 (c = t는 넘은 것이 아님). 넘어 있는 동안 더 바뀌지
  않고, 문턱 안으로 돌아온 뒤 다시 넘어야 다음 탭 (0까지 갈 필요 없음). 지연 없음. 최소·최대에서 멈추고 넘친 펄스는
  저장하지 않는다. 시작할 때 이미 넘어 있으면 바뀌지 않는다. 시작 탭은 Simscape 변수 tapPosition (Nuri `initial_tap`).

## 가정

- 탭이 바뀌는 순간 L_p, L_m, L_s 전류가 이어진다 (Simscape 측정은 정상 상태와 탭 시각뿐).

## 시험 모델 (`benchmarks/lib_electrical/tap_changing_transformer_fixtures.jl`)

PC 측정과 같은 값 (n₀ = 2, δ = 4 % 등), 230 V 60 Hz 원천, 부하 10 Ω. T1 탭 1차 (c가 +0.5를 다섯 번 넘음, 최대 3에서 멈춤),
T2 탭 2차 (−0.5를 다섯 번 넘음, 최소 −2에서 멈춤). 기록: 원천 전류, 2차 전압.

## 합격 기준

- 기준해 (교차 시각을 닫힌 식으로 구해 나눈 3상태 ODE, DOPRI5 rtol 1e-12) 대비 DOPRI5 1e-9, BDF 1e-8.
- 등가 회로 어드미턴스 대 Simscape 1e-12 (관측 8e-16), 블록 `next_mode`로 다시 돈 탭 논리 = Simscape 기록 (6가지).
