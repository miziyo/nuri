# 058b — Pipe (IL)와 Liquid Properties Sensor (IL)

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다. 명세는 결정 기록과 합격 기준으로 남긴다.

유체 묶음 7의 두 번째 작업이다 (사용자 승인 2026-12-14, "예, 시작"). 058a의 분야 `IsothermalLiquid`와 물성 `IsothermalLiquidFluid`를 쓴다.

참고:
- `benchmarks/matlab/pipe_il_models.m` (시험 모델), `pipe_il_reference.m` (독립 기준해), `simscape_pipe_il.m` (Simscape 모델).

## 목표

| Simscape 블록 | Nuri 부품 | CLI `type` |
|---|---|---|
| Pipe (IL) | `PipeIL` | `pipe_il` |
| Liquid Properties Sensor (IL) | `LiquidPropertiesSensorIL` | `liquid_properties_sensor_il` |

CLI 키는 Simscape 매개변수 이름과 같다: `length`, `area`, `Dh`, `length_add`, `roughness`, `Re_lam`, `Re_tur`, `shape_factor`, `dynamic_compressibility`, `inertia`, `p0`, `mdot0`; `density_measure`, `bulk_modulus_measure`, `entrained_air_measure`, `dynamic_viscosity_measure`, `kinematic_viscosity_measure`.

## 식 (Simscape R2026a 소스에서 확인, Nuri 기호로 다시 씀)

### 벽 마찰 손실 Δp(ṁ, ρ, L_e)

- Re = |ṁ| D_h/(S μ), μ = ν ρ.
- 층류: Δp_lam = ṁ ν f_s L_e/(2 D_h² S). ρ에 의존하지 않는다.
- 난류: Δp_tur = ṁ |ṁ| f L_e/(2 ρ D_h S²), f = 1/(−1.8 log₁₀(6.9/max(Re, 1) + (ε/(3.7 D_h))^1.11))² (Haaland).
- Re ≤ Re_lam이면 층류, Re ≥ Re_tur이면 난류, 사이는 w = 3u² − 2u³, u = (Re − Re_lam)/(Re_tur − Re_lam)로 (1 − w) Δp_lam + w Δp_tur.
- 뉴턴 반복은 ∂Δp/∂ṁ와 ∂Δp/∂ρ의 해석 미분을 쓴다 (이음 가중치의 미분 포함).

### Pipe (IL)

ṁ_A, ṁ_B는 포트에서 관으로 들어가는 질량 유량, V = S L, L_t = L + L_add.
- 압축성 없음: ṁ_A + ṁ_B = 0, p_A − p_B = Δp(ṁ_A, ρ((p_A + p_B)/2), L_t). 상태 없음, 내부 미지수 ṁ.
- 압축성 있음 (기본): 상태 p_I (시작값 p0, 높은 우선순위), V (dρ/dp)(p_I) dp_I/dt = ṁ_A + ṁ_B.
  - 관성 없음 (기본): p_A − p_I = Δp(ṁ_A, ρ(p_I), L_t/2), p_B − p_I = Δp(ṁ_B, ρ(p_I), L_t/2). 내부 미지수 ṁ_A, ṁ_B.
  - 관성 있음: 상태 ṁ_A (시작값 mdot0), ṁ_B (시작값 −mdot0). p_A − p_I = (L/(2S)) dṁ_A/dt + Δp(ṁ_A, ρ(p_I), L_t/2), B도 같다.
- 검사: L, S, D_h, ε, Re_lam, f_s > 0, L_add ≥ 0, Re_tur > Re_lam, 시작 압력 > 0 (압축성 있으면 망에서 p0 ≥ p_min). Simscape는 압축성이 없으면 관성을 노출하지 않으므로 Nuri는 이 조합을 오류로 한다.

### Liquid Properties Sensor (IL)

포트 A 하나, 유량 0. 켠 출력만 이 순서로 낸다 (기본은 밀도만): ρ(p_A), β(p_A), θ(p_A), μ = ν ρ(p_A), ν. 출력이 하나도 없으면 오류.
- 등온 체적 탄성 계수 β = ρ/(dρ/dp). 공기가 없으면 상수 모델 β_L, 선형 모델 β_L + K (p − p_atm). 공기가 있으면 ρ = M/S에서 β = −S/S′ (E는 지수 연장 없이). Simscape 문서 형태 β_L (e + r_p)/(e + r_d)와 같은 식이다.

## 범위 밖

- 058a와 같다 (p < p_min 오류, ROADMAP 옵션 목록 ⑫).
- 관성 관 두 개를 체적 없이 직접 잇는 망 (흐름량 상태 종속).

## 시험 모델 (`pipe_il_models.m`, fixture `benchmarks/pipe_il_fixtures.jl`)

| 모델 | 구성 | 입력 | t_end [s] | 출력 |
|---|---|---|---|---|
| P1 | 기본 물성. 저장조 5e5 Pa → 압력 원천 → 유량 센서 → 압축성 관 1 (L 10, S 1e-4, D_h 0.0113) → n3 → 압축성 없는 관 2 (L 5, S 2e-4, D_h 0.016, ε 5e-5) → 저장조 5e5 Pa. n3에 물성 센서 (출력 5개) | 압력 차 3e5 sin(2πt) Pa | 2 | ṁ, ρ₃, β₃, θ₃, μ₃, ν |
| P2 | 058a I2 물성. 저장조 2e5 Pa → 압력 원천 → n1 → 관성 관 1 (L 20, S 5e-5, D_h 0.008) → 체적실 5e-4 m³ (n2) → 유량 센서 → 압축성 관 2 (L 3, S 2e-5, D_h 0.005) → 입력 압력 저장조. n1에 물성 센서 (ρ, β, θ), n2에 절대 압력 센서 | 압력 차 1e5 + 2.5e5 sin(4πt) Pa, 저장조 1.5e5 + 5e4 sin(πt) Pa | 2 | ρ₁, β₁, θ₁, p₂, ṁ |

- P1은 유량 방향이 바뀌어 층류, 이음, 난류 구간을 모두 지난다 (|Re| ≤ 5.4e4).
- P2의 n1 압력은 5e4 ~ 5.5e5 Pa로 공기 팽창과 공기 용해 구간을 지난다 (θ 0.86 ~ 1, β 4.3e6 ~ 1.7e8 Pa).
- 기준해: P1 상태 p_I, 관 유량은 Δp(ṁ)를 fzero로 거꾸로 풀고 n3 압력은 n3 보존식을 fzero로 푼다. P2 상태 5개 (관 1 압력과 두 유량, 체적실 압력, 관 2 압력). ode89, RelTol 1e-13.
- 기준해와 Simscape의 차이 (열마다 상대): P1 ≤ 7.1e-11, P2 ≤ 1.8e-9. Simscape 블록 순서를 거꾸로 해도 차이 0, 경고 없음.

## 단위 테스트 (`packages/NuriNetwork/test/pipe_il.jl`)

1. 검사 오류 (관 12개, 센서 2개, 압축성 관 p0 < p_min).
2. 마찰 손실: 층류·난류 닫힌 식, 해석 미분과 중심 차분, Re_lam과 Re_tur에서 연속.
3. 체적 탄성 계수: 공기 없는 두 모델의 닫힌 식, β = ρ/(dρ/dp). 물성 센서 출력 순서와 값.
4. 정상 유량: 압축성 없는 관의 Δp(ṁ) = p_A − p_B (세 압력 차, 역류 포함). 압축성 관과 관성 관의 정상 유량이 같다.
5. 기준해: 2개 모델 × 3방법의 rtol 1e-10 오차 ≤ B1 한계.
6. CLI: 예제 `examples/system/pipe_il.toml` (P2)와 P1 사례 글이 API와 `==`. 길이 0과 잘못된 논리값은 오류.

## 벤치마크 (`benchmarks/bench_pipe_il.jl`)

줄 `PIPE_IL <모델> <방법> rtol=<값> reference=<상대 오차> simscape=<상대 차이>`. 한계는 측정값의 4배를 유효 숫자 1개로 올린 값이다.

B1 (칸마다 rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P1 | 2e-4, 7e-7, 9e-10 | 3e-5, 2e-7, 4e-9 | 3e-4, 2e-7, 3e-8 |
| P2 | 2e-5, 2e-7, 9e-10 | 3e-5, 5e-7, 2e-8 | 3e-5, 5e-7, 2e-8 |

B2 (rtol 1e-10, Simscape): P1 3e-8, P2 1e-8.

측정 (rtol 1e-6, 1e-8, 1e-10; Simscape):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P1 | 4.9e-5, 1.6e-7, 2.1e-10; 2.6e-10 | 5.3e-6, 2.5e-8, 8.0e-10; 7.7e-10 | 5.0e-5, 3.1e-8, 5.4e-9; 5.4e-9 |
| P2 | 3.5e-6, 4.2e-8, 2.1e-10; 1.9e-9 | 5.9e-6, 1.2e-7, 2.9e-9; 2.0e-9 | 6.0e-6, 1.2e-7, 2.8e-9; 2.3e-9 |

## 합격 기준

1. 단위 테스트 1~6과 B1, B2가 통과한다.
2. 전체 테스트와 전체 벤치마크가 통과하고, 기존 벤치마크 출력 (실행 시간 제외)이 바뀌지 않는다. 바뀐 출력은 새 줄 `PIPE_IL`와 새 예제의 구조 줄뿐이다.
