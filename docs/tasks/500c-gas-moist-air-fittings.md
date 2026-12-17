# 500c — 기체·습공기 이음 3개 (Elbow (G), Elbow (MA), Local Resistance (MA))

규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

`.ssc` 원본은 아직 없다 (2026-12-17). MathWorks 문서 (R2026a)의 식을 쓴다.

## 블록

| Simscape 블록 | Nuri 타입 | 내부 미지수 | 상태 |
|---|---|---|---|
| Elbow (G) | `ElbowG` | ṁ, Φ_A, Φ_B, ht_I, T_outA, T_outB | 없음 |
| Elbow (MA) | `ElbowMA` | ṁ, Φ, ṁ_w, ht_I, x_w,I | 없음 |
| Local Resistance (MA) | `LocalResistanceMA` | 같음 | 없음 |

- 유량: ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_lam²)^(1/4), Δp_lam = (p_A + p_B)/2 · (1 − B_lam). 액체 이음과 달리 층류 경계가 압력 비다.
- 엘보의 K는 액체 엘보와 같다 (`elbow_loss_coefficient`, 공통 함수로 옮김).
- 국부 저항: 일정 계수는 tanh(3Δp/Δp_lam) 이음, 표는 K(Re), Re = ṁ D_h/(S μ̄)는 부호를 가진다.
- 에너지: 단열 (Φ_A + Φ_B = 0). 포트 대류는 기체·습공기 2포트 공통 식 (`FlowResistanceG`, `FlowResistanceMA`와 같다)이다.

## 확인 대기 (.ssc로 대조)

| 항목 | 지금 쓰는 식 |
|---|---|
| 기체 ρ̄ | (ρ(T_outA, p_A) + ρ(T_outB, p_B))/2 (`FlowResistanceG`와 같다) |
| 습공기 ρ̄ | 절점 (p, T, x_w)의 p/(R T) 평균 (`FlowResistanceMA`와 같다) |
| 표 국부 저항 (MA)의 Re | ṁ D_h/(S μ̄), μ̄는 두 절점 점성 계수 평균 |
| 습공기의 미량 기체·물방울 | 공통 습공기 영역에 없어서 넣지 않음 |

## 범위 밖

- Pipe Bend (G), (MA): 내부 체적 (p_I, T_I)과 열 저장이 있어 관 작업 501에서 한다.
- 접합부 (T/Y/Cross (MA)): `.ssc`를 받은 뒤 (500j).

## 벤치마크 (`benchmarks/lib_fluid_systems/bench_gas_moist_air_fittings.jl`)

- G1: 사인 압력 입구 (320 K) → 유량 센서 → 부드러운 엘보 90° → 꺾인 엘보 45° → 출구 (1.2e5 Pa, 320 K). 역류를 지난다.
- M1: 사인 압력 입구 (320 K, x_w 0.01) → 유량 센서 → 일정 계수 국부 저항 → 부드러운 엘보 60° → 표 국부 저항 → 출구.
- 모든 포트 면적이 같고 두 저장조 온도가 같다. 그러면 절점의 전엔탈피가 모두 같아 독립 기준해 (전엔탈피 보존 + 이분법)가 정확하다.
  온도가 다르면 작은 유량에서 대류 문턱·열전도 항이 기준해와 어긋난다 (모델 성질).
- Simscape 비교: `benchmarks/matlab/simscape_lib_fluid_systems_gas_moist_air_fittings.m` (PC 큐).

## 단위 시험 (`packages/NuriNetwork/test/lib_fluid_systems/gas_moist_air_fittings.jl`)

1. 매개변수 검사와 손실 계수. 2. 부품 야코비안과 중심 차분 (정방향, 역방향, 거의 0). 3. 정상 유량과 독립 기준해 (G1, M1 × 정방향, 역방향).
