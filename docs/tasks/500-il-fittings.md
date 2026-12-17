# 500 — 등온 액체 이음 4개 (Local Resistance, Elbow, Area Change, Pipe Bend (IL))

작업 폴더 `lib_fluid_systems`의 첫 작업이다. 규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

`.ssc` 원본은 아직 PC에서 복사되지 않았다 (2026-12-17). 그래서 MathWorks 문서 (R2026a, 각 블록의 참고 페이지)의 식을 쓴다.
`.ssc`가 오면 식을 대조하고, 다르면 작업 500c로 고친다. 확인할 곳은 "확인 대기" 표에 있다.

## 블록

| Simscape 블록 | Nuri 타입 | 내부 미지수 | 상태 |
|---|---|---|---|
| Local Resistance (IL) | `LocalResistanceIL` | 일정 계수: 없음, 표: ṁ | 없음 |
| Elbow (IL) | `ElbowIL` | 없음 | 없음 |
| Area Change (IL) | `AreaChangeIL` | ṁ | 없음 |
| Pipe Bend (IL) | `PipeBendIL` | 압축성 없음: ṁ, 있음: ṁ_A, ṁ_B | 압축성 있음: p_I |

식은 각 타입의 docstring에 있다. 요점:

- 이음의 질량 유량: ṁ = S √(2ρ̄/K) Δp/(Δp² + Δp_cr²)^(1/4), Δp_cr = ρ̄/2 · K (ν Re_cr/D)², ρ̄ = (ρ(p_A) + ρ(p_B))/2.
- Local Resistance: K_AB, K_BA를 tanh(3Δp/Δp_cr)로 잇는다. 표 모드는 같은 식에 K(Re)를 쓴다 (2026-12-18에 Simscape와 대조해 고침).
- Elbow: K = 30 f_T C_angle (부드러움) 또는 f_T × Crane 꺾임 표. f_T는 Crane 지름 표, C_angle = 0.0148θ − 3.9716·10⁻⁵θ² (Keller).
- Area Change: p_A − p_B = ṁ²/(2ρ̄)(1/S_B² − 1/S_A²) + K/(2ρ̄S_R²) ṁ √(ṁ² + ṁ_th²). K_c, K_e는 급격, 점진 (원뿔 각), 표 (Re) 세 모드다.
- Pipe Bend: K = C_angle f_T (Crane r/d 표). 절반마다 층류 (Re ≤ 2000) ν·64/(2d²S)·(L/2)·ṁ, 난류 (Re ≥ 4000) (f_D L/(2d) + K/2)·ṁ|ṁ|/(2ρS²), 그 사이 3차 이음. 높이 차 ρgΔz, 선택적 압축성.
- 표 조회는 선형 보간, 표 밖은 끝값 (nearest)이다. 편미분은 이중수 (`LocalDual`)로 계산한다.

## 확인 결과 (2026-12-18, .ssc와 Simscape 기록으로 대조)

표 국부 저항은 달라서 고쳤다: S √(2ρ̄/K(Re)) Δp/(Δp² + Δp_cr²)^(1/4), Δp_cr에 K(Re_cr). 나머지 세 항목은 Simscape와 같다.
표 단면 변화는 |Re| < Re₁에서 두 표의 첫 값을 직선으로 잇는다 (tanh 이음이 아니다). 아래 표는 처음 추정한 식이다.

| 항목 | 지금 쓰는 식 | 이유 |
|---|---|---|
| Local Resistance 표 모드 | Δp = K(Re)/(2ρ̄S²) ṁ √(ṁ² + ṁ_cr²), Re = ṁ D_h/(S ν ρ̄) | 문서에 Re 정의와 층류 처리가 없다 |
| Area Change의 Bernoulli 항 | ṁ²/(2ρ̄)(1/S_B² − 1/S_A²) | 문서는 S_A > S_B 꼴 (1 − R²)/S_R²만 쓴다. 두 경우에 맞는 일반 꼴을 썼다 |
| Pipe Bend의 2000 < Re < 4000 | Pipe (IL)과 같은 3u² − 2u³ 이음 | 문서에 이음 식이 없다 |
| Pipe Bend 압축성 없음의 밀도 | ρ((p_A + p_B)/2) | 문서는 ρ_I라고만 쓴다 |

## 범위 밖

- T-Junction, Y-Junction, Cross-Junction (IL)은 흐름 모드 표, 시간 상수 τ의 계수 전환, "마지막 유효값" 기억이 있어 `.ssc`를 보고 만든다 (작업 500j).
- Fluids (Hydraulics) 이음 6개는 문서 식이 그림으로만 있어 `.ssc`를 보고 만든다.
- 표 보간의 `smooth` 방법, CLI 등록 (`register_network_component!` 공통 PR 병합 뒤).

## 벤치마크 (`benchmarks/lib_fluid_systems/bench_il_fittings.jl`)

- F1: 사인 압력 입구 → 일정 계수 국부 저항 (비대칭) → 부드러운 엘보 → 급격 확대 → 압축성 없는 굽은 관 (Δz) → 점진 축소 → 꺾인 엘보 → 표 국부 저항 → 출구. 상태가 없다. 역류를 지난다.
- F2: 사인 압력 입구 → 표 단면 변화 → 체적실 → 압축성 굽은 관 (Δz < 0, 층류·전이·난류) → 엘보 → 출구. 상태 2개.
- 물성: ρ_L 870, β 2·10⁷ Pa (시간 상수를 ms로), ν 2·10⁻⁵, 공기 없음.
- 독립 기준해 (`il_fittings_fixtures.jl`): 문서 식을 따로 쓴 코드. F1은 시각마다 이분법 (Float64 한 칸), F2는 DOPRI5 rtol 1e-12.
- Simscape 비교: `benchmarks/matlab/simscape_lib_fluid_systems_il_fittings.m` (PC 큐). CSV가 없으면 건너뛴다.

## 단위 시험 (`packages/NuriNetwork/test/lib_fluid_systems/il_fittings.jl`)

1. 매개변수 검사. 2. 손실 계수의 닫힌 식 (Crane 표 보간, 각도 보정, 단면 변화 네 식). 3. 부품 야코비안과 중심 차분 (층류, 전이, 난류, 역류).
4. 정상 유량의 닫힌 식. 5. 독립 기준해 (rtol 1e-10).
