# 500b — 열액체 이음 3개 (Local Resistance, Elbow, Area Change (TL))

작업 500의 등온 액체 이음 손실 식에 열액체 포트 (압력, 온도)와 에너지 식을 붙인다. 규칙은 [docs/lanes/README.md](../lanes/README.md)를 따른다.

## 식의 출처

`.ssc` 원본은 아직 없다 (2026-12-17). MathWorks 문서 (R2026a)의 식을 쓴다. 손실 식은 IL 블록과 같고
ρ̄, ν̄는 두 포트 물성의 산술 평균이다. 이음은 단열이고 일이 없다 (Φ_A + Φ_B = 0).

## 블록

| Simscape 블록 | Nuri 타입 | 내부 미지수 | 상태 |
|---|---|---|---|
| Local Resistance (TL) | `LocalResistanceTL` | ṁ, Φ_A, Φ_B, u_I, T_cA, T_cB | 없음 |
| Elbow (TL) | `ElbowTL` | 같음 | 없음 |
| Area Change (TL) | `AreaChangeTL` | 같음 | 없음 |

- 타입은 IL 법칙 구조체 (`LocalResistanceIL`, `ElbowIL`, `AreaChangeIL`)를 그대로 감싼다. 키워드는 IL과 같다.
- 포트 대류 (풍상 온도, Φ = ṁ⁺u_in − ṁ⁻u_I + ṁp/ρ)는 열액체 2포트 정상 부품과 같은 공통 식을 쓴다. 포트 면적은 A, B마다 따로다.
- 유량 법칙: 일정 계수 국부 저항과 엘보는 명시 꼴 ṁ − ṁ(Δp), 표 국부 저항과 단면 변화는 암시 꼴 Δp − Δp(ṁ)이다.
- 물성 이중수는 유효 범위 [p_min, p_max], [T_min, T_max]로 자른다. Newton 시도점의 음의 밀도만 막는다.
- 암시 꼴은 ṁ = 0 근처 기울기가 작다. 그래서 Newton 걸음의 새 |ṁ|을 max(2|ṁ|, S√(2ρ|Δp|), ṁ_c)로 자른다. 해는 바뀌지 않는다.

## 확인 대기 (.ssc로 대조)

| 항목 | 지금 쓰는 식 |
|---|---|
| 평균 밀도·점성 | 두 포트 물성의 산술 평균 |
| 에너지 식 | 단열, Φ_A + Φ_B = 0 (내부 에너지 u_I는 평균 포트 상태) |
| 손실 식 | 작업 500의 확인 대기 항목과 같다 |

## 범위 밖

- Pipe Bend (TL)는 관처럼 열 저장이 있어 작업 501 (관)에서 한다.
- 접합부 (T/Y/Cross)는 `.ssc`를 받은 뒤 (500j).

## 벤치마크 (`benchmarks/lib_fluid_systems/bench_tl_fittings.jl`)

- T1: 사인 압력 입구 (330 K, 0.5~5.5 bar) → 유량 센서 → 일정 계수 국부 저항 → 부드러운 엘보 → 급격 확대 → 점진 축소 (60°)
  → 꺾인 엘보 → 표 국부 저항 → 출구 (2 bar, 300 K). 역류를 지난다. 상태가 없다. 출력: ṁ, Φ, n2·n4·n6의 p, T.
- 물성: 기본 물 표 (`water_thermal_liquid()`).
- 독립 기준해 (`tl_fittings_fixtures.jl`): 문서 식을 따로 쓴 코드. 풍상 저장조의 엔탈피 h = u + p/ρ를 보존하며 사슬을 걷고 ṁ을 이분법으로 푼다.
- Simscape 비교: `benchmarks/matlab/simscape_lib_fluid_systems_tl_fittings.m` (PC 큐). CSV가 없으면 건너뛴다.

## 단위 시험 (`packages/NuriNetwork/test/lib_fluid_systems/tl_fittings.jl`)

1. 부품 야코비안과 중심 차분 (6개 설정 × 정방향, 역방향, 층류). 2. 에너지 보존 Φ_A + Φ_B = 0. 3. 정상 유량과 독립 기준해 (정방향 2, 역방향 1, rtol 1e-12).
