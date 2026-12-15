# 058f — 유압-기계 변환기 2개

Codex 사용량 한도 (2026-12-19까지) 동안 사용자 결정 ("그냥 너가 직접해 이 동안", 2026-12-14)에 따라 검수 에이전트가 직접 구현한다.
058d에서 나눈 묶음 7 (유압)의 마지막 두 블록이다.

## 블록

| Simscape 블록 | Nuri 타입 | 포트 순서 |
|---|---|---|
| Translational Hydro-Mechanical Converter | `TranslationalHydroMechanicalConverter` | (A, R, C) |
| Rotational Hydro-Mechanical Converter | `RotationalHydroMechanicalConverter` | (A, S, C) |

## 식

이득 G = F s, F는 피스톤 넓이 S [m²] 또는 체적 변위 D [m³/rad], s는 방향 (+1 양, −1 음)이다.
기계 상대 속도 v = e₊ − e₋ (e₊는 R 또는 S, e₋는 C)다. 포트 A로 들어가는 부피 유량 q [m³/s]는 내부 미지수다.

- 힘 (토크): C에서 양 포트로 흐르는 힘은 G p다 (병진 f = S s p, 회전 τ = D s p).
- 압축성 없음: q = G v, p = p_A. 상태가 없다.
- 압축성 있음: 체적실 압력 p (상태, 시작값 p₀)를 p_A에 둔다.
  - 변위 z (위치 또는 각도): `:calculate`이면 dz/dt = s v (상태, 시작값 z₀), `:input_signal`이면 z = s u.
  - 체적 V = max(V_dead + F z, V_dead).
  - q = (ρ/ρ₀)(p) G v + d(ρ/ρ₀)/dp V dp/dt.
- 혼합 밀도 비 (유압 체적실의 β_inst와 다른 식이다):
  - r = α/(1 − α), ρ_g0 = (p₀ + p_atm)/(287.04 · 293.15), p_abs = p + p_atm
  - N = r ρ_g0/ρ + 1, M = r (p_atm/p_abs)^(1/k) + exp(−p/β)
  - ρ/ρ₀ = N/M, d(ρ/ρ₀)/dp = N (r/(k p_atm) (p_atm/p_abs)^(1/k + 1) + exp(−p/β)/β)/M²
  - p_abs가 1 Pa 아래이면 1 Pa에서 계산한다.

## 매개변수 (기본값은 Simscape와 같음)

- 병진: `piston_area_m2` 5e-4, `orientation` `:positive`, `compressibility` false, `displacement_spec` `:calculate`, `initial_position_m` 0, `dead_volume_m3` 1e-4, `specific_heat_ratio` 1.4, `initial_pressure_Pa` 0.
- 회전: `displacement_m3_rad` 1.2e-4, `rotation_spec`, `initial_angle_rad`, 나머지는 병진과 같다.
- 검사: S 또는 D > 0. 압축성이면 V_dead > 0, k ≥ 1, p₀ > −1 atm, `:calculate`이면 z₀ ≥ 0. 압축성이 없으면 체적실 매개변수와 변위 방식을 쓰지 않고 검사하지 않는다.
- 사례 파일 키: `area`/`D`, `or`, `compressibility`, `displacement_spec`/`rotation_spec`, `init_pos`/`initial_angle`, `V_dead`, `k_sh`, `initial_pressure`.

## 범위 밖 (옵션 목록 ⑬과 같음)

- 압력 범위 검사 (`range_error`)의 경고 모드.

## 벤치마크

- H4 (병진): 압력 원천 → 유량 센서 → 고정 조임 (Reynolds) → 변환기 a (압축성, 위치 계산, 양 방향). 변환기 b (압축성 없음, 음 방향)는 체적실 n3에 붙고 n3는 저항으로 상수 압력 원천 1e6 Pa에 연결된다. 두 변환기가 질량 (스프링, 감쇠기)을 함께 민다.
- H5 (회전): 변환기 a (압축성, 각도 계산, 음 방향, 시작 압력 1e5 Pa), b (압축성, 입력 각도, 시작 압력 2e6 Pa), c (압축성 없음)가 축 (관성, 스프링, 감쇠기)을 함께 돌린다.
- 기준: MATLAB ode89 독립 기준해 (`hydraulic_reference.m`, RelTol 1e-13, 밀도 비의 압력 미분은 복소 단계 미분)와 같은 블록의 Simscape 모델 (`simscape_hydraulic.m`, ode15s RelTol 1e-10).
- 한계: 측정값의 4배를 유효 숫자 1개로 올린 값.

## 단위 테스트 (`packages/NuriNetwork/test/hydraulic_converters.jl`)

1. 매개변수 검사, 상태와 입력 개수, 포트 영역.
2. 밀도 비의 식과 중심 차분 미분, α = 0이면 exp(p/β).
3. 압축성 없는 변환기의 닫힌 식: 상수 압력이 질량 (관성)을 밀면 v = s F P t/m, q = F² P t/m (두 방향).
4. 막힌 압축성 변환기의 질량 보존 (ρ/ρ₀) V = 일정 (병진 두 방향, 회전).
5. 입력 변위: 축이 멈추면 압력 불변, 축이 돌면 dp/dt = −(ρ/ρ₀) G v/(d(ρ/ρ₀)/dp V(u)).
6. H4, H5 독립 기준해 (BDF rtol 1e-10).
7. 사례 파일 H4, H5가 API와 같은 결과, 잘못된 값의 오류.
