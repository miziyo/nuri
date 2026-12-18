# 400 — 오리피스 13개 (IL 4개, Hydraulics 9개)

작업 폴더 `lib_fluid_valves`의 첫 작업이다. 밸브 블록이 함께 쓸 면적 식과 압력-유량 식을 만들고, 오리피스 블록을 만든다.

## 식의 출처

- 이 작업의 식은 Simscape 문서에 실린 식 (블록 참조 페이지)을 기억으로 다시 쓴 것이다.
  클라우드에서 mathworks.com이 막혀 있고, PC의 `.ssc` 복사 (`export_ssc_sources()`)가 아직 클라우드에 오지 않았다.
- `.ssc`가 오면 식을 대조하고, 다르면 고친다. 대조 대상은 아래 "확인 대기"에 적는다.
- Simscape 대화 상자 매개변수 이름은 PC 큐 `lib_fluid_valves_block_parameters()`가 CSV로 만든다. 그 뒤 Simscape 비교 스크립트를 쓴다.

## 공통 식 (`src/lib_fluid_valves/`)

- `valve_opening.jl`: 매끈한 열림 비 λ_s = 1/2 + 1/2 √(λ² + (f/4)²) − 1/2 √((λ − 1)² + (f/4)²), 선형 면적,
  둥근 구멍 활꼴 면적 n d²/8 (θ − sin θ), 두 원 겹침 면적, 1차원·2차원 표 보간 (`:linear`, `:nearest` 외삽).
- `liquid_orifice_flow.jl`: IL 질량 유량 ṁ = C_d S √(2ρ̄/(λ(1 − r²))) Δp/(Δp² + Δp_c²)^(1/4) (Local Restriction (IL)과 같은 식),
  H 부피 유량 q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^(1/4), p_cr = ρ/2 (Re_cr ν/(C_d D_H))².
- `valve_flow_paths.jl`: 여러 포트 밸브의 경로 흐름 도우미 `add_path_flow!` (다음 작업에서 쓴다).

## 블록

| Simscape 블록 | Nuri 타입 | 면적 또는 유량 식 |
|---|---|---|
| Orifice (IL) | `OrificeIL` | 고정 S, 또는 위치 입력의 선형 면적, 면적 표, 유량 표 q(h, Δp) |
| Spool Orifice (IL) | `SpoolOrificeIL` | 둥근 구멍 n개 활꼴 면적, 또는 직사각형 슬롯 |
| Variable Overlapping Orifice (IL) | `VariableOverlappingOrificeIL` | 슬리브 구멍과 스풀 구멍 (지름 d₁, d₂)의 겹침 면적 |
| Annular Leakage (IL) | `AnnularLeakageIL` | 동심 고리 층류 G (1 + 1.5 ε²) Δp/(ν L) |
| Fixed Orifice | `FixedOrificeH` | 고정 S |
| Variable Orifice | `VariableOrificeH` | 최대 면적과 열림 (h_max에서 자름), 면적 표, 유량 표 |
| Fixed Orifice Empirical | `FixedOrificeEmpiricalH` | q = T(Δp) |
| Fixed Orifice with Fluid Inertia | `FixedOrificeWithFluidInertiaH` | Δp = p_o(q) + (ρL/S) dq/dt, p_o는 오리피스 식의 닫힌 역함수 |
| Annular Orifice | `AnnularOrificeH` | q = π R c³ (1 + 1.5 ε²)/(6 μ L) Δp |
| Journal Bearing Pressure-Fed | `JournalBearingPressureFedH` | 홈 양쪽 랜드 두 개의 좁은 고리 틈 |
| Orifice with Variable Area Round Holes | `OrificeVariableAreaRoundHolesH` | n 활꼴 면적 + S_leak |
| Orifice with Variable Area Slot | `OrificeVariableAreaSlotH` | b max(h, 0) + S_leak |
| Variable Orifice Between Round Holes | `VariableOrificeBetweenRoundHolesH` | 같은 지름 두 원의 겹침 + S_leak |

## 시험 모델

- 단위 시험 (`test/lib_fluid_valves/orifices_400.jl`): 블록마다 시험 파일에 따로 쓴 식과 비교 (rtol 1e-12), 야코비안 중앙 차분 비교, 매개변수 오류.
- V1 (IL): 압력 원천 → 유량 센서 → Orifice (IL) → 체적실 → Spool, Overlapping, Annular → 저장조. 입력 4개 (사인).
- V2 (H): 압력 원천 → Fixed Orifice with Fluid Inertia → 체적실 → Variable Orifice, Slot, Annular → 접지. 입력 3개 (사인).
- 기준해: `orifices_400_fixtures.jl`에 손으로 다시 쓴 상태 방정식을 DOPRI5 (rtol 1e-12)로 푼다.

## 확인 대기 (.ssc 대조)

- Annular Leakage (IL)와 Journal Bearing Pressure-Fed의 식 (편심 보정, 베어링 랜드 모델).
- Variable Orifice (H)의 최대 열림에서 자르는지, Variable Overlapping Orifice (IL)의 겹침 정의.
- IL 가변 오리피스의 매끈하게 하는 식과 기본값.

## 범위 밖

- CLI 등록: 공통 `register_network_component!` PR이 병합된 뒤에 한다 (코디네이터 공지 2026-12-17).
