# 500b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_fittings.jl`: `LocalResistanceTL`, `ElbowTL`, `AreaChangeTL`.
- `packages/NuriNetwork/test/lib_fluid_systems/tl_fittings.jl`: 단위 시험 3묶음 (36개).
- `benchmarks/lib_fluid_systems/tl_fittings_fixtures.jl`, `bench_tl_fittings.jl`: 시험 모델 T1과 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_tl_fittings.m`: Simscape 비교 모델 (PC 큐 `lib_fluid_systems.txt`에 등록).

## 테스트 결과

`julia --project=. test/run_changed.jl origin/claude/project-thread-sdc3ys`: 단위 시험 36개 통과, 500 시험 75개 통과, 정리 규칙 통과.

독립 기준해와의 최대 상대 오차 (행마다 최대 절대 오차 / 행의 최대 크기, 온도 행은 273.15 K를 뺀 값):

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| T1 | DOPRI5, BDF, NDF | 2.0e-15 | 2.0e-15 | 2.0e-15 |

T1은 상태가 없어 시각마다 대수식만 푼다. 기준해는 포트 대류의 작은 열전도 (G ≈ 2·10⁻⁶ kg/s)를 넣지 않지만 차이는 반올림 수준이다.
Simscape 비교는 2026-12-18에 PC에서 돌렸다. T1은 5.7e-11 안에서 같다. 자세한 내용은 [문제 기록](../problems/500-fluid-fittings.md)에 있다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Newton 시도점에서 sqrt 음수 오류 | 압력 −1.3e7 Pa에서 물성표 선형 연장 밀도가 음수 | 물성 이중수를 유효 범위로 자름 (잘린 쪽 편미분 0) | 해결 |
| 시간 적분 중 Newton 200회 불수렴 | 상태가 없는 회로망은 기록 시각마다 기본 시작값 (ṁ = 0, 101325 Pa)에서 푼다. 암시 꼴 법칙은 ṁ = 0의 기울기가 작아 첫 걸음이 1e8 kg/s | 암시 꼴 이음의 ṁ 걸음 한도 (새 \|ṁ\| ≤ max(2\|ṁ\|, S√(2ρ\|Δp\|), ṁ_c)) | 해결 |
| 급격 확대 하나만 두 저장조 사이에 두면 p_A > p_B에서 해가 없음 | K_e < 1 − R²이면 정방향 압력 회복이 손실보다 큼 (IL과 같은 모델 성질) | 시험은 사슬로 함 | 받아들임 |
| 야코비안 시험의 포트 대류 행 ṁ 열 어긋남 | 해석값 1e-10, 차분 반올림 잡음 5e-10 | 시험에 행 크기 1e-7의 잡음 바닥을 더함 | 해결 |

## 질문

없음.
