# 509 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/fluid_junctions.jl`: TJunctionIL (Crane, Custom, Constant). 내부 미지수 ṁ_A, ṁ_B, ṁ_C, p_I, 상태 K_A, K_B, K_C, 감시 함수 6개 (ṁ_X ∓ ṁ_0).
- `benchmarks/lib_fluid_systems/fluid_junctions_fixtures.jl`, `bench_fluid_junctions.jl`: 탐침 회로, 독립 기준해, Simscape 탐침 비교.
- `packages/NuriNetwork/test/lib_fluid_systems/fluid_junctions.jl`: 매개변수, 모드 판정, 야코비안, 정상 압력차 (시험 32개).
- `benchmarks/data/probe_509_*.csv`, `benchmarks/matlab/probe_509_junctions.m`: PC 탐침 기록 (PR #184의 커밋).

## 테스트 결과

- Simscape 탐침 (6 모드 × 흐름 비 5 × 1, 0.01 kg/s): Custom 난류 1.3e-11, 층류 8.4e-8; Crane 1.6e-11, 8.4e-8; Constant 4.2e-9, 3.6e-4.
  상수 계수 층류 점은 Δp가 1e-3 Pa 정도라 Simscape 절대 허용 오차가 오차를 정한다.
- 모드 전환 계단 (A에서 나뉨 → C에서 나뉨): 8.7e-6 (계단 직후 크기 33.6 Pa 기준).
- 독립 기준해 (고정점 반복): 3.9e-9.

## 명세와 다른 점

- Rennels, 관성 항, 영역 TL·MA, Y·Cross는 다음 묶음 (509b, 509c).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 0.01 kg/s 점이 Simscape와 최대 18배 다름 | 모드 문턱을 문서의 ṁ_th (Re_c)로 둬 작은 유량이 정체 (K = 1)로 남음 | 모드 문턱은 Re_0 (10)의 유량으로 둠 | 해결 |
| Rennels 계수 ±0.003 차이 | 흐름 비 포화의 매끄럽게 하기 식을 모름 | 509b로 미룸 | 결정 대기 |

## 질문

없음.
