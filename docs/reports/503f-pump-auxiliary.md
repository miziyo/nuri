# 503f 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/pump_auxiliary.jl`: `SwashPlate`, `ValvePlateOrificeIL`.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/pump_auxiliary.jl` (탐침 기록 7개 재현, 매개변수, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/pump_auxiliary_fixtures.jl`, `bench_pump_auxiliary.jl` (S1, S2, V1, V2).
- MATLAB: 탐침 스크립트 (PC 작성), 동적 기록 `simscape_lib_fluid_systems_pump_auxiliary.m` (PC 큐).

## 테스트 결과

탐침 재현: 사판 v_P, F_A, τ 1.3e-14 이하, 판 각도 4e-13. 오리피스 면적 3.1e-9, ṁ 4.6e-9
(작은 면적 근처 acos z − z√(1 − z²)의 자리 잃음).
기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| S1 | 1.2e-6, 1.5e-8, 1.2e-10 | 1.3e-5, 2.5e-7, 5.5e-9 | 1.9e-5, 2.0e-7, 5.6e-9 |
| S2 | 3.7e-6, 5.4e-8, 1.7e-9 | 9.6e-5, 2.0e-6, 5.2e-8 | 8.8e-5, 2.0e-6, 5.1e-8 |
| V1 | 5.2e-7, 5.2e-9, 5.2e-11 | 5.6e-8, 3.4e-10, 6.6e-12 | 3.7e-7, 4.3e-10, 5.0e-12 |
| V2 | 5.2e-7, 5.2e-9, 5.2e-11 | 2.9e-8, 3.6e-10, 3.3e-12 | 5.1e-7, 3.9e-10, 1.2e-11 |

Simscape 기록과의 차이 (rtol 1e-10, DOPRI5 / BDF / NDF): S1 1.6e-8 / 1.9e-8 / 1.9e-8, S2 1.2e-8 / 6.2e-8 / 6.2e-8,
V1 5.2e-11 / 6.2e-12 / 4.6e-12, V2 5.2e-11 / 2.9e-12 / 1.3e-11. 사판 힘·속도 부호도 Simscape와 같다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| MATLAB 스크립트가 "인덱스가 배열 경계를 초과" 오류 | set_initials가 남는 시작값 변수가 없을 때 빈 배열로 반복 | PC가 반복문을 고침 | 해결 |
