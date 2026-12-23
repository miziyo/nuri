# 503e 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/centrifugal_pump.jl`: 곡선 (`centrifugal_pump_curve`), Δp·토크
  (`centrifugal_pump_pressure_torque`), `CentrifugalPumpIL`, `CentrifugalPumpTL`.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/centrifugal_pump.jl` (탐침 기록 19개 재현, 매개변수, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/centrifugal_pump_fixtures.jl`, `bench_centrifugal_pump.jl` (C1–C4, 36개).
- MATLAB: 탐침 `simscape_lib_fluid_systems_centrifugal_pump_probe.m` (PC 작성, CSV 19개), 동적 기록
  `simscape_lib_fluid_systems_centrifugal_pump.m` (PC 큐).

## 테스트 결과

곡선 함수는 Simscape 탐침 기록 19개 (IL 16, TL 3)의 Δp와 토크를 1.3e-12 이하로 재현한다.
기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| C1 | 2.7e-7, 2.3e-9, 1.7e-11 | 5.2e-6, 9.8e-8, 2.3e-9 | 7.2e-6, 9.9e-8, 2.2e-9 |
| C2 | 1.1e-6, 1.8e-7, 2.5e-9 | 3.7e-6, 1.3e-7, 2.9e-9 | 6.1e-6, 1.6e-7, 2.5e-9 |
| C3 | 1.5e-5, 8.7e-7, 1.1e-8 | 1.0e-5, 5.7e-8, 1.9e-9 | 4.1e-6, 7.3e-8, 1.2e-9 |
| C4 | 2.0e-7, 1.7e-9, 3.9e-11 | 3.6e-6, 7.1e-8, 1.6e-9 | 5.0e-6, 6.7e-8, 1.5e-9 |

Simscape 기록과의 차이 (rtol 1e-10, DOPRI5 / BDF / NDF): C1 4.2e-10 / 2.3e-9 / 2.3e-9, C2 2.5e-9 / 2.9e-9 / 2.5e-9,
C3 1.1e-8 / 1.6e-9 / 1.7e-9, C4 3.6e-10 / 1.6e-9 / 1.5e-9. C3 DOPRI5 값은 기준해 차이 (1.08e-8)와 같아 풀이 오차다.
C4 T_b 절대 차이는 1.5e-12 K 이하.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 체적실을 둔 IL 기준해가 역류 구간에 들어감 | 곡선이 Q ≤ 0에서 평평해 역류하면 ṁ이 정해지지 않음 (Simscape도 같음) | 시험 회로에서 체적실을 뺌 | 우회 |
| TL 회로에서 같은 저장조로 돌아오는 고리가 T_b를 60 K 올리고 Newton이 멈춤 | 모델 설정 문제. 고리에 부피가 없고 저장조로 드나드는 알짜 유량이 0이라, 펌프 일 P = ṁΔp/ρ가 저장조 포트의 열전도 (G ≈ 1.3e-5 kg/s)로만 빠진다. 정상 상태 ΔT = P/(G c_v)이고, C4 (P ≈ 200 W)에서는 수천 K가 되어 물성 표를 벗어난다. 낮은 속도 재현 (ω 5, 10 rad/s)에서 측정 ΔT가 이 식과 4e-4 안에서 맞아 공통 코드의 에너지 수지는 맞다 | 흐름 저항을 다른 저장조로 보냄 | 해결 (공통 코드 수정 없음) |
