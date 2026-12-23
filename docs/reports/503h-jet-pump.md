# 503h 보고서 (IL, TL)

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/jet_pump.jl`: `JetPumpIL`, `JetPumpTL`.
- 단위 시험 `packages/NuriNetwork/test/lib_fluid_systems/jet_pump.jl` (탐침 기록 4개 392행을 지정 압력 회로로 풀어 재현, 매개변수, 기준해).
- 벤치마크 `benchmarks/lib_fluid_systems/jet_pump_fixtures.jl`, `bench_jet_pump.jl` (J1–J3 IL, J4 TL).
- MATLAB 동적 기록 `simscape_lib_fluid_systems_jet_pump.m` (PC 큐, 압력 원천 포트는 추정).

## 테스트 결과

탐침 재현 (노즐 압력 하한 행 포함): IL ṁ_A 1.1e-10, ṁ_S 6.2e-11. TL (250행) ṁ 3.4e-5, Φ 1.3e-4.
TL 차이는 Simscape 기본 물 표와 Nuri 물 표의 차이 (밀도 약 5e-5, PC 확인)다. 동적 기록 J4는 Nuri 물 표를 Simscape에 넣어 비교한다.
기준해와의 차이 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| J1 | 1.4e-6, 1.4e-8, 1.1e-10 | 4.5e-7, 4.6e-9, 3.3e-11 | 1.0e-6, 5.7e-9, 4.6e-11 |
| J2 | 7.3e-7, 1.7e-8, 5.4e-11 | 3.0e-7, 2.3e-9, 1.8e-11 | 3.4e-7, 3.8e-9, 3.5e-11 |
| J3 | 2.4e-6, 2.6e-8, 2.3e-10 | 1.1e-6, 1.9e-8, 8.6e-11 | 1.7e-6, 1.4e-8, 9.5e-11 |
| J4 | 상태 없음 (대수 해가 같음) | | |

Simscape 기록과의 차이 (rtol 1e-10, DOPRI5 / BDF / NDF): J1 2.5e-10 / 2.2e-10 / 2.1e-10, J2 1.5e-10 / 1.3e-10 / 1.4e-10.
J1, J2는 t = 0.02 s부터 흡입이 역류해 흡입 역류를 주로 확인한다. 그래서 흡입 정방향 모델 J3을 더했다. J3, J4 기록은 PC 큐 대기.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 노즐 압력 하한 행에서 틀린 해로 수렴 | 상보 조건의 부호를 반대로 둠 (하한에서 출구 잔차는 음) | min(p_N − p_min, −출구 잔차)로 고침 | 해결 |
| 큰 압력 차 행 17개가 수렴하지 않음 | 첫 반복에서 유량이 수백 kg/s로 튐 | 유량 보정량 한도 | 해결 |
