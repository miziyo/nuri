# 300 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/parameter_checks.jl`: 매개변수 검사와 가지 전류 조립 도우미.
- `packages/NuriNetwork/src/lib_electrical/variable_passives.jl`: `VariableCapacitor`, `VariableInductor`, `Potentiometer`.
- `packages/NuriNetwork/src/lib_electrical/nonlinear_loads.jl`: `ConstantCurrentLoad`, `ConstantPowerLoad`, `Varistor`.
- `packages/NuriNetwork/src/lib_electrical/incandescent_lamp.jl`: `IncandescentLamp`.
- `packages/NuriNetwork/src/lib_electrical/case_registry_300.jl`: 케이스 파일 type 7개 등록.
- `benchmarks/lib_electrical/passives_fixtures.jl`, `bench_passives.jl`: 시험 모델 P1~P8과 기준해.
- `packages/NuriNetwork/test/lib_electrical/passives.jl`: 포트, 매개변수 검사, 전류 식, 케이스 파일 경로.
- `examples/lib_electrical/potentiometer_ramp.toml`: CLI 예제 (P3).
- `benchmarks/matlab/lib_electrical_block_parameters.m`: PC에서 ee_lib, batt_lib 매개변수 표를 쓴다 (큐에 올림).
- Resistor, Capacitor, Inductor는 Foundation 부품과 같은 식이라 새 코드 없이 세었다.

## 테스트 결과

`julia --project=. test/run_changed.jl` (작업 폴더 시험, 벤치마크, 정리 규칙). 기준해 상대 오차 (rtol 1e-10):

| 모델 | DOPRI5 | BDF |
|---|---|---|
| P1 | 0 수준 (1e-14 이하) | 1e-14 이하 |
| P2 | 1.5e-14 | 1.0e-15 |
| P3 | 7.8e-15 | 2.2e-16 |
| P4~P7 | 3e-16 이하 | 3e-16 이하 |
| P8 | 1.8e-10 | 5.3e-10 |

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| `.ssc` 원본 없음 | PC가 아직 복사하지 않았고 mathworks.com이 막혀 있다 | 문서 식으로 구현, 매개변수 표를 PC 큐에 올림 | 결정 대기 |
| Simscape 비교 CSV 없음 | 비교 스크립트는 매개변수 표를 받은 뒤 쓴다 | 비교 시험은 CSV가 생길 때까지 건너뛴다 | 우회 |
| CLI 부품 표가 공통 파일의 const 하나 | 작업 폴더 4개가 같은 표를 고치면 충돌한다 | 공통 PR #18 `register_network_component!` | 해결 |

## 질문

없음
