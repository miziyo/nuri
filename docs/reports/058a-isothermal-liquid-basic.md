# 058a 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`: 분야 `IsothermalLiquid` (절대 압력 [Pa], 질량 유량 [kg/s], 공칭 101325 Pa).
- `packages/NuriNetwork/src/isothermal_liquid_properties.jl`: 물성 `IsothermalLiquidFluid`, 밀도와 dρ/dp, 물성 블록 `IsothermalLiquidPropertiesIL`, 분야 매개변수 연결.
- `packages/NuriNetwork/src/isothermal_liquid_elements.jl`: Reservoir, Cap, Infinite Flow Resistance, Laminar Leakage, Flow Resistance, Local Restriction, Constant Volume Chamber.
- `packages/NuriNetwork/src/isothermal_liquid_sources_sensors.jl`: Pressure Source, Flow Rate Source, Pressure Sensor, Flow Rate Sensor.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 12개와 선택 값 키.
- `packages/NuriNetwork/test/isothermal_liquid_basic.jl`: 단위 테스트 7묶음 87개.
- `benchmarks/isothermal_liquid_basic_fixtures.jl`, `benchmarks/bench_isothermal_liquid_basic.jl`: 시험 모델 I1, I2와 한계.
- `benchmarks/matlab/isothermal_liquid_basic_models.m`, `isothermal_liquid_basic_reference.m`, `simscape_isothermal_liquid_basic.m`: 모델 정의, 독립 기준해, Simscape 모델.
- `benchmarks/data/isothermal_liquid_basic_reference_I1.csv`, `_I2.csv`, `simscape_isothermal_liquid_basic_I1.csv`, `_I2.csv`.
- `examples/system/isothermal_liquid_basic.toml`: I2 사례.

## 테스트 결과

- 단위 테스트 (따로 실행): 87개 통과. 정리 규칙 3,520개 통과.
- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (107,468개, 정리 규칙 3,520개). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (3,879개). 057f 벤치마크 출력과 비교해 지운 줄 0, 더한 줄 19 (새 `ISOTHERMAL_LIQUID_BASIC` 18줄과 새 예제 구조 줄 1).
- rtol 1e-6, 1e-8, 1e-10의 기준해 상대 오차와 rtol 1e-10의 Simscape 차이:

| 모델 | 방법 | 1e-6 | 1e-8 | 1e-10 | Simscape |
|---|---|---|---|---|---|
| I1 | DOPRI5 | 1.3e-5 | 1.7e-7 | 1.4e-9 | 2.1e-9 |
| I1 | BDF | 2.4e-6 | 7.4e-8 | 1.3e-9 | 7.7e-10 |
| I1 | NDF | 2.2e-6 | 2.4e-8 | 1.2e-9 | 6.0e-10 |
| I2 | DOPRI5 | 5.8e-5 | 1.2e-6 | 4.1e-9 | 4.3e-9 |
| I2 | BDF | 3.2e-6 | 6.9e-8 | 1.6e-9 | 1.1e-9 |
| I2 | NDF | 3.3e-6 | 5.1e-8 | 1.6e-9 | 8.8e-10 |

- 허용 오차 100배마다 오차가 약 20~100배 줄어든다. rtol 1e-10에서 남은 오차 1e-9는 기준해와 Simscape 사이의 차이 (1.9e-9)와 같은 크기다.
- 체적실 질량 보존: 2.9e-12 kg (들어간 질량 0.01 kg).
- Simscape 모델은 블록을 거꾸로 추가해도 결과 차이 0, 경고 없음.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Simulink 라이선스 오류 5006 | MathWorks 서비스 재시작 뒤 이전 MATLAB 세션이 서비스와 연결을 잃음 | 사용자가 MATLAB을 다시 시작, MCP 세션을 새로 받음 | 해결 |
| CLI와 API 결과가 `==`로 다름 | 블록 추가 순서 차이 | fixture와 예제의 블록 순서를 맞춤 | 해결 |
| 논리 매개변수에 'on'을 넣자 경고 | 이 블록들은 'true'/'false'를 받음 | 'true'로 고침 | 해결 |
| p < p_min 오류가 없음 | Simscape 기본 설정은 멈추고 Nuri는 계속 계산 | ROADMAP 옵션 목록 ⑫ | 받아들임 |

자세한 내용은 `docs/problems/058a-isothermal-liquid-basic.md`에 있다.

## 질문

없음.
