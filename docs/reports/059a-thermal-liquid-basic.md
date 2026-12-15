# 059a 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`, `component_interface.jl`, `physical_network.jl`, `network_block.jl`: 영역 `ThermalLiquid`, `ThermalLiquidEnergy`와 동반 절점 (`port_node_suffixes`, `initial_internals`), 이름이 `#T`로 끝나는 절점의 거부.
- `packages/NuriNetwork/src/thermal_liquid_properties.jl`: `ThermalLiquidFluid` (표 조회, 공기 혼합, 용해), `ThermalLiquidSettingsTL`.
- `packages/NuriNetwork/src/thermal_liquid_water.jl`: IAPWS-IF97 영역 1, IAPWS 2008 점도, IAPWS 2011 열전도도와 기본 물 `water_thermal_liquid()`.
- `packages/NuriNetwork/src/thermal_liquid_convection.jl`: 포트 대류 식과 Newton 보정 한도 도구.
- `packages/NuriNetwork/src/thermal_liquid_elements.jl`: Reservoir, Cap, Infinite Flow Resistance, Flow Resistance, Local Restriction, Constant Volume Chamber (TL).
- `packages/NuriNetwork/src/thermal_liquid_sources_sensors.jl`: Pressure Source, Flow Rate Source, 센서 4개 (TL).
- `packages/NuriNetwork/src/algebraic_solve.jl`, `sparse_algebraic_solve.jl`, `component_interface.jl`: 부품별 Newton 보정 한도 `limit_newton_step!` (조밀·희소 경로), 실패하면 대수 미지수를 시작값으로 되돌림.
- `packages/NuriNetwork/test/sparse_network.jl`: 망 재구성 도구가 동반 절점을 건너뜀.
- `packages/NuriODE/src/dormand_prince.jl`: 시험 단계의 `ConvergenceError`를 걸음 거부로 처리.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 13개 (`thermal_liquid_settings_tl` 등).
- `packages/NuriNetwork/test/thermal_liquid_basic.jl`: 9묶음.
- `examples/system/thermal_liquid_basic.toml`: T1 사례 파일.
- `benchmarks/thermal_liquid_basic_fixtures.jl`, `bench_thermal_liquid_basic.jl`, `export_thermal_liquid_water.jl`: 시험 모델 T1, T2와 물 표 CSV 내보내기.
- `benchmarks/matlab/thermal_liquid_basic_models.m`, `thermal_liquid_basic_reference.m`, `simscape_thermal_liquid_basic.m`: Simscape 모델, 독립 기준해.
- `benchmarks/data/`: 기준해와 Simscape 기록 (T1, T2), `thermal_liquid_water_iapws.csv`.

## 테스트 결과

- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (108,175개, 68분). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (4,027개). 058f 벤치마크 출력과 비교해 바뀐 줄 0, 새 줄 19 (T1, T2 18줄과 구조 검사 1줄).
- 단위 테스트 `thermal_liquid_basic.jl` 9묶음 69개. 정리 규칙 3,831개 통과.

- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| T1 | 1.0e-6 / 5.1e-9 / 4.0e-11 | 5.6e-7 / 9.2e-9 / 3.5e-10 | 8.6e-7 / 7.4e-9 / 3.1e-10 |
| T2 | 7.8e-7 / 5.9e-9 / 4.3e-11 | 8.2e-7 / 5.9e-8 / 1.6e-10 | 2.9e-6 / 1.0e-8 / 1.8e-10 |

- Simscape와의 차이 (rtol 1e-10): T1 4.3e-10 이하, T2 2.1e-10 이하. Simscape 자체가 기준해와 T1 4.5e-10, T2 7.3e-11 다르다.
- IAPWS 검증점: IF97 표 5 (v, u, c_p), 점도 표 4, 열전도도 표 7과 rtol 1e-8 안 (측정 3e-9, 1.2e-9, 5e-10).
- 닫힌 식: 유동 저항 rtol 1e-10, 닫힌 체적실과 RK4 적분 p 1e-8, T 1e-10.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 포트의 위치량과 흐름량이 둘씩 | 영역 하나는 한 쌍 | 동반 절점 `#T` | 해결 |
| 기본 물 표 출처 | MathWorks 표는 저장소에 넣을 수 없음 | IAPWS 식으로 계산 (사용자 결정 A) | 해결 |
| IAPWS 표와 MathWorks 표의 차이 | 다른 상관식 | 벤치마크는 같은 표를 씀 | 받아들임 |
| 닫힌 체적실 보존 검사 실패 | 표의 β, α, ρ가 서로 맞지 않음 (Simscape도 같음) | RK4 적분과 비교 | 해결 |
| 사례 파일 결과가 API와 다름 | 블록 추가 순서 | 고정 장치 순서를 맞춤 | 해결 |
| Simscape T2 모델 오류 | 면적 범위, 핸들 순서, 열거형 이름 | 고침 | 해결 |
| Simscape T2가 AbsTol 1e-13에서 멈춤 | ode15s 오차 척도 | RelTol, AbsTol 1e-10 (기록 수렴 1e-10 확인) | 받아들임 |
| T2 시작 시각 Newton 발산 | ṁ ≈ 0에서 유량 법칙의 선형화 | 역함수 꼴, 온도 보정 한도 | 해결 |
| DOPRI5 rtol 1e-6에서 시험 단계 실패 | 큰 걸음의 단계 상태가 물리 범위 밖 | 걸음 거부, 시작값 되돌림 | 해결 |
| T2 독립 기준해가 느림 (71분) | 매 미분 계산의 유한 차분 Newton | 빠른 점검 뒤 배경 실행 | 받아들임 |
| 시험 환경에 DelimitedFiles가 없음 | 고정 장치가 `readdlm`을 썼다 | `readlines`로 CSV를 읽음 | 해결 |
| 희소·조밀 비교 시험의 재구성 도구 | 동반 절점까지 넘김 | 사용자 절점만 넘김 | 해결 |
| 희소 경로가 조밀 풀이로 넘어감 | 희소 Newton에 보정 한도가 없음, 풍상 온도 식의 행 크기 1e10 | 희소 경로에도 한도와 되돌림, 식에 상수 2G를 곱함 | 해결 |
| 정리 규칙 2개 | 조건 꼴, 공개 상수 설명 | 고침 | 해결 |

자세한 내용은 `docs/problems/059a-thermal-liquid-basic.md`에 있다.

## 질문

없음.
