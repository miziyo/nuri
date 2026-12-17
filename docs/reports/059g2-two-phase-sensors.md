# 059g2 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/two_phase_property_sensors.jl`: `SaturationPropertiesSensor2P`, `ThermodynamicPropertiesSensor2P`, `TransportPropertiesSensor2P`, `VaporQualitySensor2P`, 포화 압력 역조회 `two_phase_saturation_pressures`, 기공률 `two_phase_void_fraction`.
- `packages/NuriNetwork/src/NuriNetwork.jl`: include와 export.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 4개, 선택 문자열 (`energy_measure`, `density_measure`, `vapor_fraction_spec`), 포화 센서의 논리값 `pressure_measure`.
- `packages/NuriNetwork/test/two_phase_sensors.jl`: 6묶음.
- `examples/system/two_phase_sensors.toml` (TP3).
- `benchmarks/bench_two_phase_sensors.jl`, `benchmarks/two_phase_basic_fixtures.jl` (P2, TP3, 센서 묶음, 한계).
- `benchmarks/matlab/two_phase_basic_models.m` (P2, TP3, 센서 묶음 `property_sensor_blocks`), `two_phase_basic_reference.m` (TP3 센서 값).
- `benchmarks/data/`: Simscape 기록 P2, TP3, 기준해 TP3.

## 테스트 결과

(전체 시험 뒤에 채운다.)

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| Simscape 포트 수가 늦게 바뀜 | 포트 그림 갱신 지연 | 매개변수를 블록을 더할 때 넘김 | 해결 |
| 기준해 색인 오류 | 반복 변수 `k` 덮어씀 | 이름을 `row`로 바꿈 | 해결 |
| 사례 파일의 `pressure_measure` 오류 | 다른 블록에서 선택 문자열 | 포화 센서는 논리값으로 처리 | 해결 |
| 임계압력 위 시험 | 저장조 압력 자름 | 막은 체적실로 시험 | 해결 |
| 포화 압력 범위 검사 | 범위 검사 묶음 | 옵션 목록 ⑰ | 받아들임 |

자세한 내용은 `docs/problems/059g2-two-phase-sensors.md`에 있다.

## 질문

없음.
