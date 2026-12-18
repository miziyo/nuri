# 402 보고서

## 구현한 것

- `src/lib_fluid_valves/spool_valves.jl`: 경로 `ValvePath`, 경로 면적 `PathArea`, 스풀 밸브 틀 `SpoolValveIL`, `SpoolValveH`.
- `src/lib_fluid_valves/directional_valves.jl`: 방향 밸브 20개의 생성자와 `SolenoidValveIL`.
- `test/lib_fluid_valves/directional_valves_402.jl`: 단위 시험 45개.
- `benchmarks/lib_fluid_valves/`: D1, D2 모델과 독립 기준해.

## 테스트 결과

독립 기준해와의 최대 상대 오차 (rtol 1e-6, 1e-8, 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| D1 (IL) | 6.7e-7, 5.2e-9, 3.4e-11 | 1.9e-6, 4.2e-8, 5.8e-10 | 2.7e-6, 2.9e-8, 4.6e-10 |
| D2 (H) | 1.7e-6, 7.3e-9, 7.3e-11 | 3.6e-7, 5.1e-9, 1.0e-10 | 5.1e-7, 6.7e-9, 1.0e-10 |

## 명세와 다른 점

Cartridge Valve Insert 2개와 Hydraulically Operated Remote Control Valve는 405로 옮겼다 (파일럿 압력 밸브).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 4-Way A~K의 가운데 연결을 확정할 수 없음 | .ssc와 매개변수 CSV가 아직 없다 | 가정 표로 두고 매개변수 CSV로 대조 | 결정 대기 |

## 질문

없음.
