# 406 보고서

## 구현한 것

- `src/lib_fluid_valves/pressure_path_valves.jl`: `PressureControl`, `PressurePath`, `PressurePathValve` (경로마다 제어 압력과 면적).
- `src/lib_fluid_valves/pressure_path_blocks.jl`: 블록 12개.
- `test/lib_fluid_valves/pressure_path_valves_406.jl`, 벤치마크 `bench_pressure_path_valves_406.jl`.

## 테스트 결과

- 단위 시험 65개 통과.
- 벤치마크 (기준해 대비 최대 상대 오차):

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| C1 | DOPRI5 | 2.2e-5 | 4.4e-7 | 6.6e-10 |
| C1 | BDF | 1.6e-5 | 2.6e-7 | 4.2e-9 |
| C1 | NDF | 8.8e-6 | 2.2e-7 | 4.6e-9 |
| C2 | DOPRI5 | 4.4e-6 | 3.0e-7 | 4.4e-11 |
| C2 | BDF | 8.7e-7 | 8.8e-9 | 5.4e-10 |
| C2 | NDF | 9.2e-7 | 1.6e-8 | 1.7e-10 |

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 분야별 야코비안 열 비교가 1e-14에서 실패 | 그 열의 미분이 거의 0이라 상대 기준이 너무 작았다 | 절대 바닥 1e-12를 더했다 | 해결 |
| 405 `PressureControlledValve`와 틀이 겹친다 | 405를 먼저 만들었다 | 받아들임. 최적화 때 405를 경로 틀로 합친다 | 받아들임 |

## 질문

없음.
