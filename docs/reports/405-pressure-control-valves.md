# 405 보고서

## 구현한 것

- `src/lib_fluid_valves/pressure_control_valves.jl`: `PressureOpeningArea`, `PressureControlledValve` (제어 압력, 면적, 야코비안, 열림 동역학).
- `src/lib_fluid_valves/pressure_control_blocks.jl`: 블록 22개.
- `test/lib_fluid_valves/pressure_control_valves_405.jl`.
- `benchmarks/lib_fluid_valves/bench_pressure_control_valves_405.jl`, `pressure_control_valves_405_fixtures.jl`.

## 테스트 결과

- 단위 시험 103개 통과. IL 릴리프 망 정상 압력 5.039 MPa (설정 5 MPa, 추정 5.04 MPa).
- 벤치마크 (기준해 대비 최대 상대 오차):

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| P1 | DOPRI5 | 3.5e-6 | 2.1e-7 | 1.2e-10 |
| P1 | BDF | 8.4e-6 | 1.3e-7 | 3.0e-9 |
| P1 | NDF | 1.3e-5 | 1.2e-7 | 3.2e-9 |
| P2 | DOPRI5 | 5.1e-7 | 3.8e-9 | 2.5e-11 |
| P2 | BDF | 4.6e-7 | 3.5e-8 | 5.8e-10 |
| P2 | NDF | 1.2e-6 | 2.4e-8 | 7.5e-10 |

## 명세와 다른 점

- 3방향 감압, 카운터밸런스 등은 406으로 옮겼다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 면적이 압력의 함수라 야코비안에 ∂ṁ/∂S가 필요 | 유량 함수가 면적 미분을 주지 않는다 | 면적 중앙 차분 (상대 1e-6) | 받아들임 |
| 분야별 밸브의 ∂/∂S | 국부 조임은 내부 미지수가 있는 부품이다 | 잔차를 S ± δ로 두 번 더 평가 (임시 벡터) | 받아들임 (최적화 대상) |

## 질문

없음.
