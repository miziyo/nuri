# 103i. 구조: 하중을 받은 상태에서 흔들리는 응답: 보고서

## 구현한 것

- `packages/NuriSolid3D/src/harmonic.jl`: `solve_harmonic(...; loaded_state)`, `overloaded_contact_share`.
- `harmonic_case.jl`: 케이스 파일의 `steady = true`, `load_stress`, 조립품의 접촉, 마찰, 볼트.
- `assembly.jl`의 `with_loads`: 이음의 상태를 그대로 두고 하중만 바꾼 조립품.
- `modal_case.jl`의 `assembly_state!`: 진동수와 응답 케이스가 이음의 상태를 같은 함수로 구한다.
- 예제 `examples/solid3d/plate_hole_pushed_shake.toml`, `examples/solid3d/bolted_plates_shake.toml`. 시험 `test/loaded_harmonic_test.jl`. 벤치마크 `benchmarks/bench_solid3d_loaded_harmonic.jl`.

방법:

- 일정한 하중의 정적 해 u₀를 먼저 구한다. 흔들리는 몫은 작다고 보고, u₀에서의 접선 강성으로 모드와 정적 몫을 구한다.
- 응력의 크기는 흔들리는 몫의 von Mises 값이다. 변형된 상태에서 δS = C : sym(Fᵀ ∇u)이다. 일정한 몫은 더하지 않고 따로 알린다.
- 조립품은 볼트를 조이고 일정한 하중을 준 접촉 해에서 밀고 있는 자리만 잇는다. 마찰 접촉은 미끄러지지 않고 버틴다고 본다.
- 그 가정이 맞는지 가장 크게 흔들리는 진동수에서 확인한다. 흔들리는 압력이 누르는 압력보다 크거나, 마찰의 한도를 넘는 넓이가 10 %를 넘으면 경고한다.

## 테스트 결과

`julia --project=. benchmarks/bench_solid3d_loaded_harmonic.jl`:

| 벤치마크 | 결과 |
|---|---|
| V1 1.05배로 늘인 막대: 끝 변위의 최대 오차, h = 100, 50, 25 mm | 1.4e-1, 3.5e-3, 2.4e-4 (격자의 오차만: 관측 차수 5.21, 4.01) |
| V1 최대 응력의 오차 | 5.2e-4 |
| V2 100 MPa로 누른 판, 400, 683, 1500, 2720 Hz: 복소 변위의 차이 | 9.3e-4, 1.7e-2, 1.2e-3, 3.1e-3 |
| V2 크기의 차이 | 9.3e-4, 3.4e-4, 1.2e-3, 3.1e-3 |
| V3 눌러 맞댄 막대: 첫 공진의 크기, 진동수의 오차 | 3.2e-3, −1.3e-3 |
| V3 이음을 넘는 비율, 한계의 0.9배와 1.1배 | 0, 1 |

- V2의 첫 공진은 683 Hz다. 누르지 않으면 789 Hz다.
- V3의 오차는 접촉의 스프링 때문이다. 스프링이 막대를 0.25 % 무르게 한다.

| 시험 | 결과 |
|---|---|
| NuriSolid3D 시험 | 통과 (3207. 이 가운데 새 시험이 25개다) |
| 구조 벤치마크 (`bench_solid3d`, `_buckling`, `_modal`, `_harmonic`, `_contact`, `_assembly`, `_bolt`) | 통과 (62, 15, 13, 8, 20, 5, 8) |
| 정리 규칙 (`test/cleanup.jl`) | 통과 |

예제 `bolted_plates_shake.toml`: 첫 공진 524 Hz, 1 N으로 흔들 때 끝이 0.038 mm 움직인다. 100 N이면 접촉 전체가 버티지 못한다고 경고한다.

## 명세와 다른 점

없음.

## 겪은 문제

없음.

`bench_solid3d_defeaturing`은 돌리지 않았다. 이 작업은 그 코드를 바꾸지 않았다.

## 알려진 한계

- 조립품에서는 일정한 하중이 만든 응력의 효과를 강성에 넣지 않는다. 진동수의 변화가 중요하면 부품 하나로 합쳐서 푼다.
- 흔들리는 동안 접촉이 떨어지거나 미끄러지면 결과가 맞지 않는다. 경고만 한다. 경고는 응답이 가장 큰 진동수 하나에서 확인한다.
- 볼트의 축력이 흔들리는 크기는 따로 알리지 않는다.
- `[body] gravity`에 `steady = true`를 적지 않으면 흔들리는 하중으로 본다 (작업 103e의 뜻 그대로). 이때 결정 기록에 알린다.

## 질문

없음.
