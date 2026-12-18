# 060b — Multibody Interface 2개 (병진, 회전)

Simscape Foundation의 마지막 블록 2개다. 3D 기구 (NuriMultibody)의 관절과 1D 기계 회로망 (NuriNetwork)을 신호로 잇는다.
Codex 사용량 한도 동안 검수 에이전트가 직접 구현한다 (사용자 결정 2026-12-14).

## 블록

`RotationalMultibodyInterface`, `TranslationalMultibodyInterface` (NuriNetwork 부품. 새 패키지 의존성은 없다).

- 포트: R (관절의 종동 쪽), C (기준 쪽). 입력: 관절의 상대 속도 (w [rad/s] 또는 v [m/s]). 출력: 관절에 걸 토크 t [N·m] 또는 힘 f [N].
- 식: e_R − e_C = 입력 속도, 출력 = q (R에서 C로 부품을 지나는 토크 또는 힘).
- `velocity_filter_s` τ (기본 0): 0이면 입력 속도를 그대로 쓴다. 양수이면 걸러진 속도 w_f (상태, dw_f/dt = (w − w_f)/τ)를 쓴다.
  `initial_velocity_rad_s`, `initial_velocity_m_s`는 w_f(0)다.

### 거름이 필요한 경우

R에 관성이나 질량을 바로 이으면 회로망이 토크를 구할 때 dw/dt가 필요하다. 신호 입력에는 dw/dt가 없다.
Simscape (R2026a)로 확인한 것 (시험 모델: 회전 관절 막대, 관성 0.8 kg·m², 감쇠기):

- 감쇠기만 이으면 거르지 않는다. 정확한 식과 3e-9 안에서 같다.
- 관성을 바로 이으면 속도 신호를 1차로 거른다. 시간 상수는 Solver Configuration의 `FilteringTimeConstant` (기본 1e-3 s)다.
  0.002로 바꾸면 해도 τ = 0.002의 식과 같이 바뀐다.
- 거르면 1D 쪽 전체 (감쇠기 포함)가 w_f를 쓴다. w_f(0)는 관절의 시작 속도다.

Nuri는 자동으로 거르지 않는다. 거름은 해를 바꾸는 근사이므로 사용자가 정한다. τ = 0에서 관성을 바로 이으면 오류가 `velocity_filter_s`를 알려 준다.

## 범위와 제한

- 이을 수 있는 관절: 나무 관절인 `Revolute` (`torque_input`), `Prismatic` (`force_input`). 잘린 관절과 `Spherical`은 구동 입력이 없다.
- 관절 가속도를 써서 관성을 정확히 (거르지 않고) 잇는 방법은 옵션 목록으로 미룬다.

## 사례 파일

`rotational_multibody_interface`, `translational_multibody_interface` (`velocity_filter` [s], `initial_velocity`). `multibody` 블록과 `physical_network` 블록을 `[[connection]]`으로 잇는다.
예제는 `examples/multibody/cart_pendulum_interface.toml`이다. `examples/system/`의 사례는 NuriMultibody를 쓰지 않는 시험들이 모두 읽으므로 거기에 두지 않는다.

## 벤치마크와 시험

- 기구: 수레 (직선 관절) 위의 막대 진자 (회전 관절). 두 관절에 인터페이스를 하나씩 잇는다. 시작 속도는 0이 아니다.
- MI1: 인터페이스 — 스프링·감쇠기 — 질량 (관성) — 사인파 원천. 거르지 않는다.
- MI2: 인터페이스에 질량 (관성), 감쇠기, 사인파 원천을 바로 잇는다. τ = 1e-3 s.
- 기준: 손으로 유도한 운동 방정식의 ode89 해 (RelTol 1e-13)와 같은 블록의 Simscape 모델 (ode15s RelTol 1e-10).
- 풀이기 3개 × rtol 3개. 한계: 측정값의 4배를 유효 숫자 1개로 올린 값. Simscape 한계 1e-7 (rtol 1e-10).
- 기구와 함께 푸는 시험은 `benchmarks/`에 둔다 (NuriNetwork 시험은 NuriMultibody에 의존하지 않는다).
- 단위 시험 (`packages/NuriNetwork/test/multibody_interfaces.jl`): 포트와 매개변수, 감쇠기의 부호와 크기 (C가 ground가 아닌 경우 포함), 관성·질량 직접 연결 (오류 문구, 거름의 닫힌 해, 시작값 불일치 오류).

## 허용 의존성

없음 (표준 라이브러리만).
