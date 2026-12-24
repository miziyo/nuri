# 312u 보고서: RC Servo

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/rc_servo.jl`: `RCServo` (포트 S, +, −, R, C). 식은 PC 측정
  `docs/problems/312t-pc-probe.md` 5절 (문서에는 식이 없다).
  - 신호 문턱 교차로 펄스 폭을 재고, 펄스가 끝나는 순간 요구 각을 바꾼다 (범위 밖은 끝 값, 끊기면 마지막 값 유지).
  - 켜기·끄기 제어 (꺼짐에서 |e| > 2·분해능이면 켬, 켜짐에서 |e| < 분해능이면 끔), 켜지면 전원 전압 전체를 e 부호로 건다.
  - 모터 상수 k, 저항 R은 스톨 토크·60도 시간·백드라이브 토크에서 정한다 (기본값 k 3.521594e-3 N·m/A, R 20.17293 Ω).
  - 마찰 (Stribeck + Coulomb), 끝 멈춤 (범위 밖에서 강성·감쇠), 회전자 관성 J_r·N (Simscape).
  - 모드는 기록 (`memory`) 번호다: (펄스 시작 시각, 신호 높음, 폭, 제어 방향, 끝 멈춤). 감시 함수 3개 (신호, 제어, 끝 멈춤),
    모두 상승 방향.
  - `instrumented=true`이면 출력 (각 [deg], 요구 각 [deg], 펄스 폭 [ms]).
- 케이스 파일 키 `rc_servo` (`case_registry_312u.jl`).
- 벤치마크 `benchmarks/lib_electrical/bench_servo.jl` (fixture `servo_fixtures.jl`, PC 측정 스크립트와 같은 18사례).
  단위 시험 `packages/NuriNetwork/test/lib_electrical/rc_servo.jl` (31개, 6사례 Simscape 비교 포함).

## 테스트 결과 (Simscape 기록 18사례, BDF rtol 1e-8)
| 열 | 최대 차이 |
|---|---|
| 각 | 1.3e-4도 (rc_load), 다른 사례 5.9e-5도 이하 |
| 요구 각 | 1e-9도 |
| 펄스 폭 | 1.1e-12 ms |
| 전원 전류 | 9.8e-5 A (rc_push), 떨리는 rc_load 0.023 A, rc_inertia 1.3e-5 A |

떨리는 사례 (rc_load, rc_inertia, rc_push)의 전류는 켜짐·꺼짐이 빨리 바뀌어 한 점이 크게 다를 수 있어 각으로만 판정한다
(PC 측정 6절과 같은 판단). 한계를 넓히지 않았다.

## 명세와 다른 점
- 회전자 관성은 Simscape처럼 J_r·N이다 (물리적으로는 J_r·N²). 기본값 `rotor_inertia_kg_m2 = 1e-9`는 PC 측정에서 J_r·N =
  3.2e-7 kg·m²에 맞춘 값이다. 실제 반사 관성을 원하면 N을 한 번 더 곱해 넣는다 (docstring).
- 토크 매개변수는 N·m로 받는다. Simscape의 kgf·cm는 9.81e-2를 곱해 바꾼다 (Simscape 상수, PC 측정).
- 끝 멈춤의 감쇠 모양은 PC가 재지 않았다 (범위 밖에서만 −D ω로 가정, rc_endstop 2.9e-10도로 맞음).
- 고장 모드 (Fail off, 최대 전류)는 없다.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 미는 토크 사례 각 6~190도 차이 | 시험 회로: 토크원 포트 방향 반대, 시각표 마지막 기울기가 끝나지 않음 | 포트 순서 바꿈, 마지막 시각에 기울기 0 Ramp 더함 | 해결 |

## 질문
없음
