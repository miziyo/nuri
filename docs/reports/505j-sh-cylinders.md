# 505j Hydraulics (SH) 실린더, 축압기, 저장조 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/sh_cylinders.jl`: SH 실린더 10종, 축압기 2종, 저장조 ([작업 문서](../tasks/505j-sh-cylinders.md)).
- `packages/NuriNetwork/test/lib_fluid_systems/sh_cylinders.jl`: 시험 80개.
- 케이스 파일 type 13개 (case_registry_fluid_systems.jl).

## 테스트 결과

비교 자료는 PC Simscape (R2026a) 기록이다 ([탐침 보고](505j-sh-cylinders-probe.md)). 표는 기록 최댓값으로 나눈 최대 차이다.

| 시험 | 내용 | 최대 차이 | 한계 |
|---|---|---|---|
| 마찰 | 2변형, 500점 | 2.5e-15 | 1e-12 |
| 저장조 | 2변형, 돌아오는 유량 | 7.4e-9 | 1e-8 |
| 원심력 | 2변형 | 4.8e-15 | 1e-12 |
| 쿠션 | 서 있는 피스톤 2, 움직이는 피스톤 5 (보간, 외삽, 방향), 유량 3개와 힘 | 4.8e-14 | 1e-12 |
| 축압기 | 가스 3, 스프링 3 (양쪽 정지 포함) | 3.0e-14 | 1e-12 |
| 단순 실린더 | 4변형, 힘과 유량 | 2.4e-14 | 1e-12 |

속도 강제 회로는 탐침 모델을 Nuri 회로망으로 다시 만들어 적분했다 (BDF rtol 1e-9).

| 회로 | 비교 | 최대 차이 |
|---|---|---|
| 단동·복동 실린더, 정지 방식 3개 | p_A, p_B, x | 3.3e-10, 9.1e-11, 2.3e-8 |
| 회전 단동·복동, 정지 방식 3개 (2는 반대 방향) | p_A, p_B | 4.2e-10, 1.8e-10 |
| H-G 3변형 (비압축, 압축, 반대 방향·FromZero) | p_A, p_out | 3.6e-7, 2.1e-8 |

동적 시험 모델 9개는 회로 전체를 따로 적분했다 (0–2 s).

| 모델 | 비교 | 최대 차이 |
|---|---|---|
| gas_accumulator | p | 2.4e-8 |
| spring_accumulator (가득 찬 뒤 더 들어감) | p | 4.2e-8 |
| single_acting (위쪽 정지 장치) | p_A, x, v | 1.4e-8, 2.6e-9, 3.1e-8 |
| double_acting_friction_reservoir | V, x, v, p_A, p_B | 1.8e-12, 2.0e-10, 1.0e-8, 4.2e-9, 5.5e-9 |
| double_acting_cushion | x, v, p_A, p_B | 2.6e-10, 1.8e-8, 1.3e-8, 8.2e-9 |
| simple_cylinders | x 2개, v, p_A, p_C | 3.0e-9, 1.6e-9, 7.2e-10, 1.6e-9 |
| rotary_actuators | θ, ω, p_A, p_B, p_C | 1.2e-10, 7.5e-9, 4.3e-9, 4.6e-9, 2.0e-8 |
| centrifugal_force | x, v | 2.7e-9, 4.2e-7 |
| hydraulic_gas | x, v, p_A | 8.8e-9, 5.4e-8, 4.3e-8 |

Simscape 쪽에서 적분하지 못한 쿠션 모델과 기체 방 압력도 Nuri 회로망 전체 적분으로 맞았다.
실행: `julia --project=. test/run_changed.jl`.

## 명세와 다른 점

- 완전한 실린더의 위치 입력 방식 (InputSignal)은 만들지 않았다.
- 쿠션의 임계 Reynolds 수 매개변수 3개는 결과에 영향이 없어 두지 않았다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 단동 실린더 동적 모델이 위쪽 정지 장치를 지나친다 (x 0.115, Simscape 0.102) | 시작 위치가 아래쪽 경계 (0)라 처음 모드가 접촉이다. 공통 사건 처리는 처음 시작에서 0에서 커지는 감시 함수를 사건으로 보지 않아 접촉에서 벗어나지 못했다 | 작업 폴더 안 `SHHardStop`이 벗어나는 감시 함수를 1e-12 늦춘다 | 우회 |
| 축압기 압력이 2.8e-6 다르다 | 체적 상태 (5e-3 m³)에 절대 허용 오차 1e-9가 크다 | 시험의 절대 허용 오차 1e-13 | 해결 |

첫 문제는 공통 코드 (NuriODE 사건 처리 또는 hard_stops.jl)를 고쳐야 근본 해결이다. IL 작동기 (502)도 시작 위치 0이면 같을 수 있다.

## 질문

없음.
