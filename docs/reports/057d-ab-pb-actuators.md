# 057d 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정, 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/angle_length_actuators.jl`: `RelativeAngleActuatorAB`, `LengthActuatorPB`. 2차 입력 필터 τ² f'' + 2τ f' + f = S의 상태 (f, f')와 상대 속도 제약 v_F − v_B = f', 시작 변위 연결.
- `packages/NuriNetwork/src/NuriNetwork.jl`: `include`와 `export`.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 `relative_angle_actuator_ab`, `length_actuator_pb`.
- `packages/NuriNetwork/test/ab_pb_actuator.jl`, `test/runtests.jl`: 단위 테스트 1~5.
- `benchmarks/ab_pb_actuator_fixtures.jl`, `benchmarks/bench_ab_pb_actuator.jl`: 모델 R1, R2, L1, L2와 B1, B2.
- `benchmarks/matlab/ab_pb_actuator_models.m`, `ab_pb_actuator_reference.m`, `simscape_ab_pb_actuator.m`와 `benchmarks/data`의 CSV 8개.
- `examples/system/ab_pb_actuator.toml` (R2), `benchmarks/bench_system_speed.jl`의 별도 난수 목록.
- `prototypes/057-ab-pb/filter_actuator_probe.jl`, `notes.md` 057d 절.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: TEST EXIT 0. 전체 패키지 검증 107,264개 통과 (057c 107,210개), 정리 규칙 3,381개 통과 (057c 3,346개).
- `julia --project=. benchmarks/run.jl`: BENCH EXIT 0, 3,804개 통과.
- 057c 벤치마크 출력과 비교 (실행 시간 줄 제외): 지운 줄 0, 더한 줄 37 (`AB_PB_ACTUATOR` 36줄, `ELECTRICAL 구조 ab_pb_actuator 저장 원소: 36 누락: 0` 1줄).
- B1 rtol 1e-10 최대 상대 오차: DOPRI5 1.93e-12 (R1), BDF 1.22e-8 (L1), NDF 1.16e-8 (L1).
- B2 Simscape 최대 상대 차이: 1.37e-8 (L1 DOPRI5).
- 단위 테스트 3 (관성·질량 직접 구동): 위치 3.8e-11, 속도 1.9e-9 이하.
- 수렴 차수: 해당 없음 (적응 적분기의 허용 오차 비교).

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없었다 | Codex 한도, kiro 로그인 없음 | 검수 에이전트가 직접 구현 | 우회 |
| 입력 미분이 없다 | Nuri 입력 신호는 미분을 주지 않는다 | 구동기 안 2차 필터 상태 | 해결 |
| Simscape가 관성 직접 구동을 풀지 못한다 | Simulink 입력의 초기 조건 풀이 실패 | 풀리는 구성으로 비교, 직접 구동은 해석해로 검사 | 받아들임 |
| MATLAB 실험 하나가 끝나지 않았다 | 풀이기 정지 실패로 추정 | 사용자 허락으로 프로세스 종료, 이후 `TimeOut` | 해결 |
| 망 구성 때 S(0)을 모른다 | 시작 연결은 망 구성 단계의 숫자 | 시작값 키워드, 자동 결정은 옵션 목록 | 받아들임 |
| fixture 이름을 찾지 못했다 | `export` 누락 | `export` 추가 | 해결 |

자세한 내용은 `docs/problems/057d-ab-pb-actuators.md`에 있다.

## 질문

없음
