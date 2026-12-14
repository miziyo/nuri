# 057f 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정, 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/cam_follower_ab_pb.jl`: `CamAndFollowerABPB`. 축 각 상태 θ, 감은 각의 makima 길이 L(θ)와 중심 차분 속도 비 D(θ), v_Ft − v_Bt = D ω, 일률 보존 토크 τ = +f D, 시작 길이 L(θ0).
- `packages/NuriNetwork/src/initial_displacements.jl`: 상수 연결을 푼 뒤 `derived_displacement_links`를 더해 한 번 더 푼다.
- `packages/NuriNetwork/src/component_interface.jl`: `derived_displacement_links` 기본값 (빈 튜플)과 docstring.
- `packages/NuriNetwork/src/NuriNetwork.jl`: `include`와 `export`.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 `cam_and_follower_ab_pb`.
- `packages/NuriNetwork/test/cam_follower_ab_pb.jl`, `test/runtests.jl`: 단위 테스트 1~7.
- `benchmarks/cam_follower_ab_pb_fixtures.jl`, `benchmarks/bench_cam_follower_ab_pb.jl`: 모델 C1 (기본 표), C2 (고르지 않은 표, 편심, 음의 회전).
- `benchmarks/matlab/cam_follower_ab_pb_models.m`, `cam_follower_ab_pb_reference.m` (makima와 ode89), `simscape_cam_follower_ab_pb.m`와 `benchmarks/data`의 CSV 4개.
- `examples/system/cam_follower_ab_pb.toml` (C2), `benchmarks/bench_system_speed.jl`의 별도 난수 목록.
- `prototypes/057-ab-pb/notes.md` 057f 절.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: TEST EXIT 0. 전체 패키지 검증 107,368개 통과 (057e 107,302개), 정리 규칙 3,450개 통과 (057e 3,412개).
- `julia --project=. benchmarks/run.jl`: BENCH EXIT 0, 3,854개 통과.
- 057e 벤치마크 출력과 비교 (실행 시간 줄 제외): 지운 줄 0, 더한 줄 19 (`CAM_FOLLOWER_AB_PB` 18줄, `ELECTRICAL 구조 cam_follower_ab_pb 저장 원소: 25 누락: 0` 1줄). 시작 변위 두 번 풀기가 기존 망의 결과를 바꾸지 않았다.
- rtol 1e-10 최대 상대 오차 (기준해): DOPRI5 1.42e-8 (C2), BDF 1.05e-8 (C1), NDF 1.09e-8 (C1).
- Simscape 최대 상대 차이: 3.13e-8 (C1 DOPRI5). 기준해와 Simscape의 차이는 3.2e-8 안.
- 단위 테스트 4 (일률 보존): ½Jω² + ½k(x − x_rest)²의 상대 변화 2.2e-10 (한계 9e-10).
- 단위 테스트 2 (θ₁ > 0 표): L, D가 MATLAB makima 값과 1e-15 안.
- 수렴 차수: 해당 없음 (적응 적분기의 허용 오차 비교).

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없었다 | Codex 한도 | 검수 에이전트가 직접 구현 | 우회 |
| Simscape 캠 토크 부호가 일률 보존과 반대다 | 블록 식 τ = −f D | 사용자 결정: τ = +f D, 속도 원천 구동에서만 비교 | 해결 |
| Simscape 시작 각이 임의로 정해졌다 | 각 목표가 없다 | Initial Relative Angle (AB) High | 해결 |
| Simscape가 스프링 무부하 길이를 바꿨다 | 무부하 길이는 시작 목표 변수 | High 목표 | 해결 |
| θ₁ > 0 표에서 Simscape 정확도가 3e-5로 떨어졌다 | 2π에서 L, D가 끊긴다 | C2 표를 0에서 시작, θ₁ > 0은 단위 테스트로 | 해결 |
| C2 기준해 힘 부호가 반대였다 | 센서 방향 실수 | 부호 고침 | 해결 |
| 시작 길이가 축 시작 각에 의존한다 | 시작 변위 연결은 상수만 받는다 | 시작 변위 두 번 풀기 | 해결 |
| 종동절 위치가 L(θ)에서 벗어난다 | 위치 식이 없고 D ≠ dL/dθ (Simscape와 같음) | 블록 식을 따름 | 받아들임 |
| C2 DOPRI5 rtol 1e-10 오차가 허용 오차에 비례하지 않는다 | 표 매듭을 지나는 스텝으로 봄 | 측정 4배 한계, 개선 목록 ⑧ | 받아들임 |
| 관성–캠–질량 직접 연결을 풀지 못한다 | 가변 비율 종속 상태 | 개선 목록 ⑦ | 받아들임 |
| 일률 테스트 한계를 측정 전에 두었다 | 측정 순서 | 4배 규칙으로 9e-10 | 해결 |

자세한 내용은 `docs/problems/057f-cam-follower-ab-pb.md`에 있다.

## 질문

없음
