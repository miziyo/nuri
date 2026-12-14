# 057e 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정, 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/wheel_axle_ab_pb.jl`: `WheelAndAxleABPB`. 같은 축 ω_Br = ω_Fr, 바퀴 둘레 속도 v = o R ω, 축 토크 τ = −o R q. 축 시작 변위 연결 (Br, Fr, 0).
- `packages/NuriNetwork/src/NuriNetwork.jl`: `include`와 `export`.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 `wheel_and_axle_ab_pb`.
- `packages/NuriNetwork/test/wheel_axle_ab_pb.jl`, `test/runtests.jl`: 단위 테스트 1~5.
- `benchmarks/wheel_axle_ab_pb_fixtures.jl`, `benchmarks/bench_wheel_axle_ab_pb.jl`: 모델 W1 (감아올리기), W2 (음의 방향).
- `benchmarks/matlab/wheel_axle_ab_pb_models.m`, `wheel_axle_ab_pb_reference.m` (행렬 지수), `simscape_wheel_axle_ab_pb.m`와 `benchmarks/data`의 CSV 4개.
- `examples/system/wheel_axle_ab_pb.toml` (W1), `benchmarks/bench_system_speed.jl`의 별도 난수 목록.
- `prototypes/057-ab-pb/cam_dependent_state_probe.jl`, `notes.md` 057e 절.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: TEST EXIT 0. 전체 패키지 검증 107,302개 통과 (057d 107,264개), 정리 규칙 3,412개 통과 (057d 3,381개).
- `julia --project=. benchmarks/run.jl`: BENCH EXIT 0, 3,829개 통과.
- 057d 벤치마크 출력과 비교 (실행 시간 줄 제외): 지운 줄 0, 더한 줄 19 (`WHEEL_AXLE_AB_PB` 18줄, `ELECTRICAL 구조 wheel_axle_ab_pb 저장 원소: 16 누락: 0` 1줄).
- rtol 1e-10 최대 상대 오차 (기준해): DOPRI5 3.97e-10 (W2), BDF 2.14e-8 (W2), NDF 2.14e-8 (W2).
- Simscape 최대 상대 차이: 2.04e-8 (W2 DOPRI5). 기준해와 Simscape의 차이는 2.1e-8 안.
- 단위 테스트 3 (일률 보존): ½Jω² + ½k(x − x₀)²의 상대 변화 7.6e-10 (한계 4e-9).
- 수렴 차수: 해당 없음 (적응 적분기의 허용 오차 비교).

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없었다 | Codex 한도 | 검수 에이전트가 직접 구현 | 우회 |
| Simscape 캠 토크 부호가 일률 보존과 반대다 | 블록 식 τ = −f D | 캠을 057f로 나눔. 사용자 결정: 일률 보존 부호 | 해결 |
| 관성과 종동절 질량을 캠으로 묶은 망을 풀지 못한다 | 가변 비율 종속 상태 | 개선 목록으로 미룸 (사용자 결정) | 받아들임 |
| 캠 시작 식이 회전 시작 각에 따라 정해진다 | 시작 변위 연결은 상수만 받는다 | 057f에서 두 번 푸는 처리 | 받아들임 |
| 캠 실험의 시작 각속도가 틀려 보였다 | Simscape 기록 제한 (마지막 5000점) | 기록 제한 끔 | 해결 |
| 포트 연결 코드가 색인 오류를 냈다 | 보이는 포트 설정이 포트 개수를 바꾼다 | 포트를 위치로 고름 | 해결 |
| 일률 보존 한계가 측정값에 너무 가까웠다 | 한계를 측정 전에 정했다 | 측정값 4배 규칙으로 4e-9 | 해결 |

자세한 내용은 `docs/problems/057e-wheel-axle-ab-pb.md`에 있다.

## 질문

없음
