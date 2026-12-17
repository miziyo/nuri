# 059g3 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/two_phase_sources.jl`: `PressureSource2P` (일률 없음 또는 등엔트로피), `FlowRateSource2P` (질량 또는 부피 유량, 일률 없음 또는 등엔트로피).
- `packages/NuriNetwork/src/NuriNetwork.jl`: include와 export.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 `pressure_source_2p`, `flow_rate_source_2p`.
- `packages/NuriNetwork/test/two_phase_sources.jl`: 단위 시험.
- `examples/system/two_phase_sources.toml` (TP4).
- `benchmarks/bench_two_phase_sources.jl`, `benchmarks/two_phase_basic_fixtures.jl` (P3, TP4, TP5, 한계).
- `benchmarks/matlab/two_phase_basic_models.m`, `simscape_two_phase_basic.m`, `two_phase_basic_reference.m` (P3, TP4, TP5).
- `benchmarks/data/`: Simscape 기록 P3, TP4, TP5, 기준해 TP4, TP5.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: 109496개 통과 (84분).
- `julia --project=. benchmarks/run.jl`: 4255개 통과 (32분). 059g2 기록과 비교해 새 줄 19개만 늘었다.
- 단위 시험 (`two_phase_sources.jl`): 52개 통과.
- P3 (정적, 원천 가지 9개)와 Simscape: 최대 6.1e-16.
- 기준해와의 차이 (rtol 1e-6 / 1e-8 / 1e-10):

| 망 | 풀이기 | 1e-6 | 1e-8 | 1e-10 | Simscape (1e-10) |
|---|---|---|---|---|---|
| TP4 | DOPRI5 | 1.68e-4 | 2.55e-6 | 1.60e-8 | 1.60e-8 |
| TP4 | BDF | 1.24e-4 | 1.82e-6 | 5.38e-8 | 5.39e-8 |
| TP4 | NDF | 9.23e-5 | 2.60e-6 | 5.06e-8 | 5.06e-8 |
| TP5 | DOPRI5 | 6.05e-5 | 2.27e-6 | 1.57e-8 | 1.58e-8 |
| TP5 | BDF | 3.65e-6 | 6.00e-8 | 2.28e-9 | 2.26e-9 |
| TP5 | NDF | 4.58e-6 | 7.86e-8 | 2.32e-9 | 2.31e-9 |

- 관측 수렴 차수: 해당 없음 (공간 격자가 없는 망 모델이다).

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 부피 유량 원천의 시작점 뉴턴 실패 | ṁ − V/v_out의 큰 기울기 | ṁ v_out − V = 0으로 씀 | 해결 |
| 첫 TP4, TP5 멈춤 | 체적실이 액체–혼합물 경계 위 | 체적실 시작을 혼합물로 바꿈 | 우회 |
| Simscape 압력 입력 단위 | 입력 기본 단위 MPa | 사인파 원천에 Pa를 붙임 | 해결 |
| Simscape TP5 초기화 실패 | 찬 온도 원천에서 응축 (추정) | 온도 원천 편차를 올림 | 우회 |
| 부피 유량 식의 해가 둘 | 작은 ṁ에서 나가는 상태가 섞임 | 큰 부피 유량으로 시험, 명세에 주의 | 우회 |
| 기준해 뉴턴 시작 추정 | 출구 상태로 추정 | 쪽마다 맞는 상태로 추정 | 해결 |
| 기준해 출력 계산 발산 | 끝 시각 해에서 t = 0으로 건너뜀 | 시작 해로 되돌림 | 해결 |

자세한 내용은 `docs/problems/059g3-two-phase-sources.md`에 있다.

## 질문

없음.
