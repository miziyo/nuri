# 058b 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/isothermal_liquid_pipe.jl`: 벽 마찰 손실 `pipe_friction_loss` (해석 미분 포함)와 `PipeIL` (압축성 있음·없음, 유체 관성).
- `packages/NuriNetwork/src/isothermal_liquid_properties.jl`: 등온 체적 탄성 계수 `liquid_bulk_modulus`.
- `packages/NuriNetwork/src/isothermal_liquid_sources_sensors.jl`: `LiquidPropertiesSensorIL`.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 `pipe_il`, `liquid_properties_sensor_il`.
- `packages/NuriNetwork/test/pipe_il.jl`: 단위 테스트 6묶음 71개.
- `benchmarks/pipe_il_fixtures.jl`, `benchmarks/bench_pipe_il.jl`: 시험 모델 P1, P2와 한계.
- `benchmarks/matlab/pipe_il_models.m`, `pipe_il_reference.m`, `simscape_pipe_il.m`: 모델 정의, 독립 기준해, Simscape 모델.
- `benchmarks/data/pipe_il_reference_P1.csv`, `_P2.csv`, `simscape_pipe_il_P1.csv`, `_P2.csv`.
- `examples/system/pipe_il.toml`: P2 사례.

## 테스트 결과

- 단위 테스트 (따로 실행): 71개 통과. 정리 규칙 3,554개 통과.
- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (107,554개). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (3,904개). 058a 벤치마크 출력과 비교해 지운 줄 0, 더한 줄 19 (새 `PIPE_IL` 18줄과 새 예제 구조 줄 1).
- rtol 1e-6, 1e-8, 1e-10의 기준해 상대 오차와 rtol 1e-10의 Simscape 차이:

| 모델 | 방법 | 1e-6 | 1e-8 | 1e-10 | Simscape |
|---|---|---|---|---|---|
| P1 | DOPRI5 | 4.9e-5 | 1.6e-7 | 2.1e-10 | 2.6e-10 |
| P1 | BDF | 5.3e-6 | 2.5e-8 | 8.0e-10 | 7.7e-10 |
| P1 | NDF | 5.0e-5 | 3.1e-8 | 5.4e-9 | 5.4e-9 |
| P2 | DOPRI5 | 3.5e-6 | 4.2e-8 | 2.1e-10 | 1.9e-9 |
| P2 | BDF | 5.9e-6 | 1.2e-7 | 2.9e-9 | 2.0e-9 |
| P2 | NDF | 6.0e-6 | 1.2e-7 | 2.8e-9 | 2.3e-9 |

- 허용 오차를 100배 줄일 때마다 오차가 약 40~300배 줄어든다.
- 마찰 손실의 해석 미분은 중심 차분과 2.6e-10 안에서 맞는다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| ROADMAP의 "분할"이 블록에 없음 | Fluids 라이브러리 관과 혼동 | 범위에서 뺌 | 해결 |
| 기준해 fzero 구간 끝 부호 | 층류 상한에서 반올림 | 상한에 1 % 여유 | 해결 |
| P2 출력 순서 | 부품 추가 순서 | 유량 센서를 마지막에 넣음 | 해결 |

자세한 내용은 `docs/problems/058b-pipe-il.md`에 있다.

## 질문

없음.
