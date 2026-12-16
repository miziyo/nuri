# 059e3a 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/moist_air_sources.jl`: `PressureSourceMA`, `FlowRateSourceMA` (질량·부피 유량, 표준·실제 조건, 일률 없음·등엔트로피), `MoistureSeparatorMA` (비보존 2포트, 출력 W와 D).
- `packages/NuriNetwork/src/local_dual.jl`: LocalDual의 `tanh` (분리기 전환).
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 3개.
- `packages/NuriNetwork/test/moist_air_sources.jl`: 6묶음 161개.
- `examples/system/moist_air_sources.toml`: MA4 사례 파일.
- `benchmarks/moist_air_basic_fixtures.jl` (MA4 추가), `bench_moist_air_sources.jl`.
- `benchmarks/matlab/moist_air_basic_models.m` (P3, MA4), `moist_air_basic_reference.m` (MA4 기준해, 뉴턴 예비 단계), `simscape_moist_air_basic.m` (사례별 시간 제한).
- `benchmarks/data/`: Simscape 기록 P3, MA4와 기준해 MA4.

## 테스트 결과

- `Pkg.test()`: 패키지 시험 108,872개, 명령행 12개, 벤치마크 실행 2개, 명령행 실행 9묶음 22개, 정리 규칙 4,226개 모두 통과 (EXIT 0). 059e2의 명령행 멈춤은 다시 나지 않았다.
- `benchmarks/run.jl`: 4,153개 통과 (EXIT 0). 059e2 기록과 비교해 바뀐 줄 0, 새 줄 10 (MA4 9줄, 구조 검사 1줄).
- 단위 테스트 `moist_air_sources.jl` 6묶음 161개 통과.
- 정적 기록 P3: 갈래 10개 (압력 원천 3, 유량 원천 5, 분리기 2) × 출력 104개가 Simscape와 최대 8.4e-15 다르다 (한계 1e-12).
- MA4 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MA4 | 4.5e-3 / 1.8e-5 / 5.2e-7 | 6.3e-4 / 1.0e-5 / 1.8e-7 | 1.5e-3 / 8.4e-6 / 1.1e-7 |

- 가장 큰 오차는 분리기 W다. W는 두 체적실의 압력 차 (약 100 Pa)에 따르므로 압력 오차가 커진다. 다른 출력은 rtol 1e-10에서 5.2e-9 안이다. rtol 1e-12에서는 W 오차가 4.0e-9 (BDF)로 준다.
- Simscape와의 차이 (rtol 1e-10): 5.2e-7 (DOPRI5), 1.9e-7 (BDF), 1.1e-7 (NDF). Simscape 기록은 기준해와 1.6e-9 다르다.
- 출력 시각 점검: 출력 시각의 유량 원천 |ṁ| ≥ 3.3e-5 kg/s. 흐름 뒤집힘 시각이 출력 시각에서 떨어진다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 계획한 059e3이 큼 | S 포트는 새 영역이고 습공기 매개변수와 이어야 함 | 059e3a와 059e3b로 나눔 | 해결 |
| P3 실제 부피 유량 0.01의 Simscape 초기화 실패 | Simscape 초기 뉴턴 | 0.005로 바꿈 | 우회 |
| 처음 MA4가 너무 굳음 | 0 유량 근처 시간 상수 1e-5 s | 체적실 0.1 m³, 층류 비 0.1 | 해결 |
| 기준해 뉴턴이 흐름 뒤집힘에서 멈춤 | 위쪽 상태가 바뀌는 꺾임에서 선 탐색이 멈춤 | 감쇠 없는 뉴턴 예비 단계 | 해결 |
| 기준해 뉴턴의 반올림 수준 실패 | 0 근처 미지수의 상대 걸음 조건 | |F| < 1e-9이면 수렴 | 해결 |
| 분리기 W 오차가 Simscape보다 큼 | 체적실 압력 차의 증폭 | rtol과 함께 줄어듦을 확인 | 받아들임 |

자세한 내용은 `docs/problems/059e3a-moist-air-sources.md`에 있다.

## 질문

없음.
