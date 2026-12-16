# 059b 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/thermal_liquid_pipe.jl`: `PipeTL` (벽 마찰의 층류·난류 이음, 압축성, 유체 관성과 운동 에너지, 벽 대류 (Gnielinski, NTU)와 전도).
- `packages/NuriNetwork/src/thermal_liquid_converters.jl`: `TranslationalMechanicalConverterTL`, `RotationalMechanicalConverterTL` (공통 타입 `MechanicalConverterTL{D}`, 변위 계산·입력, 방향, 환경 압력).
- `packages/NuriNetwork/src/thermal_liquid_convection.jl`: 길이 척도를 받는 `port_conductance` (L = min(L_s, 5√(4S/π))).
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 3개 (`pipe_tl`, `translational_mechanical_converter_tl`, `rotational_mechanical_converter_tl`).
- `packages/NuriCore/src/block_triangular.jl`: 결합 블록 피벗 검사를 피벗 열의 최대값 기준으로 바꿈.
- `packages/NuriNetwork/test/thermal_liquid_pipe.jl`: 7묶음. `packages/NuriCore/test/block_triangular.jl`: 열 크기가 다른 정칙 블록 시험.
- `examples/system/thermal_liquid_pipe.toml`: C1 사례 파일 (설정 블록 없이 기본 물).
- `benchmarks/thermal_liquid_pipe_fixtures.jl`, `bench_thermal_liquid_pipe.jl`: 시험 모델 P1, C1.
- `benchmarks/matlab/thermal_liquid_pipe_models.m`, `simscape_thermal_liquid_pipe.m`, `thermal_liquid_pipe_reference.m`: Simscape 모델과 ode89 독립 기준해.
- `benchmarks/data/`: 기준해와 Simscape 기록 (P1, C1).

## 테스트 결과

- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (108,276개, 54분). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (4,052개, 24분). 059a 벤치마크 출력과 비교해 바뀐 줄 0, 새 줄 19 (P1, C1 18줄과 구조 검사 1줄).
- 단위 테스트 `thermal_liquid_pipe.jl` 7묶음 78개. 정리 규칙 3,877개 통과.
- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| P1 | 7.2e-6 / 7.8e-8 / 2.6e-9 | 1.2e-5 / 2.6e-7 / 6.2e-9 | 2.0e-5 / 2.5e-7 / 6.3e-9 |
| C1 | 1.3e-4 / 1.5e-6 / 1.6e-8 | 1.9e-5 / 4.5e-7 / 9.8e-9 | 1.7e-5 / 4.3e-7 / 9.7e-9 |

- DOPRI5 수렴: rtol 1e-13에서 기준해와 P1 1.8e-12, C1 1.6e-11.
- Simscape와의 차이 (rtol 1e-10): P1 1.09e-8, C1 1.53e-8. 이 차이는 Simscape 기록의 오차다 (Simscape가 기준해와 P1 1.1e-8, C1 1.5e-8 다르다).
- 닫힌 식: 층류·난류 마찰 rtol 1e-13, 변환기 힘 평형 1e-7, 막힌 회전 변환기와 RK4 적분 p 5.6e-11, T 1.8e-14.

## 명세와 다른 점

없음. 명세에 풀이 보강 (피벗 검사)과 예제 허용 오차를 검수 중에 더했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 압축성 없는 모드 | t = 0 대수 풀이로 상태 시작값을 정하는 경로가 없음 | 옵션 목록 ⑭ | 우회 |
| 일부 흔들기 크기에서 야코비안 차분 불일치 | 작은 G의 곡률, 차분 상쇄 | 흔들기 3e-4, 1e-3과 함수별 차분 검사 | 받아들임 |
| 회전 변환기 각도 입력 연결 오류 | 입력 포트 위치 | ssc의 Side 선언대로 핸들을 고침 | 해결 |
| 각도 입력 변환기 시험에서 압력이 그대로 | dV/dt는 포트 속도로 구함 (Simscape와 같음) | 각도 계산 모드와 속도 원천으로 시험 | 해결 |
| 떠 있는 R 포트의 종속 상태 오류 | 토크 균형이 p_I를 묶음 | 시험 망을 고침 | 해결 |
| ρV 보존 검사 2e-5 차이 | 혼합물 밀도표의 선형 보간 | 상태 식의 RK4 적분과 비교 | 해결 |
| ode89 기준해가 느림 | 매 미분의 차분 Newton | 빠른 점검 뒤 배경 실행 | 받아들임 |
| Simscape와 차이 1e-8 | Simscape 기록 자체의 오차 | 기준해로 확인, Simscape 한계 따로 | 받아들임 |
| 희소 경로가 조밀 풀이로 넘어감 | 결합 블록 피벗 검사가 블록 전체 최대값 기준 | 열 최대값 기준으로 바꿈 | 해결 |
| C1 예제의 희소·조밀 차이 1.25e-8 | 걸음 선택이 허용 오차에 비례해 갈림 | 예제를 rtol 1e-10으로 | 우회 |

자세한 내용은 `docs/problems/059b-pipe-tl-converters.md`에 있다.

## 질문

없음.
