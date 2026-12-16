# 059d 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/gas_pipe.jl`: `PipeG` (완전 기체, 압축성 있는 관). 벽 마찰 (층류·난류 이음), 포트마다 막힘 압력과 단열 온도, 선택 유체 관성, 벽 대류·전도 열전달. Newton 걸음 비율과 온도 걸음 제한.
- `packages/NuriNetwork/src/gas_converters.jl`: `TranslationalMechanicalConverterG`, `RotationalMechanicalConverterG` (공통 타입 `MechanicalConverterG{D}`). 변위 상태 또는 입력, 대기·지정 환경 압력, 포트 A 대류 면적.
- `packages/NuriNetwork/src/NuriNetwork.jl`: 두 파일 include와 export.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 `pipe_g`, `translational_mechanical_converter_g`, `rotational_mechanical_converter_g` (Simscape 매개변수 이름).
- `packages/NuriNetwork/test/gas_pipe.jl`: 7묶음 43개.
- `examples/system/gas_pipe.toml`: GC1 사례 파일 (rtol 1e-10, atol 1e-13).
- `benchmarks/gas_pipe_fixtures.jl`, `bench_gas_pipe.jl`: 시험 모델 GP1, GC1.
- `benchmarks/matlab/gas_pipe_models.m`, `simscape_gas_pipe.m`, `gas_pipe_reference.m`: Simscape 모델과 ode89 독립 기준해.
- `benchmarks/data/`: 기준해와 Simscape 기록 (GP1, GC1).

## 테스트 결과

- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (108,423개, 56분). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (4,102개, 25분). 059c 벤치마크 출력과 비교해 바뀐 줄 0, 새 줄 19 (GP1, GC1 18줄과 구조 검사 1줄).
- 단위 테스트 `gas_pipe.jl` 7묶음 43개. 정리 규칙 4,038개 통과.
- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| GP1 | 2.0e-5 / 4.4e-8 / 1.4e-9 | 7.4e-6 / 7.9e-8 / 1.9e-9 | 8.8e-6 / 5.8e-8 / 1.8e-9 |
| GC1 | 1.6e-5 / 3.6e-7 / 4.3e-9 | 1.3e-5 / 1.3e-7 / 3.7e-9 | 1.7e-5 / 1.4e-7 / 3.7e-9 |

- 수렴: rtol 1e-12 (DOPRI5)에서 기준해와 GP1 6.6e-11, GC1 2.5e-11. rtol 1e-10의 오차는 적분 오차다.
- Simscape와의 차이 (rtol 1e-10): GP1 3.9e-9, GC1 9.4e-9. Simscape 기록은 기준해와 GP1 2.9e-9, GC1 8.2e-9 다르다.
- 시험 모델이 지나는 구간: GP1은 입구 압력 0.6e5 ~ 6e5 Pa로 흐름이 뒤집히고 (−0.018 ~ 0.10 kg/s), 관 2 출구가 막혀 Mach 센서가 1에 닿는다. 관 1 온도는 205 ~ 353 K로 바뀐다. GC1은 두 변환기의 압축과 팽창, 회전 변환기의 체적 입력을 지난다.
- 닫힌 식: 층류 관 마찰 2e-4 (밀도 변화와 포트 운동 에너지만큼), 막힌 관 유량의 출구 압력 무관 1e-8, 닫힌 관 가열 1e-10, 변환기 힘 평형 1e-7, 막힌 회전 변환기의 단열 압축 p V^γ, T V^(γ−1) 1e-9.
- 예제의 희소·조밀 경로 차이 5.5e-13.

## 명세와 다른 점

- 단위 테스트 3: 난류 마찰의 닫힌 식과 "출구 Mach 1"을 직접 재지 않았다. Mach 1 대신 "막힌 관의 유량이 출구 압력과 무관함"을 검사한다 (막힘 압력과 단열 온도는 출력이 아닌 내부 미지수다). 난류와 막힘은 GP1 기준해 비교에서 지난다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 압축성 없는 모드, 반완전·실제 기체 | 범위 ("기본 형태 먼저") | 옵션 목록 ⑮ | 받아들임 |
| 포트 막힘의 미지수 8개 식 | Simscape가 포트마다 막힘 압력을 따로 풂 | 내부 미지수 6개와 `LocalDual{8}` | 해결 |
| `log10`이 있는 관 마찰 | `LocalDual`이 log10을 지원하지 않음 | Float64 값과 기울기를 이중수로 올림 | 해결 |
| 정지 상태 시작의 큰 첫 Newton 걸음 | 층류 기울기 선형화 | 관 걸음 비율 (막힘 유량 2배, 압력 80 %) | 해결 |
| GP1 기준해가 오래 걸림 (약 40분) | 매 우변마다 대수 미지수 13개 Newton | 백그라운드 실행 | 받아들임 |
| 변환기 힘 평형 검사 6.8e-6 차이 | 층류 조임의 느린 압력 접근 (시정수 약 6 s) | 포트 압력 센서 값과 비교 | 해결 |
| 막힘 무관 검사 2.4e-9 차이 | 0.2 s에 남은 과도 응답 | 허용 오차 1e-8 | 받아들임 |
| 시작 압력 검사가 예외를 내지 않음 | 최소 압력 1 Pa와 같은 값을 씀 | 0.5 Pa로 바꿈 | 해결 |

자세한 내용은 `docs/problems/059d-gas-pipe-converters.md`에 있다.

## 질문

없음.
