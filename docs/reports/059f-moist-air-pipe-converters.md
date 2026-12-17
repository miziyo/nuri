# 059f 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/moist_air_pipe.jl`: `PipeMA` (포트 막힘, 마찰, 압축성, 응결, 벽 대류·전도, 벽 응결 옵션, 습기 원천 모드).
- `packages/NuriNetwork/src/moist_air_converters.jl`: `MechanicalConverterMA{D}`, `TranslationalMechanicalConverterMA`, `RotationalMechanicalConverterMA`.
- `packages/NuriNetwork/src/moist_air_elements.jl`: 응결 `moist_air_condensation_rate`, 체적 식 `moist_air_volume_rates` (dV/dt 포함), 출력 `moist_air_volume_outputs`를 체적실에서 뗌.
- `packages/NuriNetwork/src/moist_air_moisture_sources.jl`: S 포트 식 `stamp_moist_air_source_port!`, 원천 유입 `moist_air_source_inflow`를 뗌.
- `packages/NuriNetwork/src/moist_air_convection.jl`: 포트 대류의 길이 척도 키워드.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 3개.
- `packages/NuriNetwork/test/moist_air_pipe_converters.jl`: 7묶음.
- `examples/system/moist_air_pipe.toml` (MA6), `moist_air_converters.toml` (MA7).
- `benchmarks/moist_air_basic_fixtures.jl` (MA6, MA7), `bench_moist_air_pipe_converters.jl`.
- `benchmarks/matlab/moist_air_basic_models.m` (MA6, MA7), `moist_air_basic_reference.m` (관과 변환기 기준해).
- `benchmarks/data/`: Simscape 기록과 기준해 MA6, MA7.

## 테스트 결과

- `Pkg.test()`: 패키지 테스트 109,025개와 명령행 시험 모두 통과 (TEST EXIT 0).
- `benchmarks/run.jl`: 4,192개 통과. 059e3b 기록과 비교해 바뀐 줄 0, 새 줄 20 (MA6, MA7)과 사례 파일 구조 줄 2.
- 단위 테스트 `moist_air_pipe_converters.jl` 7묶음 통과. 닫힌 병진 변환기의 질량과 수증기가 1e-9 안에서 보존된다. 관의 상수 모드와 S 포트 + 상수 Moisture Source가 1e-10 안에서 같다. 찬 벽에서 벽 응결이 W를 키우고 관 안 습도를 낮춘다.
- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| MA6 | 8.6e-3 / 5.7e-5 / 8.5e-7 | 2.4e-4 / 1.6e-5 / 1.7e-7 | 1.8e-3 / 1.7e-5 / 1.6e-7 |
| MA7 | 2.7e-3 / 2.7e-5 / 4.1e-7 | 4.4e-5 / 4.1e-6 / 1.3e-7 | 7.1e-5 / 2.8e-6 / 6.9e-8 |

- 가장 큰 오차는 응결 유량 W다 (MA6 관 2, MA7 병진 변환기). τ = 1 ms라서 x_w 오차가 1/τ배로 커진다. 다른 출력은 rtol 1e-10에서 1e-7 아래다.
- Simscape와의 차이 (rtol 1e-10): MA6 8.5e-7 / 2.1e-7 / 1.6e-7, MA7 4.0e-7 / 1.3e-7 / 6.7e-8 (DOPRI5 / BDF / NDF). Simscape 기록은 기준해와 6.2e-8 (MA6), 6.3e-9 (MA7) 다르다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| Simscape 포트 핸들 | 모드마다 포트 목록이 바뀜 | 포트 수를 세고 모델 갱신으로 확인 | 해결 |
| 열거값 이름 오류 | `InputSignal`이 맞는 이름 | 이름을 고침 | 해결 |
| 시험 망에서 x_w가 음 | 원천이 수증기보다 많이 뺌 | 원천을 더함으로 바꿈 | 해결 |
| MA6 기준해 뉴턴 NaN | 큰 첫 걸음, 복소 잔차 | 시작 걸음 1e-6 s, 복소 잔차를 버림 | 해결 |
| MA7 기준해 30 % 차이 | 각도 입력 변환기의 dV/dt는 축 각속도 | 기준해에 축 동역학을 더함 | 해결 |
| 닫힌 변환기 질량 보존 실패 | 팽창 냉각으로 응결 | 시작 RH 0.1 | 해결 |
| DOPRI5에서 sqrt 음수 | 시험 상태가 물성 범위 밖 | 걸음 한도 음속만 범위 안 값으로 계산 | 해결 |
| W 오차가 가장 큼 | 1/τ 증폭 | rtol과 함께 줄어듦을 확인 | 받아들임 |
| 사례 파일 일치 시험 실패 | 블록 이름 순서가 다름 | 시험 망 함수의 블록 순서를 사례 파일과 맞춤 | 해결 |

자세한 내용은 `docs/problems/059f-moist-air-pipe-converters.md`에 있다.

## 질문

없음.
