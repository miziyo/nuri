# 501 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/tl_pipe_bend.jl`: `PipeBendTL`.
- `packages/NuriNetwork/src/lib_fluid_systems/gas_pipe_bend.jl`: `PipeBendG`.
- `packages/NuriNetwork/src/lib_fluid_systems/il_pipe_bend.jl`: `pipe_bend_half_loss`가 동점성 계수를 인수로 받는다 (기본값은 전과 같음).
- `packages/NuriNetwork/test/lib_fluid_systems/pipe_bends.jl`: 단위 시험 4묶음.
- `benchmarks/lib_fluid_systems/pipe_bends_fixtures.jl`, `bench_pipe_bends.jl`: 시험 모델 B1, B2와 독립 기준해.
- `benchmarks/matlab/simscape_lib_fluid_systems_pipe_bends.m`: Simscape 비교 모델 (PC 큐 `lib_fluid_systems.txt`에 등록).

## 테스트 결과

`julia --project=. test/run_changed.jl`: 작업 폴더 시험, 벤치마크, 정리 규칙 통과.

독립 기준해와의 최대 상대 오차 (행마다 최대 절대 오차 / 행의 최대 크기, 온도 행은 273.15 K를 뺀 값):

| 모델 | 방법 | rtol 1e-6 | rtol 1e-8 | rtol 1e-10 |
|---|---|---|---|---|
| B1 | DOPRI5 | 1.4e-7 | 1.0e-8 | 1.8e-10 |
| B1 | BDF | 1.7e-7 | 4.7e-9 | 1.1e-10 |
| B1 | NDF | 4.0e-7 | 7.4e-9 | 9.9e-11 |
| B2 | DOPRI5 | 5.7e-6 | 3.8e-8 | 3.3e-10 |
| B2 | BDF | 4.9e-6 | 1.1e-7 | 3.0e-9 |
| B2 | NDF | 9.6e-6 | 1.4e-7 | 3.1e-9 |

한계는 측정값의 4배를 유효숫자 1자리로 올린 값이다. Simscape 비교는 PC 큐 결과를 기다린다.

## 명세와 다른 점

압축성 없는 굽은 관의 에너지 압력 상태 시작값 (Simscape (p_A + p_B)/2, Nuri p_nom). [작업 문서](../tasks/501-pipe-bends.md)에 있다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 기체 작은 유량 (1e-6 kg/s)에서 야코비안 시험 1건 어긋남 | 출구 온도 행 잔차가 약 300 K라 차분 반올림 잡음 3e-7이 기울기 5e-4의 허용치보다 큼. h를 바꾸면 해석값과 맞음 | 시험의 잡음 바닥을 행 크기의 1e-6으로 함 | 해결 |
| 압축성 있는 TL을 벤치마크에 넣으면 매우 굳음 | 물 β ≈ 2e9 Pa, 작은 체적 | 벤치마크는 압축성 없는 TL, 단위 시험에서 정상 상태 비교 | 받아들임 |

## 질문

없음.

## Simscape 비교 (2026-12-18, PC)

| 모델 | Nuri와 Simscape 상대 오차 (rtol 1e-10) |
|---|---|
| B1 (TL, 압축성 없음 2개) | 1.2e-10 ~ 2.1e-10 |
| B2 (G, 압축성 1개 + 없음 1개) | 1.5e-9 ~ 4.1e-9 |
| B3 (MA) | 스크립트 매개변수 이름 고침 (`p_init`, `T_init`, `x_w_init`), 다시 실행 대기 |

첫 실행에서 B1은 2.4e-4 차이가 났다. 원인은 압축성 없는 관의 에너지 압력 상태 p_c 시작값이다.
Simscape 원본은 시작 식 p_c(0) = (p_A + p_B)/2를 쓴다. Nuri는 p_nom에서 시작했다.
p_c는 ṗ_c = β α Ṫ로 크게 (수 MPa) 움직이고, 그 경로가 물성표 값을 바꿔 온도 변화율이 달라진다.
Nuri에는 포트 압력으로 시작 상태를 정하는 장치가 없다. 그래서 `PipeBendTL`의 압축성 없는 p_c 시작값을
`initial_pressure_Pa`로 바꿨다 (기본값 101325 Pa는 그대로). B1은 시작 시각의 (p_A + p_B)/2를 준다.
G (`PipeBendG`)는 완전 기체라 같은 차이가 결과에 나타나지 않았다 (B2 1.5e-9).
