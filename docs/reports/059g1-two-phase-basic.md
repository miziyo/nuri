# 059g1 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`: 분야 `TwoPhase` (p, ṁ), `TwoPhaseEnergy` (u, Φ), 접미사 `#U`, 공칭값.
- `packages/NuriNetwork/src/physical_network.jl`: 사용자 절점 이름 `…#U` 거부.
- `packages/NuriNetwork/src/thermal_liquid_water.jl`: IF97 영역 1에 엔트로피 출력, 상태를 받는 열전도도 함수 `water_conductivity_from_state`.
- `packages/NuriNetwork/src/two_phase_water.jl`: IF97 영역 2와 영역 4 (포화선), u에서 T 풀이, 물 2상 표 `water_two_phase_raw_tables`.
- `packages/NuriNetwork/src/two_phase_density_derivatives.jl`: 밀도 미분표 `two_phase_density_derivatives` (Simscape `densityDerivatives`의 임계압력 아래 부분).
- `packages/NuriNetwork/src/two_phase_properties.jl`: `TwoPhaseFluid`, 기본 물 물성 `DEFAULT_TWO_PHASE_FLUID`, 조회 함수, 시작 에너지 지정, `TwoPhaseFluidProperties2P`.
- `packages/NuriNetwork/src/two_phase_elements.jl`: 포트 대류, `Reservoir2P`, `Cap2P`, `InfiniteFlowResistance2P`, `FlowResistance2P`, `LocalRestriction2P`, `ConstantVolumeChamber2P`.
- `packages/NuriNetwork/src/two_phase_sensors.jl`: `FlowRateSensor2P`, `PressureInternalEnergySensor2P`.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 9개, 물성 표의 행렬 입력, `energy_spec` 선택값.
- `packages/NuriNetwork/test/two_phase_basic.jl`: 10묶음.
- `examples/system/two_phase_basic.toml` (TP2).
- `benchmarks/two_phase_basic_fixtures.jl`, `bench_two_phase_basic.jl`, `export_two_phase_water.jl`.
- `benchmarks/matlab/two_phase_basic_models.m`, `simscape_two_phase_basic.m`, `two_phase_basic_reference.m`.
- `benchmarks/data/`: 물 표 `two_phase_water_tables.csv`, MATLAB 밀도 미분 표본, Simscape 기록 P1, TP1, TP2, 기준해 TP1, TP2.

## 테스트 결과

- `julia --project=. -e "using Pkg; Pkg.test()"`: 109201개 통과 (68분). 2상 유체 묶음은 165개다.
- `julia --project=. benchmarks/run.jl`: 4217개 통과 (30분). 059f 기록과 비교해 기존 줄은 바뀌지 않았다. 새 줄은 `TWO_PHASE_BASIC` 18줄과 구조 검사 1줄이다.
- 정리 규칙 검사 (`test/cleanup.jl`): 4421개 통과.
- 기준해 (MATLAB ode89, RelTol 1e-13)와의 최대 상대 오차, rtol 1e-6 / 1e-8 / 1e-10:

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| TP1 | 2.0e-4 / 1.1e-6 / 2.8e-8 | 7.9e-6 / 7.3e-8 / 1.9e-9 | 7.5e-6 / 6.9e-8 / 1.6e-9 |
| TP2 | 2.0e-5 / 2.9e-6 / 6.6e-8 | 8.7e-6 / 1.5e-7 / 3.3e-9 | 9.8e-6 / 1.6e-7 / 3.0e-9 |

- Simscape 기록 (ode15s, RelTol 1e-10)과 rtol 1e-10: TP1 최대 2.7e-8 (DOPRI5), TP2 최대 6.6e-8 (DOPRI5). 기준해와 Simscape 기록의 차이는 TP1 1.1e-9, TP2 7.6e-10이다.
- P1 (정적, 30개 값)과 Simscape: 최대 6e-13.
- 허용 오차 수렴: rtol을 100배 줄일 때 BDF 오차는 약 100배 (TP1 7.9e-6 → 7.3e-8 → 1.9e-9) 줄어든다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 구현 에이전트가 없음 | Codex 사용량 한도 | 검수 에이전트가 직접 구현 | 우회 |
| 블록 16개가 한 작업에 너무 큼 | 새 물성, 체적실, 센서, 원천, 관 | g1, g2, g3, 059h로 나눔 | 해결 |
| IF97 문서 계수의 지수가 빠짐 | PDF 글자 추출 | `iapws` 원본 계수를 옮기고 IF97 시험값으로 확인 | 해결 |
| `iapws` 비교의 한계 | 273.15 K 아래 실패, 포화선에서 액체 상 고름 | 그 점을 빼거나 1e-9 K 옮김 | 해결 |
| 2상 체적실 시작값 매개변수 오류 | 시작값이 변수 목표가 아님 | 보통 매개변수로 넣음 | 해결 |
| TP2가 응축하지 않음 | 냉각이 모자람 | 열 저항과 원천 온도를 바꿈 | 해결 |
| 기준해가 매우 느림 | `interp1`, 매번 완전 뉴턴 | 격자 보간기, chord 뉴턴, 뒤에서 실행 | 해결 |
| 기준해 특이 행렬 경고 | 미지수 크기 차이 | 열 크기 맞춤 | 해결 |
| 액체 ∂ρ/∂p와 차분의 차이 | 표 이산화 | MATLAB 함수 값과 비교 | 해결 |
| 닫힌 체적실 절점 u의 차이 | 보정 시간 상수 지연 | 정확한 대류 관계로 검사 | 해결 |
| 첫 TP1 기준해가 30분 넘게 걸림 | 체적실이 포화 액체 근처에 머물러 강성 | 체적실이 혼합물에 머물도록 시험 망을 바꿈 | 우회 |
| 공개 상수의 docstring 없음 | 정리 규칙 검사 실패 | `DEFAULT_TWO_PHASE_FLUID`에 docstring 추가 | 해결 |

자세한 내용은 `docs/problems/059g1-two-phase-basic.md`에 있다.

## 질문

없음.
