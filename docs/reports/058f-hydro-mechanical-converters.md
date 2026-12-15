# 058f 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/hydraulic_converters.jl`: `TranslationalHydroMechanicalConverter`, `RotationalHydroMechanicalConverter` (공통 타입 `HydroMechanicalConverter{D}`)와 혼합 밀도 비 `hydraulic_density_ratio`.
- `packages/NuriNetwork/src/NuriNetwork.jl`: 포함과 내보내기.
- `packages/NuriNetwork/src/network_case.jl`: 사례 파일 타입 `translational_hydro_mechanical_converter`, `rotational_hydro_mechanical_converter`.
- `packages/NuriNetwork/test/hydraulic_converters.jl`: 7묶음 58개.
- `benchmarks/hydraulic_fixtures.jl`, `benchmarks/bench_hydraulic.jl`: 시험 모델 H4 (병진), H5 (회전).
- `benchmarks/matlab/hydraulic_models.m`, `hydraulic_reference.m`, `simscape_hydraulic.m`: H4, H5와 모델 고르기 인수.
- `benchmarks/data/hydraulic_reference_H4.csv`, `H5.csv`, `simscape_hydraulic_H4.csv`, `H5.csv`.

## 테스트 결과

- 전체 실행: TEST EXIT 0 (108,095개), BENCH EXIT 0 (4,002개). 058e 벤치마크 줄은 그대로이고 H4, H5 줄 18개가 늘었다.
- 독립 기준해와의 상대 오차 (rtol 1e-6 / 1e-8 / 1e-10):

| 모델 | DOPRI5 | BDF | NDF |
|---|---|---|---|
| H4 | 1.3e-5 / 4.2e-8 / 2.0e-10 | 3.4e-6 / 8.9e-8 / 9.3e-10 | 3.6e-6 / 7.6e-8 / 1.5e-9 |
| H5 | 2.0e-5 / 2.3e-7 / 1.5e-9 | 8.5e-7 / 2.6e-8 / 6.0e-10 | 9.9e-7 / 2.6e-8 / 6.1e-10 |

- Simscape (ode15s RelTol 1e-10)와의 차이 (rtol 1e-10): H4 1.6e-9 이하, H5 2.7e-9 이하. Simscape 자체가 기준해와 H4 1.6e-9, H5 2.6e-9 다르다.
- 닫힌 식: 압축성 없는 변환기의 속도와 유량 (rtol 1e-10), 막힌 압축성 변환기의 (ρ/ρ₀) V 보존 (rtol 1e-9).

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 변환기 밀도 식이 체적실과 다름 | Simscape가 따로 정의 | 전용 함수, 기준해는 복소 단계 미분 | 해결 |
| 포트 핸들 순서 | [C, A, R, 입력] | 핸들마다 연결해 확인 | 해결 |
| compressibility 값 이름 | `simscape.enum.onoff.on` | 이름 바꿈 | 해결 |
| 시험 모델의 음압 | 체적실을 접지로 뺌 | 상수 압력 원천에 연결 | 해결 |
| 058d 테스트에 H4, H5가 들어감 | 공유 모델 목록 | 그대로 둠 | 받아들임 |

자세한 내용은 `docs/problems/058f-hydro-mechanical-converters.md`에 있다.

## 질문

없음.
