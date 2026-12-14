# 058c 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/isothermal_liquid_converters.jl`: 공통 액체 접면 `LiquidInterface`, `TranslationalMechanicalConverterIL`, `RotationalMechanicalConverterIL` (공통 타입 `MechanicalConverterIL{D}`), `TranslationalMechanicalConverterILPB`.
- `packages/NuriNetwork/src/NuriNetwork.jl`: 파일 포함과 내보내기.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 `translational_mechanical_converter_il`, `rotational_mechanical_converter_il`, `translational_mechanical_converter_il_pb`.
- `packages/NuriNetwork/test/il_converters.jl`: 단위 테스트 5묶음 48개.
- `benchmarks/il_converters_fixtures.jl`, `benchmarks/bench_il_converters.jl`: 시험 모델 C1, C2, C3과 한계.
- `benchmarks/matlab/il_converters_models.m`, `il_converters_reference.m`, `simscape_il_converters.m`: 모델 정의, 독립 기준해, Simscape 모델.
- `benchmarks/data/il_converters_reference_C1.csv` ~ `_C3.csv`, `simscape_il_converters_C1.csv` ~ `_C3.csv`.
- `examples/system/il_converters.toml`: C3 사례 (DOPRI5). `benchmarks/bench_system_speed.jl` 목록에 더함.

## 테스트 결과

- 단위 테스트 (따로 실행): 48개 통과. 정리 규칙 3,591개 통과.
- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (107,617개). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (3,941개). 058b 벤치마크 출력과 비교해 지운 줄 0, 더한 줄 28 (새 `IL_CONVERTERS` 27줄과 새 예제 구조 줄 1). 처음 전체 실행은 예제의 희소·밀집 차이로 실패했다 (문제 11).
- rtol 1e-6, 1e-8, 1e-10의 기준해 상대 오차와 rtol 1e-10의 Simscape 차이:

| 모델 | 방법 | 1e-6 | 1e-8 | 1e-10 | Simscape |
|---|---|---|---|---|---|
| C1 | DOPRI5 | 1.4e-5 | 1.3e-7 | 1.3e-9 | 2.8e-8 |
| C1 | BDF | 6.7e-5 | 1.5e-6 | 3.1e-8 | 8.3e-9 |
| C1 | NDF | 6.1e-5 | 1.5e-6 | 3.1e-8 | 8.2e-9 |
| C2 | DOPRI5 | 2.8e-5 | 3.2e-7 | 3.6e-9 | 9.8e-8 |
| C2 | BDF | 1.3e-4 | 3.6e-6 | 9.0e-8 | 3.6e-8 |
| C2 | NDF | 1.3e-4 | 3.8e-6 | 9.3e-8 | 4.0e-8 |
| C3 | DOPRI5 | 7.5e-6 | 5.1e-8 | 3.9e-10 | 3.3e-8 |
| C3 | BDF | 1.7e-5 | 6.3e-7 | 5.8e-9 | 2.7e-8 |
| C3 | NDF | 1.0e-5 | 6.7e-7 | 5.8e-9 | 2.7e-8 |

- 허용 오차를 100배 줄일 때마다 오차가 약 15~150배 줄어든다.
- BDF의 rtol 1e-10, 1e-11, 1e-12 오차: C1 3.1e-8, 4.7e-9, 7.2e-10; C2 9.0e-8, 1.4e-8, 2.0e-9.
- 닫힌 체적의 질량 보존 오차: 1.7e-11 (기본 물성), 3.4e-11 (공기 용해 물성).

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 라이선스 오류 5006 | 도구가 이전 MATLAB 세션에 붙음 | MATLAB 재시작 | 해결 |
| 접면 생성자 충돌 | 기본 생성자와 인자 수가 같음 | `liquid_interface`로 이름 바꿈 | 해결 |
| Simscape 포트 핸들 순서 | 블록과 변위 선택마다 다름 | 생성기에 핸들 번호를 줌 | 해결 |
| Simscape 속도 열 오차 1.0e-7 | ode15s 오차 (RelTol을 10배 줄이면 6.5~7배 줄어듦) | B2 한계를 측정 차이로 정함 | 받아들임 |
| BDF·NDF 오차 9e-8 | 적분기 절단 오차 | 수렴 확인, 개선 단계 | 받아들임 |
| 정리 규칙 3개 실패 | 별칭 타입 문서 없음 | 문서를 별칭 상수에 붙임 | 해결 |
| 예제의 희소·밀집 차이 0.024 Pa | BDF 걸음 선택이 1e-15 입력 차이에 3e-7로 반응 | 예제를 DOPRI5로, 개선 목록 ⑨ | 우회 |
| Simscape 실행 중 체적 검사 | Nuri에 없음 | 옵션 ⑫에 더함 | 받아들임 |

자세한 내용은 `docs/problems/058c-il-mechanical-converters.md`에 있다.

## 질문

없음.
