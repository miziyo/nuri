# 058d 보고서

Codex 사용량 한도 동안 검수 에이전트가 직접 구현했다 (사용자 결정 2026-12-14).

## 구현한 것

- `packages/NuriNetwork/src/domains.jl`: 분야 `Hydraulic`.
- `packages/NuriNetwork/src/hydraulic_properties.jl`: `HydraulicFluid`, `CustomHydraulicFluid`, 순간 체적 탄성 계수 `hydraulic_bulk_modulus`.
- `packages/NuriNetwork/src/hydraulic_elements.jl`: 조임 2개, 선형 저항, 유체 관성, 막음, 무한 저항, 저항 관.
- `packages/NuriNetwork/src/hydraulic_chambers.jl`: 고정 체적실 (체적·원통, 강체·탄성 벽), 가변 체적실, 피스톤 체적실.
- `packages/NuriNetwork/src/hydraulic_sources_sensors.jl`: 압력·유량·질량 유량 원천 (제어·상수), 압력·유량 센서, Interface (H-IL).
- `packages/NuriNetwork/src/NuriNetwork.jl`: 파일 포함과 내보내기.
- `packages/NuriNetwork/src/network_case.jl`: CLI 형식 17개와 선택 키 4개 (`laminar_spec`, `chamber_specification`, `wall_type`, `cross_section`).
- `packages/NuriNetwork/test/hydraulic.jl`: 단위 테스트 7묶음 74개.
- `benchmarks/hydraulic_fixtures.jl`, `benchmarks/bench_hydraulic.jl`: 시험 모델 H1, H2, H3과 한계.
- `benchmarks/matlab/hydraulic_models.m`, `hydraulic_reference.m`, `simscape_hydraulic.m`: 모델 정의, 독립 기준해, Simscape 모델.
- `benchmarks/data/hydraulic_reference_H1.csv` ~ `_H3.csv`, `simscape_hydraulic_H1.csv` ~ `_H3.csv`.
- `examples/system/hydraulic.toml`: H2 사례 (DOPRI5). `benchmarks/bench_system_speed.jl` 목록에 더함.

## 테스트 결과

- 단위 테스트 (따로 실행): 74개 통과. 정리 규칙 3,677개 통과.
- 전체 실행: `julia --project=. -e "using Pkg; Pkg.test()"` TEST EXIT 0 (107,705개). `julia --project=. benchmarks/run.jl` BENCH EXIT 0 (3,978개). 058c 벤치마크 출력과 비교해 지운 줄 0, 더한 줄 28 (새 `HYDRAULIC` 27줄과 새 예제 구조 줄 1).
- rtol 1e-6, 1e-8, 1e-10의 기준해 상대 오차와 rtol 1e-10의 Simscape 차이:

| 모델 | 방법 | 1e-6 | 1e-8 | 1e-10 | Simscape |
|---|---|---|---|---|---|
| H1 | DOPRI5 | 3.4e-6 | 3.8e-8 | 2.2e-10 | 3.5e-10 |
| H1 | BDF | 8.2e-7 | 1.5e-8 | 3.7e-10 | 2.4e-10 |
| H1 | NDF | 1.1e-6 | 1.4e-8 | 3.1e-10 | 2.2e-10 |
| H2 | DOPRI5 | 9.2e-7 | 2.6e-8 | 1.7e-9 | 1.7e-9 |
| H2 | BDF | 3.3e-6 | 8.3e-8 | 1.8e-9 | 1.2e-9 |
| H2 | NDF | 4.1e-6 | 1.2e-7 | 1.8e-9 | 1.2e-9 |
| H3 | DOPRI5 | 1.0e-6 | 9.6e-9 | 5.9e-11 | 4.3e-10 |
| H3 | BDF | 1.3e-6 | 2.4e-8 | 6.0e-10 | 6.9e-10 |
| H3 | NDF | 1.7e-6 | 3.0e-8 | 5.5e-10 | 6.2e-10 |

- 허용 오차를 100배 줄일 때마다 오차가 약 15~170배 줄어든다.
- 기준해와 Simscape의 차이: H1 3.5e-10, H2 1.7e-9, H3 4.5e-10. 블록 순서를 거꾸로 해도 차이 0.
- 희소·밀집 경로 차이 (rtol 1e-8): H1, H2 0, H3 5.3e-9 Pa 이하.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 변환기 2개의 다른 밀도 모델 | 갇힌 공기 질량 보존 | 058f로 나눔 | 해결 |
| 원천 6개 | 상수·제어 블록이 따로 있음 | `source_type`으로 부품 3개 | 해결 |
| Simscape 연결 규칙 오류 | 유량 센서 핸들 [A, Q, B, M] | 핸들을 하나씩 확인 | 해결 |
| Simscape 체적실 선택값 이름 | 열거형 이름이 다름 | `enumeration`으로 확인 | 해결 |
| H2 출력 열 순서 | 출력 번호와 추가 순서 | 번호를 맞춤 | 해결 |
| 기본 유체만 쓴 H2, H3 | 유체 전달 확인 빈틈 | 사용자 유체를 넣고 다시 측정 | 해결 |
| 한계 지점을 지나지 않는 시험 신호 | 꺾임이 수렴 한계를 흐림 | 닫힌 식 테스트와 Simscape 한 번 확인 | 해결 |
| CLI 키 대부분이 기본값 | 058c와 같은 빈틈 | 모든 키 사례 글 | 해결 |
| 큰 저항 옆 이상 센서에서 가짜 종속 상태 | 검출기의 척도 민감도 (019부터) | 사례 글 배치 바꿈, 개선 목록 ⑩ | 결정 대기 |
| 실행 중 압력 검사, 폐기 예정 경고 | Nuri에 없음 | 옵션 ⑬ | 받아들임 |

자세한 내용은 `docs/problems/058d-hydraulic.md`에 있다.

## 질문

- 058d를 병합할지. 058d 코드는 검수를 통과했고, 문제 10은 019부터 있던 결함이다.
- 종속 상태 검출의 척도 민감도 (문제 10)를 058e 전에 별도 작업으로 고칠지, 개선 단계로 미룰지. 사용자 결정 (2026-12-15): "병합 후 먼저 수정". 058e에서 고치고 변환기는 058f로 옮긴다.
