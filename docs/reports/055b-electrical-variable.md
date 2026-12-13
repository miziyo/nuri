# 055b 보고서

## 구현한 것

| 파일 | 내용 |
| --- | --- |
| `packages/NuriNetwork/src/electrical_switching.jl` | 전기 스위치와 가변 저항의 모드, 감시 함수, 회로망 조립식을 구현했다. |
| `packages/NuriNetwork/src/electrical_nonlinear_elements.jl` | 멤리스터의 창 함수와 전기·열 저항 `ElectricalThermalResistor`의 전기 및 열 방정식을 구현했다. |
| `packages/NuriNetwork/src/electrical_mutual_inductor.jl` | 두 권선의 흐름량과 결합 인덕턴스 행렬로 전류의 시간 미분을 계산한다. |
| `packages/NuriNetwork/src/NuriNetwork.jl`, `network_case.jl` | 다섯 부품을 공개하고 CLI 키를 등록했다. 전기·열 저항의 CLI 타입은 `thermal_resistor`다. |
| `examples/system/switched_rc.toml` | C1 스위치 RC 회로와 50 Hz 제어 신호를 추가했다. |
| `packages/NuriNetwork/test/electrical_variable.jl`, `runtests.jl` | 명세의 단위 테스트 1~10을 추가했다. |
| `benchmarks/electrical_variable_fixtures.jl`, `bench_electrical_variable.jl` | C1~C5 회로와 기존 기준해·Simscape CSV를 사용해 B1·B2를 검증한다. |
| `benchmarks/compare/electrical_variable_work_precision.jl`, `compare/alternating_timing.jl` | C1·C2·C3·C5의 정확도별 측정과 교대 측정 항목을 추가했다. |
| `benchmarks/bench_system_speed.jl` | 별도 난수열을 사용하는 예제 목록에 `switched_rc`를 추가했다. |

## 테스트 결과

Julia 1.13.3과 `AGENTS.md`의 depot 및 load path 설정을 사용했다. 구현 전 벤치마크와 CLI는 명세 커밋 직전의 `ec80997`을 `.codex-depot/055b-pre-spec`에 추출해 실행했다. 루트 테스트는 샌드박스 지침의 직접 실행 경로로 검증했다.

| 실행 | 결과 |
| --- | --- |
| `julia --startup-file=no test/runtests.jl` | 총 18,110개가 통과했다. 전체 패키지 검사 15,014개, 벤치마크 재실행과 수렴 차수 검사 2개, 정리 검사 3,062개 및 CLI 검사를 포함한다. 종료 코드는 0이었다. |
| `julia --startup-file=no .codex-depot/055b-focused-tests.jl` | 055b 검사 137개가 모두 통과했다. 멤리스터는 명세의 창 함수와 포화 범위 `[0.99, 1 + 1e-9]`를 사용했다. |
| `julia --startup-file=no benchmarks/run.jl` | 구현 전 3,335개, 구현 후 3,396개가 모두 통과했다. 새 B1 45개와 B2 15개에서 `rtol=1e-10`의 최대 상대 오차는 기준해 대비 `6.922303038e-9`, Simscape 대비 `7.147856257e-9`였다. 둘 다 C3 NDF 결과다. |
| 구현 전후 벤치마크 출력 비교 | `SPARSE_NETWORK B4`의 실행 시간 필드를 제외한 기존 출력 2,032줄이 순서와 문자열까지 같았다. 추가 출력은 `ELECTRICAL_VARIABLE` 45줄과 `ELECTRICAL 구조 switched_rc 저장 원소: 1 누락: 0` 1줄이었다. 합계 행은 위 벤치마크 검사 수를 반영한다. |
| 구현 전후 CLI 예제 비교 | 기존 45개 예제의 출력과 종료 코드가 모두 같았다. 새 예제는 사건 4개와 종료 코드 0을 기록했다. |

055b에는 새 격자 수렴 검사가 없다. 기존 벤치마크의 관측 수렴 차수 `[2.0, 2.0]`은 구현 전후 동일했다. 루트 테스트의 기존 DOPRI5 한 걸음 보간 관측 차수는 `[6.00089794132432, 6.0003694954664555]`였다.

`julia --startup-file=no benchmarks/compare/electrical_variable_work_precision.jl .codex-depot/055b-work-precision.csv`를 한 번 실행했다. C3 BDF의 `rtol=1e-15`에서 끝나지 않아 실행을 중단했다. 동일한 풀이 경로를 따로 관찰했을 때 1,000만 걸음 뒤 시각은 `2.9344059387820278e-6 s`였고, 목표 시각은 2 s였다. 별도 관찰은 `.codex-depot/055b-c3-progress.log`에 남겼다.

예상 CSV 277줄 중 실제 파일은 0줄이었다. 중단 전 표준 출력 `.codex-depot/055b-final-work-precision.log`에는 측정점 183개가 남았다. 176개는 결과를 냈고 아래 7개는 최소 걸음 오류로 `NaN`을 반환했다. 중단한 C3 BDF 점에는 반환값이 없으며 뒤의 92개 점은 실행되지 않았다.

| 회로 | 방법 | rtol | 최소 걸음 오류 시각 [s] |
| --- | --- | --- | --- |
| C1 | BDF | `3.1622776601683794e-15` | `0.001668719072883673` |
| C1 | BDF | `1e-15` | `0.0016667204259211562` |
| C1 | NDF | `3.1622776601683794e-15` | `0.0016671287845969175` |
| C1 | NDF | `1e-15` | `0.0016671145056577385` |
| C2 | BDF | `3.1622776601683794e-15` | `2.5049237572953693e-6` |
| C2 | BDF | `1e-15` | `2.4218304671614656e-7` |
| C2 | NDF | `1e-15` | `1.7994271292665714e-7` |

## 명세와 다른 점

정확도별 측정 CSV 277줄을 생성하지 못했다. 위 결과는 한 번의 실행에서 실제로 확인한 값이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| 이전 작업에서 기존 열 격자 벤치마크와 새 부품 테스트가 `UndefVarError`로 멈췄다. | 두 패키지가 서로 다른 타입을 `ThermalResistor`로 내보냈다. | 갱신된 명세에 따라 새 부품의 타입, 등록, 테스트, 회로 정의를 `ElectricalThermalResistor`로 바꿨다. | 해결 |
| 이전 기준본 압축 해제에서 드라이브 문자를 원격 호스트로 해석했다. | `tar`에 Windows 드라이브 문자가 든 절대 경로를 전달했다. | 기준본 압축과 추출에 저장소 기준 상대 경로를 사용했다. | 해결 |
| 회로 fixture의 첫 줄이 저장소 정리 검사 형식과 달랐다. | 모듈 선언으로 시작했다. | 회로와 CSV의 역할을 설명하는 머리 주석을 추가했다. 정리 검사 3,062개가 통과했다. | 해결 |
| C1과 C2의 측정점 7개에서 풀이가 종료됐다. | 극소 허용 오차에서 BDF·NDF가 최소 걸음 경계에 도달했다. | 측정 코드에서 명세대로 예외를 받아 `NaN` 결과를 반환했다. | 받아들임 |
| C3 BDF의 `rtol=1e-15`에서 CSV 생성이 끝나지 않았다. | 풀이기가 예외 없이 극소 걸음을 계속 받아들였다. | 한 걸음씩 관찰해 진행량을 확인한 뒤 측정을 중단했다. | 결정 대기 |

## 질문

C3 BDF의 `rtol=1e-15`처럼 예외 없이 진행하지만 측정이 끝나지 않는 점은 어떤 기준에서 중단해 `NaN`으로 기록할까? 현재 명세에는 이런 점의 중단 기준이 없다.
