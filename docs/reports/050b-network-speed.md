# 050b 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/dependent_states.jl` | 모드별 `StructuralCheckCache`에 지지 행의 Jacobian과 여유 판정을 보관한다. 전체 검사의 합산 순서, 판정식, 오류 메시지를 유지하면서 열별 스칼라 누산으로 작업 벡터 두 개를 없앴다. |
| `packages/NuriCore/src/lu_factorization.jl` | 행렬과 순열의 크기를 검사한 뒤 밀집 LU의 반복문에 `@inbounds`를 적용했다. |
| `packages/NuriODE/src/NuriODE.jl`, `dormand_prince.jl`, `dormand_prince_record.jl`, `stepping.jl` | DOPRI5 적분기에 걸음별 보간 자료를 두고, 강성 추정값이 0.5 이하인 걸음에서 기울기 두 개를 추가로 구해 5차 기록 보간에 쓴다. |
| `packages/NuriSystem/src/simulate.jl` | 내부 상태 저장·복원 사이에서 추가 우변을 평가한다. 출력 기록 시각과 걸음 안의 내부 이력 표본 세 곳에 기록 보간을 적용했다. |
| `packages/NuriNetwork/test/network_robustness.jl`, `packages/NuriODE/test/dormand_prince_record.jl`, `packages/NuriODE/test/runtests.jl`, `packages/NuriSystem/test/dense_recording.jl` | 명세의 새 단위 검사를 추가하고 DOPRI5 기록 수 시험의 호출 한계를 1.4배로 적용했다. |

## 테스트 결과

AGENTS.md의 저장소 depot과 패키지 로드 경로로 Julia 1.13.3을 실행했다.

| 실행 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 종료 코드 0. 전체 패키지 12,332개, CLI 32개, 벤치마크 실행 및 수렴 차수 출력 2개, 정리 규칙 및 공개 문서 2,762개가 통과했다. 총 15,128개가 모두 통과했다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 종료 코드 0. 2,697개가 모두 통과했다. 기존 격자 수렴 벤치마크의 관측 차수는 2.0, 2.0이었다. |
| `& $julia --startup-file=no packages/NuriODE/test/runtests.jl` | 종료 코드 0. 새 DOPRI5 기록 보간 검사 335개가 통과했다. |
| 구조 검사와 밀집 기록 시험 개별 실행 | NuriNetwork 구조 검사 16개, NuriSystem 밀집 기록 검사 39개, 기존 NuriNetwork `recording.jl` 검사 34개가 통과했다. 기록 간격 10 → 10,000에서 우변 호출은 DOPRI5 344 → 440, BDF 267 → 267이었다. |

조화 진동자 한 걸음의 관측 차수는 기존 보간에서 4.99766, 4.99942, 새 기록 보간에서 6.00090, 6.00037이었다. 강성 걸음의 기존 보간과의 비트 일치, 호환되는 보간 범위 오류, 같은 걸음에서 추가 우변 호출 2회와 보간 할당 0 B를 확인했다.

`main`(`3362c0afb3dd9f0247d3842f069b6d1914949d0f`)의 기존 벤치마크 로그와 재실행 로그에서 테스트 요약 전 출력 1,624줄을 비교했다. 실행 시간만 달라진 한 줄을 제외하면 차이가 난 313줄 모두 DOPRI5 출력이었다. BDF·NDF 표기 851줄과 고정 간격 표기 90줄의 수치 출력은 문자 단위로 일치했다. 출력에 표시된 사건 수, 사건 시각, 걸음 및 우변 호출 통계도 일치했다.

[전체 테스트](../../.codex-depot/050b-network-speed/full-tests-rerun.log) · [변경본 벤치마크](../../.codex-depot/050b-network-speed/benchmarks-rerun.log) · [main 벤치마크](../../.codex-depot/050b-network-speed/main-bench.log) · [비교 요약](../../.codex-depot/050b-network-speed/bench-diff-rerun.log) · [NuriODE 테스트](../../.codex-depot/050b-network-speed/ode-tests.log) · [구조 검사와 밀집 기록 테스트](../../.codex-depot/050b-network-speed/targeted-tests.log) · [NuriNetwork 기록 회귀 테스트](../../.codex-depot/050b-network-speed/network-recording.log)

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 분리한 `main` 벤치마크가 처음에 시작하지 못했다. | Git의 tar가 Windows 절대 경로를 원격 경로로 해석했다. 첫 복사본에는 패키지 환경을 찾는 데 필요한 루트의 프로젝트 파일과 매니페스트도 빠져 있었다. | Windows tar로 펼치고 같은 커밋의 루트 환경 파일을 복사본에 포함해 벤치마크를 실행했다. | 해결 |
| D2에서 DOPRI5 걸음 끝 상태가 바뀌었다. | `record_dense_history!`의 5차 내부 이력 표본을 `ConstantDelay`가 읽는다. 지연값 `y(t) = x(t − 0.21 s)`가 다음 걸음의 `x′ = 1 − 2y`에 들어간다. | 검수 에이전트가 이력 기록 블록이 있는 시스템에서 의도한 변화임을 확인했다. 명세 `300accc`에 예외가 명시되어 D.2의 내부 표본 세 곳(θ = 0.25, 0.5, 0.75)에 적용한 5차 기록 보간을 유지했다. | 해결 |

이전 재현에서는 `benchmarks/delay_fixtures.jl`의 D2를 `n_steps=100`, `atol=1e-3 × rtol`로 실행했다. 마지막 시각 2.0 s의 `x`는 `Integrator`가 출력하는 걸음 끝 상태다.

| rtol | main의 x(2.0 s) | 변경본의 x(2.0 s) |
|---|---:|---:|
| 1e-6 | 0.5003104278495293 | 0.5003104278352805 |
| 1e-8 | 0.5003104266096153 | 0.5003104266205811 |
| 1e-10 | 0.50031042605587 | 0.5003104260630926 |

세 허용 오차에서 사건 시각은 양쪽 모두 0.21000000000000008 s였다. rtol 1e-10에서 끝 상태의 Float64 비트는 `0x3fe0028b02b83fcc`에서 `0x3fe0028b02b93dec`로 바뀌었다.

## 질문

없음
