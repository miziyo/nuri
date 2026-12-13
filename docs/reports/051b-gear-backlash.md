# 051b 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriNetwork/src/gear_backlash.jl`, `NuriNetwork.jl` | `SimpleGearBacklash`를 추가했다. 손실 모델 다섯 개와 Hard Stop 모델 네 개, 스칼라 평가·감시·상태 미분, 해석적 Jacobian, 충돌 접선과 열 항을 구현했다. |
| `packages/NuriNetwork/src/thermal_elements.jl`, `component_interface.jl` | 열 질량의 온도를 충격량 상태로 등록했다. 새 기어는 기존 `LossGear` 인터페이스로 `ThermalGear`에 연결된다. |
| `packages/NuriNetwork/src/network_case.jl`, `examples/system/gear_backlash.toml` | CLI의 `enable_backlash`와 백래시 매개변수, BL4 예제를 추가했다. |
| `packages/NuriNetwork/test/gear_backlash.jl`, `runtests.jl` | 검사·조립·미분·충돌 해석해·기준해·희소/조밀·할당·CLI 검사를 등록했다. |
| `benchmarks/gear_backlash_fixtures.jl`, `bench_gears_backlash.jl`, `bench_system_speed.jl` | BL1~BL10 회로망과 기준 CSV 비교, B1~B3 검사, BL4 예제 구조 검사를 추가했다. |
| `benchmarks/compare/gears_backlash_work_precision.jl`, `alternating_timing.jl` | 670개 측정점의 CSV 생성과 교대 측정 스크립트의 051b 경로를 등록했다. |

## 테스트 결과

AGENTS.md의 `JULIA_DEPOT_PATH`와 `JULIA_LOAD_PATH` 설정에서 Julia 1.13.3으로 실행했다.

| 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test\runtests.jl` | 패키지 검사 14,653/14,653, 기본 CLI 12/12, 내장 벤치마크 검사 2/2가 통과했다. 정리 검사 두 건에서 종료 코드 1을 반환했다. 수정 후 해당 구간을 재실행해 정리 검사 2,936/2,936과 나머지 CLI 검사를 모두 통과했다. |
| `& $julia --startup-file=no benchmarks\run.jl` | 3,202/3,202 통과. 새 B1~B3 144개를 포함한다. |
| `& $julia --startup-file=no bin\nuri.jl run examples\system\gear_backlash.toml` | BL4가 4 s까지 종료했다. 사건 35개로 fixture와 기록이 일치했다. |
| `& $julia --startup-file=no benchmarks\compare\gears_backlash_work_precision.jl .codex-depot\051b-gears-backlash-work-precision.csv` | 종료 코드 0. 머리글 1줄과 데이터 670줄을 썼다. |

- 백래시 단위 검사 1,478개와 기존 Hard Stop 충돌 검사 85개가 통과했다. `evaluate!`, `guards!`, `state_derivatives!`는 지정한 세 조합에서 각각 0 B를 할당했다. 기존 비관성 상태 되맞춤 오류 검사도 통과했다.
- B1의 기준해 최대 상대 오차는 BL7 DOPRI5 `rtol=1e-6`에서 `8.873861894e-5`였다. `rtol=1e-10`의 최대는 BL3 BDF의 `1.720610171e-8`였다. B2 판정 대상의 Simscape 최대 상대 차이는 BL7 DOPRI5의 `1.381906082e-8`였다. B3 사건 수는 세 방법에서 BL1~BL10 순으로 `70, 29, 109, 35, 33, 29, 109, 38, 45, 60`이었다.
- 기준 브랜치와 기존 벤치마크 수치 출력 1,841줄을 대조했다. 실행 시간과 새 출력을 제외한 모든 줄이 문자 단위로 같았다. 기존 예제 43개의 CLI 요약과 시스템 기록·사건의 SHA-256 대조도 일치했다.
- 기존 수렴 검사의 관측 차수는 MMS 공간 오차에서 `2.00134, 2.00033, 2.00008`이었다. DOPRI5 한 걸음 보간 검사는 4차 보간에서 `4.99766, 4.99942`, 5차 보간에서 `6.00090, 6.00037`이었다.
- 로그는 `.codex-depot/051b-tests-final.log`, `.codex-depot/051b-benchmarks-final.log`, `.codex-depot/051b-root-replay.log`, `.codex-depot/051b-work-precision.log`에 있다. `Pkg.test()`는 검수 환경에서 실행하는 항목이다.

### Work-precision 실패점

실패 20점의 공통 조건은 `m=46`, `rtol=3.1622776601683794e-15`, `atol=1e-3 × rtol`이다. 모두 `BDF step size too small`로 끝나 CSV의 `scd`와 `time_s`에 `NaN`을 기록했다. 표의 값은 수정본에서 재검증한 실패 시각 [s]이다.

| 모델 | BDF | NDF |
|---|---:|---:|
| BL1 | 0.03656529767746286 | 0.036565297724768714 |
| BL2 | 0.0949986885757435 | 0.09499868858842199 |
| BL3 | 0.027258956276048022 | 0.027258956268285138 |
| BL4 | 0.02673549810421671 | 0.026735498104168823 |
| BL5 | 0.03446652789869943 | 0.034466527877338136 |
| BL6 | 0.015712077519988255 | 0.01571207095447342 |
| BL7 | 0.11688790158556815 | 0.11688790158533494 |
| BL8 | 0.027714206365306346 | 0.027714206363704152 |
| BL9 | 2.8725866300551778e-5 | 0.017243552188617006 |
| BL10 | 0.027862908573361943 | 0.027862908637514436 |

## 명세와 다른 점

시간을 잰 1회 실행은 BL7의 희소 경로 사건 수 수정 전에 시작했다. CSV에는 그 실행의 시간과 정확도가 담겨 있다. 수정본으로 시간 측정 없이 670점을 재계산해 실패점 20개가 동일함을 확인했다. 성공점 중 47개의 `scd` 표기값이 달라졌다. 최종 코드의 속도 판정은 검수 단계에서 한다.

루트 실행에서 정리 검사 두 건을 고친 뒤, 정리 검사와 루트 CLI 구간을 원문 그대로 재실행했다. 마지막 변경 후 백래시 단위 검사 1,478개와 B1~B3 144개도 재실행해 통과했다. B1~B3의 출력 90줄은 전체 벤치마크 실행과 일치했다. 루트 명령의 결과는 전체 실행과 구간 재실행 로그에 나뉘어 있다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 루트 정리 검사 두 건 실패 | 새 소스 첫 줄에 주석이 없었고 CLI 논리값 비교가 정리 검사의 금지 표기와 겹쳤다. | 한국어 파일 주석을 추가하고 논리값과 문자열을 명시적으로 처리했다. 정리 검사와 뒤따르는 CLI 검사를 재실행했다. | 해결 |
| BL7 희소 경로에서 109개 중 108개 사건 기록 | 약 1.22214 s에서 벽 힘과 토크 감시의 동시 영교차를 찾는 동안 전이 힘과 토크의 계산 순서가 시제품과 달랐다. | 벽 방향 전이 거리의 자름과 감시 토크 `t_B/c` 계산을 시제품에 맞췄다. 희소·조밀 경로 모두 109개를 기록했다. | 해결 |
| 기준 벤치마크의 예제 구조 검사 중단 | 기준 코드로 시작한 프로세스가 작업 폴더에 추가된 BL4 예제를 읽었다. | `HEAD`에서 읽기 전용으로 추출한 코드와 예제로 구조 검사를 따로 실행해 기준 출력을 완성했다. | 해결 |
| CLI 기준본의 의존 패키지 로딩 오류 | 패키지 폴더만 추출한 경우 Julia가 기준본의 작업 공간 의존성을 해석하지 못했다. | 기준본의 루트 프로젝트 파일과 매니페스트를 함께 추출해 CLI 대조에 사용했다. | 해결 |
| 보조 검증 스크립트 호출 오류 | PowerShell이 `-e` 인자의 따옴표를 없앴고 파일 실행 정책이 별도 `.ps1` 호출을 막았다. | Julia 검사는 `.jl` 파일로 실행하고 로그 비교는 PowerShell 명령으로 직접 실행했다. 루트 구간 재실행이 참조하는 정리 검사에는 저장소 기준 경로를 지정했다. | 해결 |
| BDF·NDF의 최저 허용치에서 실패 | 명세에 기록된 최소 걸음 크기 한계에 도달했다. | 실패를 CSV에 기록하고 수정본에서도 같은 20점에서 실패함을 확인했다. | 받아들임 |

## 질문

없음
