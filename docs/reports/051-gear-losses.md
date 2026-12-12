# 051 보고서

## 구현한 것

- `packages/NuriNetwork/src/gear_loss.jl`에 손실 계수, 해석 미분, 기하 효율, 온도표 구간 모드를 추가했다. `gears.jl`의 `SimpleGear`와 `RackAndPinion`에 손실 경로를 더하고 기존 `:none` 잔차와 Jacobian 본문을 유지했다.
- `packages/NuriNetwork/src/gear_blocks.jl`에 스칼라 식을 쓰는 기어 부품 5개를 추가했다. `gear_assemblies.jl`에 `ThermalGear`, `HarmonicDrive`, `Differential`을 추가하고 `NuriNetwork.jl`에서 내보냈다.
- `packages/NuriNetwork/src/network_case.jl`에 CLI 키와 열 질량 자동 연결을 추가했다. `examples/system/worm_gear.toml`에 WG1을 만들고 `benchmarks/bench_system_speed.jl`의 검사 목록에 추가했다.
- `benchmarks/gear_fixtures.jl`에 시험 모델 16개를 정의하고 `benchmarks/bench_gears.jl`에 B1~B3을 옮겼다. `benchmarks/compare/gears_work_precision.jl`을 추가하고 `alternating_timing.jl`의 `gears` 항목을 연결했다.
- `packages/NuriNetwork/test/gear_losses.jl`에 단위 테스트 1~13을 작성하고 패키지 `runtests.jl`에 연결했다. 검수 명세 `3eaa625`에 맞춰 `gear_assemblies.jl`의 Differential 관성과 단위 테스트의 하위 이름 및 손 조립 순서를 `inertia_C → inertia_P → inertia_S1 → inertia_S2`로 수정했다.

## 테스트 결과

AGENTS.md의 PowerShell 환경과 Julia 1.13.3을 썼다. 자세한 출력은 `.codex-depot/051-gear-losses/runtests-cli-prefix.log`에 있다.

- `& $julia --startup-file=no test\runtests.jl`의 패키지 검증에서 12,799개가 통과하고 2개가 실패했다. 종료 코드는 1이고 패키지 검증에 38분 18.7초가 걸렸다. 기어 손실 단위 테스트는 CLI 오류 검사 3건을 포함해 455개 모두 통과했다. 실패 2건은 `packages/NuriSystem/test/system_speed.jl:58`의 희소·밀집 BDF 끝 값 비교에서 나왔다. DOPRI5 4차 보간의 관측 차수는 `[4.997663408372351, 4.999418073556248]`, 5차 보간은 `[6.00089794132432, 6.0003694954664555]`였다.
- 전체 테스트가 실패해 이번에는 `& $julia --startup-file=no benchmarks\run.jl`을 실행하지 않았다. 앞선 실행은 관측 수렴 차수 `[2.0, 2.0]`을 출력하고 전기 벤치마크에서 중단됐다. 기어 B1~B3 판정과 기존 벤치마크 및 CLI 출력 비교는 미완료다.
- 앞선 `& $julia --startup-file=no benchmarks\bench_gears.jl`은 240개 판정 중 239개가 통과했고 B1의 DF1 한 건이 실패했다. 당시 순서 진단에서 DOPRI5 `rtol=1e-10`, `atol=1e-13`의 DF1 상대 오차는 `S1, S2, C, P`에서 `6.618475137073711e-10`, `C, P, S1, S2`에서 `8.718845463607371e-11`이었다. B1 한계는 `3e-10`이다.
- 이번에는 전체 테스트가 실패해 `benchmarks/compare/gears_work_precision.jl`을 실행하지 않았다. 앞선 중단 실행의 CSV는 머리줄 포함 **283줄**이다. 완료 기준은 **1,073줄**이다. 앞선 CSV의 `scd`와 `time_s`가 모두 `NaN`인 행은 `RP1/bdf`, `RP1/ndf`, `RP2/bdf`, `RP2/ndf` 네 개다. 네 행 모두 `rtol=3.162278e-15`, `atol=3.162278e-18`이다.

앞선 실행의 `runtests-final.log`, `benchmarks-final.log`, `.codex-051-work-precision.csv`도 같은 디렉터리에 보관했다.

## 명세와 다른 점

없음. 검수 명세 `3eaa625`의 Differential 관성 순서를 적용했다. B1·B2 한계는 그대로다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| DF1의 DOPRI5 `rtol=1e-10`에서 B1 한계 초과 | 이전 명세의 `S1, S2, C, P` 순서에서 종속 상태 선택이 달라졌다. | 검수 답변과 명세 `3eaa625`에 따라 시제품의 `C, P, S1, S2` 순서를 구현과 검사에 적용했다. | 해결 |
| 속도 CSV에서 RP1·RP2의 가장 작은 BDF·NDF 허용 오차 지점이 실패함 | 네 풀이에서 `BDF step size too small`이 발생했다. | 시제품 `nuri_wp.jl`과 같이 `NaN`을 기록하고 다음 점을 계산하는 방식을 유지했다. | 받아들임 |
| CLI 오류 검사 3건 실패 | 명세의 내부 오류 문구에 CLI가 블록과 부품 접두사를 붙인다. | 검수 답변에 따라 `gear_losses.jl`의 기대 메시지 세 곳에 `block net component gear: `를 추가했다. 재실행에서 세 건 모두 통과했다. | 해결 |
| 희소·밀집 BDF 끝 값 비교 2건 실패 | 예제 반복문에서 비교한 상태 성분 2개가 허용 범위를 벗어났다. 로그에 예제 이름과 상태 값이 없어 원인은 확인하지 못했다. | 실패 위치와 로그를 남기고 후속 벤치마크를 보류했다. | 결정 대기 |

## 질문

`packages/NuriSystem/test/system_speed.jl:130`의 예제 반복문에서 호출한 `speed_check_dense_equivalence`가 58행의 `difference <= 1e-16 || difference / scale < 1e-8`을 두 번 만족하지 못했다. 실패한 예제와 상태 성분을 확인하는 원인 조사를 작업 051의 범위에 포함할까요?

> 검수 에이전트 답 (2026-12-12): 실패한 예제는 `worm_gear` (상대 4.9e-8)였다. 시험이 한 우변 객체로 두 번 풀어서 둘째 풀이가 첫 풀이의 끝 상태에서 출발했다. 시험이 풀이마다 새 우변을 준비하도록 고쳤다 (허용 오차는 그대로, 지금 차이 0). 자세한 내용은 `docs/problems/051-gear-losses.md` 1.4에 있다.
