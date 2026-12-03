# 048 보고서

## 구현한 것

| 파일 | 변경 |
|---|---|
| `packages/NuriNetwork/src/modal_dog_clutch.jl` | 규칙 1에서 결합 위치가 앞 멈춤의 2 ulp 범위에 있고 링 속도가 0이면 잠김과 앞 접촉을 함께 선택한다. 당기는 힘에 의한 떠남은 기존 규칙 7이 처리한다. |
| `packages/NuriNetwork/test/modal_dog_clutch.jl` | 앞 멈춤 시작 단위 테스트 1~11을 추가하고, 명세에 따라 FA~FH와 MD2의 사건 수를 반영했다. |
| `benchmarks/modal_dog_clutch_fixtures.jl`, `benchmarks/bench_modal_dog_clutch.jl` | Simscape 검은 상자 시험 FA~FH를 연결하고 위치·토크·각속도 차이, 사건 수, 제외 기록 수를 검사한다. |
| `benchmarks/synchronizer_fixtures.jl`, `benchmarks/bench_synchronizer.jl` | Dynamic modal dog가 앞 멈춤에서 출발하는 SI2를 처음 상태 시험에 추가했다. |

## 테스트 결과

Julia 1.13.3에서 `AGENTS.md`의 `JULIA_DEPOT_PATH`와 `JULIA_LOAD_PATH`를 사용했다.

| 실행 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 14,282개 통과. 전체 패키지 검사 11,563개, 정리 규칙과 공개 문서 검사 2,685개, CLI·벤치마크 실행 검사 34개를 포함한다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 2,572개 통과. Julia가 출력한 실행 시간은 15분 23.6초였다. |
| `& $julia --startup-file=no bin/nuri.jl run examples/system/<이름>.toml` | 수정 전후 모두 정상 종료했고 예제 두 개의 표준 출력이 문자 단위로 같았다. |

Modal Dog Clutch 테스트 파일을 별도로 실행해 230개 검사가 모두 통과하는 것도 확인했다. 새 단위 테스트 1~11은 해석해, 접촉 유지, 힘과 속도 허용치, 음의 방향, 2 ulp 경계, 시작 속도, 희소·조밀 풀이, TOML 케이스를 검사한다.

### 새 Simscape 비교

FA~FH의 최대 토크 차이는 `7.851e-17 N·m`, 최대 각속도 차이는 `3.900e-17 rad/s`였다. 두 풀이기의 제외 기록 수는 모든 새 케이스에서 0이었다.

| 케이스 | DOPRI5 최대 위치 차이 [m] | BDF 최대 위치 차이 [m] | 사건 수 (DOPRI5, BDF) |
|---|---:|---:|---:|
| FA | 6.659e-13 | 2.114e-12 | 2, 2 |
| FB | 1.162e-12 | 9.927e-13 | 0, 0 |
| FC | 0 | 0 | 0, 0 |
| FD | 0 | 0 | 0, 0 |
| FE | 1.143e-13 | 1.546e-12 | 0, 0 |
| FF | 1.143e-13 | 1.546e-12 | 0, 0 |
| FG | 3.443e-14 | 1.486e-12 | 0, 0 |
| FH | 1.810e-12 | 3.381e-12 | 2, 2 |

SI2의 Simscape 대비 최대 상대 오차는 DOPRI5에서 `5.732e-10` (사건 16개), BDF에서 `4.908e-9` (사건 17개)였다. 둘 다 `2e-8` 이내였다. MD2는 DOPRI5·BDF·NDF와 세 상대 허용치의 조합 9개 모두 사건 6개였고 기존 오차 한계를 만족했다.

기존 벤치마크의 관측 수렴 차수는 격자 검산에서 2.0, 정상 열전도에서 2.00000~2.00134, 비정상 열전도에서 Euler 0.99263~1.00753 및 Crank–Nicolson·시간과 공간 동시 세분화 2.00000~2.00069였다. 블록 시스템에서 Euler 1.00300~1.01183, Heun 2.01365~2.05616, RK4 3.95475~4.07531이었고, 대수 루프의 RK4는 4.02565~4.09347이었다.

### CLI 출력 비교

수정 전 기준은 작업 브랜치의 HEAD `6f2a940`이다. 같은 케이스를 수정 후 다시 실행해 최종 시각, 모든 출력, 사건 수가 포함된 표준 출력 전체를 비교했다.

| 예제 | 마지막 시각 [s] | 사건 수 | 출력 변경 |
|---|---:|---:|---|
| `examples/system/modal_dog_clutch.toml` | 4.0 | 12 | 없음 |
| `examples/system/synchronizer.toml` | 3.0 | 47 | 없음 |

검증 로그는 `.codex-depot/048-tests.log`와 `.codex-depot/048-benchmarks.log`에 저장했다.

## 명세와 다른 점

구현 차이는 없다. 샌드박스에서는 `AGENTS.md`에서 지정한 루트 `test/runtests.jl`로 전체 테스트를 실행했다. `Pkg.test()`는 검수 에이전트의 샌드박스 밖 실행 항목이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 이전 실행에서 `5. 사건과 막힘`의 FA~FH 사건 수를 정할 수 없었다. | `MODAL_PROBE_NAMES`에 새 시험을 더하면 기존 반복문이 이들의 `expected_events` 값도 읽는데 기존 변경 지시에는 그 값이 없었다. | `6f2a940`의 「기존 테스트 변경」에서 확정한 FA~FH 순서의 `2, 0, 0, 0, 0, 0, 0, 2`를 추가했다. | 해결 |

## 질문

없음
