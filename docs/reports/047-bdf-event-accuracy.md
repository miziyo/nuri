# 047 보고서

## 구현한 것

| 파일 | 변경 |
|---|---|
| `packages/NuriODE/src/bdf.jl`, `bdf_newton.jl`, `bdf_fixed_step.jl` | BDF·NDF 예측값·알려진 항·Newton 잔차를 최근 상태와의 차이로 계산한다. 고정 걸음 BDF도 같은 알려진 항을 쓴다. |
| `packages/NuriODE/src/bdf_history.jl`, `bdf_dense.jl` | 라그랑주 기저의 합이 1임을 이용해 이력 재보간과 조밀 출력을 최근 상태와의 차이로 계산한다. |
| `packages/NuriSystem/src/block_interface.jl`, `NuriSystem.jl`, `simulate.jl` | 블록의 기록 상태를 저장하는 함수와 복원하는 함수를 공개하고, 조밀 출력의 평가와 복사 전후에 호출한다. |
| `packages/NuriNetwork/src/algebraic_solve.jl`, `sparse_algebraic_solve.jl`, `network_block.jl` | 조밀·희소 회로망 작업 공간에 Newton 시작값과 캐시의 저장 배열을 미리 만들고 `copyto!`와 필드 대입으로 저장·복원한다. 희소 경로의 내부 조밀 작업 공간도 처리한다. |
| `packages/NuriODE/test/bdf_difference_form.jl`, `packages/NuriSystem/test/record_independence.jl`, `packages/NuriNetwork/test/recording.jl` 및 각 `test/runtests.jl` | 명세의 단위 테스트 1~7을 추가하고 전체 테스트에 연결했다. |
| `packages/NuriNetwork/test/sparse_network.jl`, `synchronizer.jl`, `benchmarks/bench_synchronizer.jl` | 명세에 지정된 희소·조밀 비교 기준과 사건 수를 반영했다. |

## 테스트 결과

Julia 1.13.3에서 `AGENTS.md`의 `JULIA_DEPOT_PATH`와 `JULIA_LOAD_PATH`를 사용했다.

| 실행 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test/runtests.jl` | 총 14,256개 검사 통과. 패키지 검사 11,537개, 정리 규칙과 공개 문서 검사 2,685개, CLI와 벤치마크 실행 확인 34개를 포함한다. |
| `& $julia --startup-file=no benchmarks/run.jl` | 벤치마크 2,488개 통과 (16분 56초). B3의 DOPRI5·BDF·NDF 사건 수 27개와 B4의 DOPRI5·BDF 사건 수 14개가 모두 명세 표와 같았다. |
| `& $julia --startup-file=no bin/nuri.jl run <케이스.toml>` | BDF·NDF 예제 10개가 HEAD와 수정 후 모두 정상 종료했다. |

새 단위 테스트 7종의 검사 115개가 모두 통과했다. SY1에서 기록 11개와 1,100개의 끝 출력은 조밀 BDF·NDF·DOPRI5, 희소 BDF에서 정확히 같았다. 저장과 복원은 조밀·희소 작업 공간과 내부 조밀 작업 공간이 있는 희소 경로에서 각각 0바이트를 할당했다.

| 정확도 검사 | BDF | NDF |
|---|---:|---:|
| 해석해 대비 x₁ 절대 오차 | 4.075e-9 | 5.821e-10 |
| 해석해 대비 x₂ 상대 오차 | 5.523e-13 | 4.375e-13 |
| DS2 기준해 대비 B1 상대 오차 | 1.192e-10 | 1.388e-10 |
| SY2 기준해 대비 B1 상대 오차 | 5.429e-10 | 1.166e-9 |
| SY1 첫 사건 전 각속도 최대 상대 오차 | 2.842e-14 | 1.119e-14 |

벤치마크 관측 수렴 차수는 격자 검산에서 2.0, 정상 열전도에서 2.00000~2.00134, 비정상 열전도에서 Euler 0.99263~1.00753, Crank–Nicolson 및 시간·공간 동시 세분화에서 2.00000~2.00069였다. 블록 시스템의 관측 차수는 Euler 1.002996~1.011832, Heun 2.01365~2.05616, RK4 3.95475~4.07531이었다. 대수 루프의 RK4 관측 차수는 4.02565~4.09347이었다.

### CLI 출력 비교

HEAD `9e3069e`에서 수정 전에 저장소에 있는 케이스 8개를 실행하고, 열 격자 생성기로 만든 6×6 및 10×10 케이스를 더했다. 수정 후 같은 입력으로 재실행했다. 아래 값은 각 예제의 최종 출력별 `|수정 후 − 수정 전| / |수정 전|` 중 최댓값이다.

| 예제 | 최대 상대 변화 |
|---|---:|
| `magnetic_coil.toml` | 2.515e-15 |
| `rack_and_pinion.toml` | 4.779e-13 |
| `rc_grid_sparse.toml` | 1.457e-12 |
| `rc_ramp.toml` | 7.980e-15 |
| `rectifier.toml` | 3.966e-8 |
| `thermal_mass_convection.toml` | 5.328e-13 |
| `thermal_rc_bdf.toml` | 4.263e-11 |
| `thermal_rc_ndf.toml` | 6.174e-13 |
| 생성 열 격자 6×6 | 4.350e-15 |
| 생성 열 격자 10×10 | 8.876e-15 |

가장 큰 차이는 정류기의 0.04 s 전압 `circuit:1`에서 발생했다. 수정 전 0.9446652654651939 V에서 수정 후 0.9446652280030002 V로 바뀌었다. 같은 시각의 기준해 CSV 값 0.9446652345029699 V 대비 상대 오차는 3.278e-8에서 6.881e-9로 줄었다. 정류기 BDF 벤치마크의 rtol 1e-8 기준해 상대 오차는 5.168e-8로 기존 한계 4e-7 이내다.

검증 로그와 CLI 원본 출력은 `.codex-depot/task047/`에 저장했다.

## 명세와 다른 점

검증에 `AGENTS.md`의 샌드박스 명령인 `test/runtests.jl`을 사용했다. `Pkg.test()`는 검수 에이전트의 샌드박스 밖 실행 항목이다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 CLI 기준 출력 수집에서 케이스를 찾지 못했다 | Windows PowerShell에서 검색 명령의 따옴표가 정규식에 그대로 전달되지 않았다 | 케이스 파일을 PowerShell로 열어 `method` 설정을 검색하고 코드 수정 전에 10개 예제를 실행했다 | 해결 |
| 정류기의 CLI 변화가 다른 예제보다 컸다 | 두 수치 경로를 함께 바꾼 뒤 최종 전압에 3.746e-8 V 차이가 나타났다 | 같은 시각의 전기 기준해 CSV와 전기 벤치마크를 대조해 오차 감소와 기존 한계 충족을 확인했다 | 받아들임 |

## 질문

없음
