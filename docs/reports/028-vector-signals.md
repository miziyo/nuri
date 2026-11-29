# 028 보고서

## 구현한 것

- `packages/NuriSystem/src/signal_vectors.jl`과 `NuriSystem.jl`에 벡터 블록 6개를 구현하고 내보냈다. 열 우선 스칼라 포트, 원소별 출력 의존성, 할당 없는 출력 반복문을 적용했다.
- `packages/NuriSystem/src/signal_linear.jl`에서 StateSpace의 B, C, D를 행렬로 일반화하고 단일 입출력의 덧셈 순서를 유지했다. `signal_case.jl`과 `case_solver.jl`에서 행렬 입력 해석과 새 벡터 블록의 CLI 등록을 추가했다.
- `packages/NuriSystem/test/signal_vectors.jl`과 `runtests.jl`에 단위 테스트 1~6을 추가했다. `examples/system/ps_vector_signals.toml`은 포트별 연결로 V1을 구성한다.
- `benchmarks/vector_fixtures.jl`은 시제품의 블록 이름, 추가 순서, 출력 순서를 재현한다. `bench_signal_vectors.jl`의 B1·B2는 `benchmarks/run.jl`에서 자동으로 실행된다. `bench_system_speed.jl`은 새 예제를 별도의 `MersenneTwister(13)`으로 검사한다.
- `benchmarks/compare/vector_work_precision.jl`에 V1의 정확도와 실행 시간 측정을 추가했다. `alternating_timing.jl`에 `vector` 항목과 dopri5/ode45, bdf/ode15s, ndf/ode15s의 비교 쌍을 등록했다.

## 테스트 결과

`AGENTS.md`에 지정된 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH` 설정으로 다음 명령을 실행했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\vector_work_precision.jl .codex-depot\task028\vector_work_precision.csv
```

- **루트 테스트** — 총 9,791개 검사 통과. 패키지 검사 7,780개에 028 단위 검사 96개와 새 예제의 희소·밀집 BDF 끝 값 비교가 포함된다. NuriNetwork의 예제 순회는 회로망 블록이 있는 사례를 검사한다.
- **벤치마크** — 1,411개 검사 통과. V1의 B1·B2 12개가 모두 명세 한계 안이었다. 새 예제에서 희소 구조 원소 4개를 저장했고 누락은 0개였다. 기존 관측 수렴 차수는 기본 검사에서 `[2.0, 2.0]`, 열전도 공간·시간 검사에서 `[2.000688003950335, 2.0001723307713366, 2.000043108458663]`이었다.
- **출력 비교** — 기존 벤치마크 981줄은 실행 시간 필드 `build_s`를 제외하고 문자 단위로 일치했다. CLI 예제 26개의 출력 전체가 바이트 단위로 일치했다. 026 P2의 이전 StateSpace 구현과 현재 구현은 세 풀이기와 세 허용 오차의 9개 조합에서 모든 기록 출력이 비트 단위로 일치했다.
- **속도 CSV** — 헤더 외 69행을 확인했다. 풀이기마다 23행이며 66행에 유한한 정확도와 양의 실행 시간이 기록됐다. BDF 2행과 NDF 1행은 아래 표의 간격 제한으로 `NaN`이 기록됐다. MATLAB 교대 측정과 속도 판정은 검수 범위다.

| 풀이기 | B1 기준해 상대 오차, rtol 1e-6 | rtol 1e-8 | rtol 1e-10 | B2 Simscape 상대 차이, rtol 1e-10 |
|---|---:|---:|---:|---:|
| DOPRI5 | 5.125024572e-6 | 7.519715590e-8 | 1.289374935e-9 | 1.528268071e-9 |
| BDF | 4.990644461e-6 | 1.160576143e-7 | 2.902821329e-9 | 2.587099289e-9 |
| NDF | 5.560934732e-6 | 1.309314045e-7 | 2.691516225e-9 | 2.424230162e-9 |

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 속도 스크립트 첫 실행에서 모든 점이 `events need at least one guard`로 실패했다 | 026의 통계 수집 경로를 적용했지만 V1에는 감시 함수가 없다 | 속도 스크립트의 정확도 계산도 `simulate`로 실행했다. 통계 열은 시제품과 같이 0으로 기록하고 수정한 스크립트를 실행해 CSV를 확인했다 | 해결 |
| 속도 스크립트에서 가장 엄격한 세 점이 `BDF step size too small`로 종료됐다 | BDF의 rtol 3.162278e-15와 1e-15, NDF의 rtol 1e-15에서 적분 간격 제한에 도달했다 | 명세의 허용 오차를 적용하고 실패한 세 점의 정확도와 시간을 `NaN`으로 기록했다 | 받아들임 |
| 샌드박스에서 루트 `Pkg.test()` 실행을 직접 확인할 수 없다 | 저장소 규칙과 사용자 지시가 샌드박스의 Pkg 실행을 금지한다 | 지정된 루트 `test/runtests.jl`과 전체 벤치마크를 실행했다. 패키지 관리자를 통한 실행 확인은 검수 환경에 남는다 | 우회 |

## 질문

없음.
