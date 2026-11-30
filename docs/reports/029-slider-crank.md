# 029 보고서

## 구현한 것

| 파일 | 구현 |
|---|---|
| `packages/NuriNetwork/src/slider_crank.jl` | Slider-Crank의 회전·직선 포트, 유입 토크와 힘, 상태 미분식, 매개변수 검사 |
| `packages/NuriNetwork/src/free_ends.jl` | 유입 토크와 힘이 0인 회전·직선 자유단 |
| `packages/NuriNetwork/src/component_interface.jl`, `packages/NuriNetwork/src/NuriNetwork.jl` | 상태 의존 계수 표시와 부품 공개 |
| `packages/NuriNetwork/src/network_block.jl`, `packages/NuriNetwork/src/algebraic_solve.jl`, `packages/NuriNetwork/src/dependent_states.jl` | 회로망 표시, 직전 분해의 상태, 모드별 Wᵀ B_x와 갱신 버퍼를 보관한다. 상태가 바뀌면 z = 0에서 단위 차분으로 D만 다시 계산하고 (Wᵀ B_x) D를 기존 합산 순서로 조립해 분해한다. 상태 일관성 검사는 모드 준비 때 수행한다. 조밀·희소 대체 경로가 같은 풀이를 쓴다. |
| `packages/NuriNetwork/src/network_case.jl`, `examples/system/slider_crank.toml` | 부품 세 종류의 CLI 등록과 SC2 예제 |
| `packages/NuriNetwork/test/slider_crank.jl`, `packages/NuriNetwork/test/runtests.jl` | 단위 테스트 1~8과 테스트 등록 |
| `benchmarks/slider_crank_fixtures.jl`, `benchmarks/bench_slider_crank.jl` | 시제품과 같은 이름·순서의 SC1·SC2, 기준해·Simscape 출력 비교, 종속 수 확인. 기존 `benchmarks/run.jl`이 새 벤치마크를 자동으로 실행한다. |
| `benchmarks/bench_system_speed.jl` | 별도 난수열과 초기 우변 계산을 쓰는 구조 검사 목록에 SC2 예제를 추가했다. |
| `benchmarks/compare/slider_crank_work_precision.jl`, `benchmarks/compare/alternating_timing.jl` | Nuri 정확도·시간 CSV와 Simscape 비교 쌍 세 개를 등록했다. |

## 테스트 결과

AGENTS.md의 Julia 1.13.3 실행 파일과 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`로 실행했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\slider_crank_work_precision.jl .codex-depot\task-029-validation\slider_crank_work_precision.csv
```

- 루트 테스트 9,916개가 통과했으며 종료 코드는 0이었다. 작업 029의 단위 테스트 56개가 통과했다. 갱신 경로는 한 번 재분해했고 할당은 0바이트였다.
- 전체 벤치마크 1,454개가 통과했다. 작업 029의 B1~B3 검증은 42개, `SLIDER` 출력은 18줄이었다. 모든 방법과 허용 오차에서 종속 수는 SC1이 0, SC2가 1이었다.
- SC2에서 크랭크와 관성의 각속도 차이는 기록 전체에서 최대 1.33e-15 rad/s였다. DOPRI5에서 희소·조밀 경로의 센서 출력 차이는 0이었다. 새 예제의 BDF 희소·조밀 끝 상태 차이도 0이었고, 구조 검사에서는 저장 원소 81개 중 누락이 0이었다.
- 기준 커밋과 비교해 기존 CLI 예제 27개 출력의 SHA-256이 일치했다. 실행 시간과 시간 비, 새 `SLIDER` 18줄과 새 구조 출력 1줄을 제외한 기존 벤치마크 출력 991줄이 문자 단위로 일치했다. 기존 수렴 검증의 관측 차수는 기본 2.0, 2.0, 열전도 시공간 검증 2.0006880, 2.0001723, 2.0000431이었다.
- Nuri 정확도·시간 스크립트를 한 번 실행했다. CSV에는 헤더 1줄과 데이터 134줄이 들어 있다. 모델별 DOPRI5는 23개 점(m = 4, 6, …, 48), BDF와 NDF는 각각 22개 점(m = 4, 6, …, 46)이다. 모든 점의 정확도와 시간이 유한했다.

`rtol = 1e-10`에서 네 센서 출력 중 가장 큰 상대 오차를 기록했다.

| 모델 | 방법 | BigFloat 기준해 상대 오차 | Simscape 상대 차이 |
|---|---|---:|---:|
| SC1 | DOPRI5 | 4.6565e-10 | 1.0286e-9 |
| SC1 | BDF | 1.1405e-9 | 2.1067e-9 |
| SC1 | NDF | 1.1369e-9 | 2.0993e-9 |
| SC2 | DOPRI5 | 5.3935e-11 | 2.5172e-9 |
| SC2 | BDF | 3.0392e-9 | 3.0653e-9 |
| SC2 | NDF | 3.0370e-9 | 3.0637e-9 |

`Pkg.test()`의 샌드박스 검증에는 위 루트 테스트 명령을 사용했다. Simscape 비교에는 저장된 CSV를 썼으며, MATLAB 번갈아 측정은 검수 범위다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 변경 전 벤치마크의 예제 순회에서 `unknown type slider_crank`가 발생했다. | 바로 실행한 기준 벤치마크가 완료되기 전에 같은 작업 트리에 새 예제가 추가됐다. 기준 실행은 기존 NuriNetwork를 읽은 상태였다. | `git archive`로 기준 커밋을 별도 검증 폴더에 읽어 격리 실행했다. 기준 벤치마크 1,411개 통과 뒤 기존 출력의 일치를 확인했다. | 해결 |
| 기준 커밋 압축 해제에 처음 사용하려던 Python을 호출할 수 없었다. | 샌드박스 PATH에 `python` 명령이 없었다. | PowerShell에서 .NET의 프로세스 출력 스트림과 ZIP 추출을 사용했다. | 해결 |

## 질문

없음.
