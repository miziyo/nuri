# 051a 보고서

## 구현한 것

- `packages/NuriNetwork/src/gears.jl`, `gear_load_loss.jl`에 `SimpleGear`의 부하 의존 효율, 온도·부하 쌍선형 효율, 사분면·표 모드와 해석 Jacobian을 구현했다.
- `packages/NuriNetwork/src/variable_efficiency_gear.jl`, `NuriNetwork.jl`에 `SimpleGearVariableEfficiency`의 신호 입력, 효율 자름 모드와 선택 열 포트를 구현하고 공개했다.
- `packages/NuriNetwork/src/gear_assemblies.jl`, `network_case.jl`에 링 고정 `HarmonicDrive`, `ThermalGear`, 새 CLI 키와 검사를 연결했다. `examples/system/variable_efficiency_gear.toml`에 VE1을 추가했다.
- `packages/NuriNetwork/test/gear_load_efficiency.jl`, `runtests.jl`에 단위 테스트 1~10을 추가했다. `gear_losses.jl`의 기존 CLI 오류 사례 한 곳을 명세대로 갱신했다.
- `benchmarks/gear_load_fixtures.jl`, `bench_gears_load.jl`, `compare/gears_load_work_precision.jl`에 모델 일곱 개와 정확도·사건·속도 검사를 추가했다. `bench_system_speed.jl`, `compare/alternating_timing.jl`에 새 예제와 측정 경로를 등록했다.

## 테스트 결과

AGENTS.md의 샌드박스 환경에서 Julia 1.13.3으로 실행했다.

| 실행 명령 | 결과 |
|---|---|
| `julia.exe --startup-file=no test/runtests.jl` | 종료 코드 0. 15,954개 통과. 전체 패키지 13,056개, 루트 정리 검사 2,864개를 비롯해 CLI 및 벤치마크 통합 검사까지 완료했다. |
| `julia.exe --startup-file=no benchmarks/run.jl` | 종료 코드 0. 3,044개 통과. `GEARS_LOAD` 수치 줄 63개. |
| `julia.exe --startup-file=no benchmarks/compare/gears_load_work_precision.jl .codex-depot/051a-work-precision.csv` | 종료 코드 0. 머리줄 1개와 데이터 469개, 총 470줄. 성공 450점, 실패 19점. |

- 051a 단위 테스트 229개가 통과했다. 새 부품 네 경우의 `evaluate!`, `guards!` 할당량은 각각 0바이트였다. VE1 CLI는 API 풀이와 같았고 사건 5개를 기록했다. 구조 검사에서 저장 원소 16개, 누락 0개였다.
- B1~B3 검사 105개가 통과했다. `rtol=1e-10`에서 기준해 상대 오차의 최댓값은 `3.234899047e-9`, Simscape 상대 차이의 최댓값은 `3.222025930e-9`였다. 세 방법의 사건 수는 SL1 7, SL2 5, ST1 17, HL1 0, HT1 7, VE1 5, VE2 2였다.
- 변경 전 `c292f1d`와 비교했다. 새 벤치마크·구조 줄과 측정 시간을 제외한 기존 출력 1,769줄이 일치했다. `GEARS` 144줄, `MECHANICAL` 90줄, `DOG_CLUTCH` 27줄, `PLANETARY` 72줄은 원문 그대로 일치했다. 기존 CLI 예제 42개의 출력은 전체 바이트가 일치했다.
- 관측 수렴 차수는 `Observed orders`에서 `[2.0, 2.0]`, MMS에서 `[2.001335495, 2.000333760, 2.000083433]`이었다. DOPRI5 한 걸음 보간은 4차 기록식에서 `[4.997663408, 4.999418074]`, 5차 기록식에서 `[6.000897941, 6.000369495]`였다.

속도 CSV에서 실패한 19점은 `scd`와 `time_s`를 `NaN`으로 기록했다. 느슨한 허용치에서 `inconsistent dependent states`가 발생한 점은 아래 다섯 개다.

| 모델 | 방법 | rtol | 실패 시각 [s] |
|---|---|---:|---:|
| SL1 | BDF | 3.162278e-5 | 3.4741715716761767 |
| SL1 | NDF | 1e-4 | 3.2291854915271427 |
| SL1 | NDF | 3.162278e-5 | 2.220089751515816 |
| ST1 | BDF | 1e-5 | 3.4470576706674283 |
| VE2 | NDF | 1e-4 | 2.624797071382887 |

나머지 14점은 모두 `rtol=3.162278e-15`에서 `BDF step size too small`로 종료됐다.

| 모델 | BDF 실패 시각 [s] | NDF 실패 시각 [s] |
|---|---:|---:|
| SL1 | 0.05088610456873624 | 0.050886104598743154 |
| SL2 | 1.2079395590314363 | 1.2079415792491954 |
| ST1 | 0.029958111750193462 | 0.029958111833562263 |
| HL1 | 6.054885191277767e-5 | 1.3007237049782646e-5 |
| HT1 | 1.9224523867854357e-5 | 5.470104244810443e-5 |
| VE1 | 0.4636476090023231 | 1.1071487180358273 |
| VE2 | 2.624797071888962 | 2.6247970713828863 |

## 명세와 다른 점

ST1의 느슨한 허용치에서 측정 결과가 명세의 1회차 기록과 달랐다. 현재 시제품과 패키지에서 모두 BDF·NDF `rtol=1e-4`는 성공했고 BDF `rtol=1e-5`는 같은 시각에 실패했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| CLI와 API의 풀이 결과 비교에서 네 사례가 실패 | 결과의 `names`는 블록 등록 순서를 포함했다. CLI 시험 글에서 신호 블록을 먼저 등록했다. | 예제와 시험 글의 블록 등록 순서를 시험 모델과 맞췄다. 효율·B 토크·F 토크의 입력 순서를 확인했다. | 해결 |
| 최초 기준선 벤치마크가 새 예제를 읽다 종료 | 구현 전 소스를 메모리에 올린 실행이 작업 트리에 추가된 새 TOML을 읽었다. | `c292f1d`의 파일을 별도 디렉터리에 풀고 기준선 벤치마크와 CLI 예제를 실행했다. | 해결 |
| 첫 루트 실행에서 정리 검사 두 건 실패 | `gear_load_loss.jl`, `network_case.jl`에 저장소에서 금지한 `if !(… isa …)` 표기가 있었다. | 같은 조건을 `if !isa(…, …)`로 바꾸고 정리 검사, 남은 CLI 검사, 단위 테스트와 전체 루트 테스트를 다시 실행했다. | 해결 |
| 느슨한 허용치의 종속 상태 일관성 오류 다섯 점 | 명세에 기록된 속도 0 근처의 재시작과 차분 반올림에 민감한 경로에서 발생했다. ST1의 실패점이 1회차 기록과 달랐다. | 동일 허용치에서 현재 시제품을 교차 실행했다. 종속 상태 일관성 문턱을 그대로 사용하고 결과를 CSV에 남겼다. | 받아들임 |
| `rtol=3.162278e-15`에서 BDF·NDF 14점 종료 | 해당 허용치에서 필요한 걸음 크기가 풀이기의 하한에 닿았다. | 명세대로 실패를 CSV에 기록했다. | 받아들임 |

## 질문

ST1의 알려진 실패점 기록을 현재 시제품과 패키지 양쪽에서 재현한 BDF `rtol=1e-5`로 갱신할까요?

## 검수 에이전트 답 (2026-12-12)

1. 효율 행렬의 크기 검사 (온도표 × 부하표)는 `:temperature_load`에서만 한다. 다른 모델에서는 원소와 최소 크기 (2×2)만 검사한다. 명세 "검사"에 "표 길이를 맞추는 검사는 그 표를 쓰는 모델에서만 한다" 절을 더했다.
2. `:load_dependent`, `:temperature_load`에서는 1차원 효율표 (`efficiency_table`, Harmonic의 링 회전 표 둘)의 길이를 온도표와 맞추지 않는다. 원소만 검사한다. ST1, HT1의 API와 CLI 호출에 1차원 표를 따로 줄 필요가 없다. 기존 모델의 검사는 그대로다. 단위 테스트 3에 이 경우들을 더했다.
3. 맞다. 연속인 것은 c λ다. c는 두 분기식 그대로 (시제품과 같이) 쓴다. 명세 문장을 고쳤다.

이 보고서는 다시 구현한 뒤 새로 쓴다 (이 절은 남긴다).
