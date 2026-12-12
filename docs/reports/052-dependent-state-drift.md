# 052 보고서

## 구현한 것

| 파일 | 구현 |
| --- | --- |
| `packages/NuriODE/src/ode_problem.jl`, `event_integrator.jl` | 현재 모드의 C를 받는 `state_constraints` 키워드를 추가하고 사건 재시작 때 전달한다. |
| `packages/NuriODE/src/bdf_state_constraints.jl`, `bdf_newton.jl`, `NuriODE.jl` | 조밀·희소 Jacobian을 J ← J − Cᵀ (C Cᵀ)⁻¹ C J로 투영한다. 작업 공간에서 LU 결과와 배열을 재사용하고 기존 희소 구조 검사 뒤에 투영한다. |
| `packages/NuriSystem/src/block_interface.jl`, `system_state_constraints.jl`, `simulate_bdf.jl`, `simulate_events.jl`, `NuriSystem.jl` | 블록의 제약 행을 블록별 상태 열에 조립해 BDF·NDF 문제에 전달한다. 각 블록 행렬의 객체 동일성으로 조립 행렬을 재사용한다. |
| `packages/NuriNetwork/src/network_block.jl` | 현재 회로망 작업 공간의 `reduction.constraint_states`를 반환한다. `reduction`이 `nothing`이면 제약도 `nothing`이다. |
| `packages/NuriODE/test/state_constraints.jl`, `packages/NuriNetwork/test/dependent_state_drift.jl`, 두 패키지의 `test/runtests.jl`, `benchmarks/bench_dependent_drift.jl` | 불변량, 오류, 재시작, 할당, 회로망 제약 행, 기존 실패점 다섯 개와 CD1 출력의 회귀 검사를 추가한다. |

## 테스트 결과

`AGENTS.md`의 샌드박스 설정과 Julia 1.13.3에서 저장소 루트를 기준으로 실행했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no benchmarks\compare\gears_load_work_precision.jl .codex-depot/052-gears-load-work-precision.csv
```

- 전체 테스트 16,021/16,021개가 통과했다. 전체 패키지 13,090개, 정리 규칙과 공개 문서 2,897개, CLI와 벤치마크 실행 확인 34개다. 종료 코드는 0이며 전체 로그는 `.codex-depot/052-full-tests.log`에 있다.
- NuriODE 신규 검사 26/26개와 NuriNetwork 신규 검사 8/8개가 통과했다. 같은 C를 다시 쓸 때 조밀·희소 경로의 투영 할당은 0바이트다. 추가 작업 공간 검증 19/19개에서 블록별 열 배치, 제약이 사라진 뒤의 반환값, 조밀·희소 차분 Jacobian 평가의 0바이트 할당, 같은 크기의 새 C로 바뀔 때의 배열 재사용을 확인했다.
- 벤치마크는 `791fb88` 별도 사본에서 3,044/3,044개, 수정 후 3,057/3,057개 통과했다. 관측 차수는 NuriCore 자체 검증 [2.0, 2.0], MMS [2.001335, 2.000334, 2.000083], Crank–Nicolson [2.000071, 2.000018, 2.000004]였다. DOPRI5 한 걸음 보간의 관측 차수는 4차 보간 [4.997663, 4.999418], 5차 보간 [6.000898, 6.000369]였다.

### 종속 상태 기준

회로망의 일관성 검사 문턱은 `1e-9 * max(1, scale)`이다. 새 벤치마크 D1·D2 검사 13개가 모두 통과했다.

| 모델 | 방법 | rtol | 기준해 상대 오차 | 사건 수 |
| --- | --- | --- | --- | --- |
| SL1 | BDF | 3.1622776601683795e-5 | 7.395599827e-5 | 7 |
| SL1 | NDF | 1e-4 | 2.999019950e-4 | 7 |
| SL1 | NDF | 3.1622776601683795e-5 | 8.008556244e-5 | 7 |
| ST1 | BDF | 1e-5 | 5.306044878e-5 | 17 |
| VE2 | NDF | 1e-4 | 1.809920128e-4 | 2 |

| CD1 방법 | rtol | 최대 상대 제약 어긋남 |
| --- | --- | --- |
| BDF | 1e-4 | 2.032928984e-16 |
| NDF | 1e-4 | 3.969037460e-16 |
| BDF | 1e-6 | 4.269261478e-16 |

### 기존 벤치마크 비교

- 새 `DEPENDENT_DRIFT` 8줄과 테스트 요약을 제외한 기존 출력 1,833줄을 순서대로 비교했다. DOPRI5 627줄과 종속 상태가 없는 모델의 해석 수치 출력이 문자 단위로 일치했다. 기어 및 부하 의존 기어 23개 모델의 DOPRI5 시각·출력·사건 기록과 종속 상태가 없는 RC 회로의 DOPRI5·BDF·NDF 기록은 원시 바이트로도 일치했다.
- 바뀐 원문은 190줄이다. 해석 수치는 종속 상태가 있는 BDF·NDF의 189줄에 해당한다. BRAKE 3, CLUTCH 10, CONE 5, DOG_CLUTCH 6, FRICTION_DOG_CLUTCH 1, GEARS 80, GEARS_LOAD 27, MODAL_DOG_CLUTCH 2, PLANETARY 48, SYNCHRONIZER 7줄이다. 나머지 한 줄은 `SPARSE_NETWORK B4`의 격자 준비 실측 시간 `build_s`였다. 별도 사본과 수정본에서 각각 0.276700 s, 0.261701 s였으며 두 실행 모두 기존 1 s 상한을 지켰다.
- 바뀐 해석 오차 372개에서 새 값/이전 값의 범위는 0.874482~1.688488, 중앙값은 1.000000004였다. 최솟값은 GEARS SW1 BDF rtol 1e-10의 Simscape 차이, 최댓값은 GEARS SG1 BDF rtol 1e-6의 기준해 오차다. 기존 `events=` 1,038줄에서 사건 수가 바뀐 줄은 0개다.
- 시제품의 194줄과 차이가 난 다섯 줄은 SC2다. SC2 벤치마크의 `TracedNetwork`는 기본 `state_constraint_rows` 메서드에서 `nothing`을 받고, 내부의 `NetworkBlock`은 같은 작업 공간에서 C를 반환한다. 두 반환값을 직접 확인했다. 기존 추적 벤치마크는 그대로 통과했다.

원본 로그는 `.codex-depot/052-before-clean-bench.log`와 `.codex-depot/052-after-final-bench.log`에 있다. 줄 차이와 집계는 `.codex-depot/052-bench-diff.txt`와 `.codex-depot/052-bench-comparison.json`에 있다.

### 정확도·속도 CSV

`.codex-depot/052-gears-load-work-precision.csv`는 머리줄 1개와 측정점 469개로 총 470줄이다. 성공 455점, 실패 14점, `inconsistent dependent states` 오류 0건이다. 아래 실패점의 rtol은 모두 `3.1622776601683794e-15`, atol은 CSV 표기에서 `3.162278e-18`이며 오류 문장은 모두 `BDF step size too small`이다. 표의 각 칸은 해당 방법의 실패 시각 [s]이다.

| 모델 | BDF | NDF |
| --- | --- | --- |
| SL1 | 0.05088610456873624 | 0.050886104598743154 |
| SL2 | 1.2079395590314363 | 1.2079415792491954 |
| ST1 | 0.029958111750193462 | 0.029958111833562263 |
| HL1 | 6.054885191277767e-5 | 1.3007237049782646e-5 |
| HT1 | 1.9224523867854357e-5 | 5.470104244810443e-5 |
| VE1 | 0.4636476090023231 | 1.1071487180358273 |
| VE2 | 2.624797071888962 | 2.6247970713828863 |

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
| --- | --- | --- | --- |
| 처음 작성한 집중 검사 명령에서 소스 파일을 열지 못했다. | PowerShell이 Julia `-e` 인수의 경로 따옴표를 제거했다. | 샌드박스 설정으로 패키지 검사 파일과 집중 검사 스크립트를 직접 실행했다. | 해결 |
| 원시 바이트 비교의 첫 기준 사본에서 패키지 로딩이 실패했다. | 기준 사본에 루트 워크스페이스 파일이 빠졌다. | 같은 커밋의 루트 `Project.toml`과 `Manifest.toml`을 사본에 추출하고 재실행했다. 원시 바이트가 일치했다. | 해결 |
| 초기 기준 벤치마크의 NuriHeat 로딩 중 공유 사전 컴파일 캐시 경고가 나왔다. | 초기 실행이 수정 후 검사와 같은 Julia depot을 사용했다. | `791fb88` 소스를 별도 디렉터리로 추출해 자체 depot에서 기준 벤치마크를 다시 실행했다. | 해결 |
| SC2의 출력 5줄이 시제품 비교와 달랐다. | 기존 추적용 블록은 내부 회로망의 제약 조회 메서드를 위임하지 않는다. | 블록과 내부 회로망에서 각각 제약을 조회해 두 반환값을 확인했다. 기존 벤치마크의 수치 검사가 통과했다. | 받아들임 |
| 최저 허용오차의 BDF·NDF 14점에서 걸음 크기 오류가 났다. | rtol `3.162278e-15`의 명세상 알려진 걸음 크기 한계다. | 해당 점과 실패 시각을 CSV 및 위 표에 기록했다. | 받아들임 |

## 질문

없음
