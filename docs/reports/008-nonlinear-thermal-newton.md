# 008 보고서

## 구현한 것

| 파일 | 구현 내용 |
|---|---|
| `packages/NuriCore/src/nonlinear_solve.jl`, `packages/NuriCore/src/NuriCore.jl` | Newton 타입과 공개 API, 단계 크기 수렴 검사, Armijo 선 탐색, 정확한 오류 메시지와 예외 출력을 추가했다. 일차방정식은 기존 `solve_dense`로 푼다. |
| `packages/NuriSystem/src/thermal_components.jl`, `thermal_network.jl`, `thermal_network_block.jl`, `thermal_nonlinear.jl` | 복사 부품과 열유량·미분 인터페이스, 두 절점 검사, 기준점 연결, 비선형 조립, 대수 열수지와 상태 미분을 구현했다. 초기값은 호출마다 현재 상태·고정 온도의 평균으로 다시 만든다. 선형 회로의 기존 우변 연산 순서와 `solve_dense` 경로는 유지했다. |
| `packages/NuriSystem/src/thermal_case.jl`, `packages/NuriSystem/src/NuriSystem.jl`, `examples/system/radiation_shield.toml` | 복사 부품의 TOML 입력과 공개 API를 연결하고 차폐 3장 예제를 추가했다. |
| `packages/NuriCore/test/nonlinear_solve.jl`, `packages/NuriCore/test/runtests.jl`, `packages/NuriSystem/test/thermal_radiation.jl`, `packages/NuriSystem/test/runtests.jl`, `test/runtests.jl` | 명세의 단위·CLI 검증, 선 탐색 경계와 Armijo 감소량, 잔차·야코비안 부호, 반복 실행 일치, 선형 회로의 비트 동일성을 검사한다. 기존 테스트는 그대로 유지했다. |
| `benchmarks/bench_thermal_stefan_boltzmann.jl` | 명세의 다섯 벤치마크를 추가했다. 각 회로는 이름 있는 도우미 함수로 만들고 기준값·수치값·오차·관측 차수를 출력한다. |

잔차는 유출에서 유입을 뺀 값이다. 복사 열유량 `Q_ab`는 첫째 절점에 `+Q_ab`, 둘째 절점에 `-Q_ab`로 들어가며 야코비안에도 같은 행 부호를 적용했다. 상태 미분에서는 비선형 유출 열유량을 뺀다. 이전 해를 블록에 저장하지 않는다.

## 테스트 결과

`AGENTS.md`에 지정된 실행 파일과 환경을 사용했다. Pkg 명령은 실행하지 않았다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;$ws\packages\NuriSystem;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
```

두 명령 모두 종료 코드 0이다. 전체 테스트는 1,198개가 통과했다. 이 중 패키지 검증은 727개, `test/cleanup.jl`의 정리 규칙과 공개 문서 검증은 451개다. 나머지 20개는 명령행과 벤치마크 실행 검증이다. 벤치마크 실행기는 47개가 통과했다.

최종 출력은 `.codex-depot/task008-final/tests.txt`, `.codex-depot/task008-final/benchmarks.txt`에 저장했다. 검증용 PowerShell 스크립트 파일 실행은 시스템 실행 정책으로 차단되어, 정책을 바꾸지 않고 같은 검증 명령을 현재 PowerShell 세션에 직접 입력했다. Julia 실행과 아래 비교는 모두 정상 완료했다.

### 기존 출력 보존

소스 변경 전에 벤치마크와 기존 예제 6개의 CLI 출력을 `.codex-depot/task008-baseline/`에 저장했다. 모두 종료 코드 0이었다. 비교 전에 PowerShell 리디렉션으로 저장된 기준선의 인코딩만 UTF-8 무 BOM으로 바꾸었으며 문자는 보존했다.

최종 비교는 대소문자와 공백을 구분하는 `StringComparison.Ordinal`로 수행했다. 벤치마크에서는 자동 `Test Summary` 머리글과 바로 다음 행만 제외했다. 기존 40줄 전체가 순서와 문자 단위로 같고, 새 수치 출력 7줄이 뒤에 붙었다.

아래 CLI 명령도 각각 다시 실행하여 종료 코드 0과 기준선 전체 문자열 일치를 확인했다.

```powershell
& $julia --startup-file=no bin/nuri.jl run examples/heat1d_steady/rod.toml
& $julia --startup-file=no bin/nuri.jl run examples/heat1d_transient/rod.toml
& $julia --startup-file=no bin/nuri.jl run examples/system/first_order_lag.toml
& $julia --startup-file=no bin/nuri.jl run examples/system/rod_tank.toml
& $julia --startup-file=no bin/nuri.jl run examples/system/thermal_rc.toml
& $julia --startup-file=no bin/nuri.jl run examples/system/thermostat.toml
```

비교 결과는 `.codex-depot/task008-final/baseline-comparison.txt`에 저장했다. 선형 대수 회로의 출력은 `solve_dense` 기준값과 `UInt64` 비트열로 비교하는 단위 테스트도 통과했다.

### 벤치마크 1: 우주 공간의 평판

기준 온도와 수치 온도는 모두 `385.32267756994935 K`, 절대 오차는 `0.0 K`다. 초기 평균 온도 `3 K`, 기본 Newton 설정, `RK4()`, `t_end=1.0`, `n_steps=1`을 사용했다. 허용 오차 `1e-9 K` 미만을 만족한다.

### 벤치마크 2: 복사 차폐 3장

| 차폐 | 기준 온도 [K] | 수치 온도 [K] | 절대 오차 [K] |
|---|---:|---:|---:|
| 1 | 561.2486080160912 | 561.2486080160912 | 0.0 |
| 2 | 512.2429455522433 | 512.2429455522433 | 0.0 |
| 3 | 442.8887585605784 | 442.8887585605784 | 0.0 |

모든 간격의 기준 열유량은 `1722.3762297712499 W`다.

| 간격 | 수치 열유량 [W] | 절대 오차 [W] |
|---|---:|---:|
| 1 | 1722.3762297712492 | 6.821210263296962e-13 |
| 2 | 1722.3762297712508 | 9.094947017729282e-13 |
| 3 | 1722.3762297712494 | 4.547473508864641e-13 |
| 4 | 1722.3762297712503 | 4.547473508864641e-13 |

각 수치 열유량의 4배와 차폐 없는 기준 열유량을 비교한 최대 상대 오차는 `5.280464779136663e-16`이다. 온도 `1e-9 K`, 열유량 `1e-8 W`, 차폐 효과 상대 오차 `1e-14` 조건을 모두 만족한다.

### 벤치마크 3: 전도와 복사의 혼합

고정 온도는 명세의 제조해 식에서 계산했다. 기준 온도 `[700.0, 400.0] K`와 수치 온도가 같고, 두 절점의 절대 오차는 모두 `0.0 K`다. `1e-9 K` 미만 조건을 만족한다.

### 벤치마크 4: 열용량의 복사 냉각

명세의 적분식으로 계산한 종료 시각은 `43.97935153945773 s`, 기준 온도는 `500.0 K`다. 관측 차수는 이전 행과 현재 행의 오차 비율에서 구했다.

| 단계 수 | 수치 온도 [K] | 절대 오차 [K] | 관측 차수 |
|---|---:|---:|---:|
| 10 | 499.9706734806677 | 0.029326519332300904 | 해당 없음 |
| 20 | 499.9992672807773 | 0.0007327192226966872 | 5.322801577421674 |
| 40 | 499.9999797143721 | 2.028562789746502e-5 | 5.174730601066682 |
| 80 | 499.99999937758605 | 6.224139497135184e-7 | 5.026439753728796 |

오차가 계속 줄고 모든 차수가 `3.9` 이상이며, 80단계 오차가 `1e-6 K` 미만이다.

### 벤치마크 5: 열용량과 복사 표면

명세의 적분식으로 계산한 종료 시각은 `54.346739645956916 s`다. 물체 기준 온도는 `535.43984011875 K`, 표면 기준 온도는 `500.0 K`다. 각 RK 단계에서 대수 표면 온도를 기본 Newton 설정으로 풀었다.

| 단계 수 | 물체 수치 온도 [K] | 물체 절대 오차 [K] | 물체 관측 차수 |
|---|---:|---:|---:|
| 10 | 535.4411153816872 | 0.0012752629371561852 | 해당 없음 |
| 20 | 535.4399189170247 | 7.87982746714988e-5 | 4.016486884805851 |
| 40 | 535.439844984549 | 4.865799041908758e-6 | 4.0174153983431395 |
| 80 | 535.4398404206365 | 3.018865299964091e-7 | 4.0105984468502545 |

| 단계 수 | 표면 수치 온도 [K] | 표면 절대 오차 [K] | 표면 관측 차수 |
|---|---:|---:|---:|
| 10 | 500.0009935671967 | 0.000993567196701406 | 해당 없음 |
| 20 | 500.0000613923819 | 6.139238189462048e-5 | 4.0164859932278505 |
| 40 | 500.0000037909841 | 3.790984123952512e-6 | 4.0174153245904405 |
| 80 | 500.0000002352023 | 2.3520232161899912e-7 | 4.010598208927646 |

물체와 표면의 모든 관측 차수가 `[3.9, 4.1]` 안에 있고, 각각의 80단계 오차가 `1e-6 K` 미만이다.

## 명세와 다른 점

없음

## 질문

없음

## 검수 메모 (검수 에이전트, 2026-11-14)

- 샌드박스 밖에서 `Pkg.test()`와 `benchmarks/run.jl`을 다시 실행했다. 테스트 1198개와 벤치마크 47개가 통과했다.
- 기존 벤치마크 40줄과 기존 예제 6개의 CLI 출력은 작업 전 기준선과 문자 단위로 같다.
- 벤치마크 4의 오차는 검수 시제품 값과 비트 단위로 같다. 벤치마크 5의 오차는 시제품 값과 약 1e-13 K 안에서 같다.
- 명세 밖의 추가 확인: 먼 초기값 (Q = 1e6 W, 우주 3 K, ε = 0.05)과 서로 복사하는 두 대수 절점 회로가 수렴했다. 결합 회로의 절점 열수지 상대 오차는 약 8e-16이다.
- 검수 수정 1: `check_anchored_algebraic_nodes`의 주석을 고쳤다. 기준점 없는 성분에서 야코비안이 특이 행렬이 되는 이유를 비선형 부품까지 포함해 설명한다.
- 검수 수정 2: 벤치마크 파일에 8번 반복된 Stefan-Boltzmann 상수 숫자를 이름 있는 상수 하나로 바꿨다. 출력 숫자는 바뀌지 않았다.
