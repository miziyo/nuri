# 007 보고서

## 구현한 것

| 파일 | 구현 내용 |
|---|---|
| `packages/NuriSystem/src/cosimulation.jl` | 연동 해석 블록 인터페이스와 다중 디스패치 기반 독립 상태·통신 입력 처리 |
| `packages/NuriSystem/src/simulate.jl` | 현재 출력 기록, 입력 복사, 중앙 상태 전진, 독립 상태 전진 순서의 명시적 Jacobi 연동과 결과값 비교 |
| `packages/NuriSystem/src/NuriSystem.jl` | 새 인터페이스 포함 및 공개 API 내보내기 |
| `packages/NuriHeat/src/transient.jl` | 기존 θ 기법의 산술 순서를 유지한 `advance_heat` 분리 및 `solve`에서 반복 호출 |
| `packages/NuriHeat/src/rod_block.jl` | 막대 장 블록, 독립 온도 상태, θ 가중 경계 평균 열유량, 케이스 입력 검사 |
| `packages/NuriHeat/src/case_solvers.jl` | 적분법 이름 해석 함수 공유 및 `heat_rod` 등록 |
| `packages/NuriHeat/src/NuriHeat.jl` | 새 파일 포함 및 `advance_heat`, `HeatRodBlock` 내보내기 |
| `packages/NuriHeat/Project.toml` | `[deps]`, `[sources]`에 `NuriSystem` 추가 |
| `packages/NuriSystem/test/cosimulation.jl` | 최소 연동 블록, 피드백, RK 중간 단계 출력 고정, 반복 실행, 두 연동 블록의 동시 통신 검증 |
| `packages/NuriHeat/test/rod_block.jl` | 초기 출력, 생성자 오류, 한 단계 풀이 일치·입력 보존, 내부 간격·매크로 간격 안정 한계, 케이스 검증 |
| 두 패키지의 `test/runtests.jl` | 새 단위 테스트 포함 |
| `test/runtests.jl` | 막대·탱크 예제의 CLI 종료 코드와 `tank:1 = ` 출력 검증 추가 |
| `benchmarks/bench_thermal_rod_cosimulation.jl` | 명세의 벤치마크 1~4, 일체형 선형 ODE 기준해 직접 조립, 에너지 보존식 유도 |
| `examples/system/rod_tank.toml` | 명세의 막대·탱크 시스템, RK4, 1000초, 40단계 |

## 테스트 결과

### 실행 환경

아래 환경을 모든 Julia 실행에 사용했다. Pkg 명령은 실행하지 않았고 `Manifest.toml`도 수정하지 않았다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;$ws\packages\NuriSystem;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
```

### 수정 전 기준 출력

소스 수정 전에 다음 명령을 실행했다.

```powershell
& $julia --startup-file=no benchmarks\run.jl
Get-ChildItem examples -Filter *.toml -Recurse | Sort-Object FullName | ForEach-Object {
    & $julia --startup-file=no bin\nuri.jl run $_.FullName
}
```

벤치마크는 29개 모두 통과했고 기존 예제 5개의 CLI 실행도 모두 종료 코드 0이었다.
출력은 `.codex-depot/baseline-007/benchmarks.txt` 및 같은 폴더의 다음 파일에 저장했다.

| 기존 예제 | 기준 출력 파일 |
|---|---|
| `examples/heat1d_steady/rod.toml` | `heat1d_steady-rod.txt` |
| `examples/heat1d_transient/rod.toml` | `heat1d_transient-rod.txt` |
| `examples/system/first_order_lag.toml` | `system-first_order_lag.txt` |
| `examples/system/thermal_rc.toml` | `system-thermal_rc.txt` |
| `examples/system/thermostat.toml` | `system-thermostat.txt` |

기존 시스템 예제 3개의 모든 기록 시각과 출력의 `UInt64` 비트열도 수정 전에
`.codex-depot/baseline-007/system-bits.txt`에 저장했다.

### 수정 후 실행 결과와 차단 원인

| 실행 명령 또는 검사 | 결과 |
|---|---|
| `& $julia --startup-file=no test\runtests.jl` | 56개 통과, 오류 1개, 종료 코드 1. `NuriHeat` 로딩에서 중단. 로그: `.codex-depot/tests-007.txt` |
| `& $julia --startup-file=no benchmarks\run.jl` | 기존 첫 검사 1개 통과 후 `NuriHeat` 로딩에서 오류 1개, 종료 코드 1 |
| `& $julia --startup-file=no .codex-depot\check_system_007.jl` | 연동 인터페이스 테스트 14/14 통과, 전체 Julia 소스 구문 검사 7470/7470 통과 |
| PowerShell을 이용한 소스 형식 검사 | Julia 파일 43개의 BOM 부재, 첫 주석, 금지 조건 표기와 문서 서명 검사 통과. Julia의 `test/cleanup.jl` 실행을 대체하는 합격 판정은 아님 |
| `git diff --check` | 통과 |

Julia 실행 파일은 정상 동작하지만 새 의존성 때문에 다음 오류가 발생한다.

```text
Cannot load (`using/import`) module NuriSystem into module NuriHeat in package NuriHeat
because package NuriHeat does not have NuriSystem in its dependencies
```

`packages/NuriHeat/Project.toml`에는 새 의존성을 추가했지만 기존 루트 Manifest의
`deps.NuriHeat.deps`는 아직 `["NuriCore"]`다. 따라서 오류 위치는
`packages/NuriHeat/src/case_solvers.jl`의 `import NuriSystem`이며,
검수 환경에서 `Pkg.resolve()`를 실행해야 새 의존성을 로딩할 수 있다.
AGENTS.md와 사용자 지시에 따라 직접 Pkg를 실행하거나 Manifest를 고치지 않았다.

전체 테스트와 벤치마크를 끝까지 실행하지 못했다. 특히 `test/cleanup.jl`의 실제 실행,
기존 벤치마크 출력의 문자 단위 비교, 기존 CLI 5개의 수정 후 비교 및 기존 시스템의
비트열 비교는 아직 완료하지 못했다. 통과한 것으로 간주하지 않는다.

### 벤치마크 1~4의 수치와 관측 차수

| 항목 | 명세의 단계 수 | 측정 수치 | 관측 차수 |
|---|---|---|---|
| 1. 장 블록과 기존 막대 솔버의 최대 차이 | 매크로 10, 내부 5; 기존 솔버 50 | 의존성 로딩 오류로 미측정 | 해당 없음 |
| 2. 일체형 RK4와 행렬 지수 기준해의 최대 차이 | 1000 | 의존성 로딩 오류로 미측정 | 해당 없음 |
| 2. 연동 탱크 최종 온도 오차 | 20, 40, 80, 160 | 의존성 로딩 오류로 네 오차 모두 미측정 | 의존성 로딩 오류로 세 차수 모두 미측정 |
| 3. 보정 에너지의 최대 상대 오차 | 80 | 의존성 로딩 오류로 미측정 | 해당 없음 |
| 4. 정상 온도 400 K와 최대 차이 | 1000 | 의존성 로딩 오류로 미측정 | 해당 없음 |

기준해, 허용 오차, 매개변수 및 벤치마크 단계 순서는 변경하지 않았다.

## 명세와 다른 점

구현 범위의 변경은 없음. 다만 새 의존성이 Manifest에 반영되기 전이라 전체 합격 여부와
필수 벤치마크 수치를 확인하지 못한 미완료 상태다. 기존 `@test`는 삭제하거나 약화하지 않았다.

## 질문

검수 환경에서 다음 명령을 실행하여 새 의존성을 반영해 주어야 한다.
그 뒤 지정된 샌드박스 실행법으로 전체 테스트, 벤치마크와 기준 출력 비교를 재개해야 한다.

```powershell
julia --project=. -e "using Pkg; Pkg.resolve()"
```

## 검수 메모 (검수 에이전트, 2026-11-14)

- 구현 에이전트의 샌드박스에서는 새 의존성(`NuriHeat` → `NuriSystem`) 때문에 전체 검증이 멈췄다. 검수 에이전트가 `Pkg.resolve()`를 실행한 뒤 전체를 검증했다.
- `Pkg.test()` 1007개 통과. 벤치마크 35개 통과. 기존 벤치마크 수치 출력 35줄과 기존 CLI 예제 5개의 출력은 작업 전과 문자 단위로 같다.
- 벤치마크 1: 장 블록과 003 솔버의 최대 차이 0.0 K.
- 벤치마크 2: 일체형 모델(006 열회로망, RK4)과 정확해의 최대 차이 1.65e-12 K. 연동 오차 [0.468, 0.232, 0.116, 0.0581] K, 관측 차수 [1.011, 1.001, 0.998].
- 벤치마크 3: 에너지 보존의 최대 상대 오차 5.95e-15.
- 벤치마크 4: 정상 상태의 최대 오차 1.25e-12 K.
- 독립 검사: 검수 에이전트가 명세 작성 전에 만든 시제품의 연동 오차와 5e-13 K 이내로 같다. 내부 적분법을 후진 Euler로 바꾼 경우도 시제품과 6e-14 K 이내로 같다. 중앙 적분기를 Euler로 바꿔도 결과가 같다 (매크로 단계 안에서 탱크 입력이 상수이기 때문이다).
- 질문의 답: 검수 에이전트가 `Pkg.resolve()`를 실행했다. 위 "명세와 다른 점"의 미검증 항목은 모두 검증되었다.
- 검수 에이전트가 고친 것: `cosimulation.jl`의 docstring 세 곳에 반복된 연동 순서 설명을 `CoSimulationBlock` 한 곳으로 모았다. `SimulationResult`에 `==`와 짝이 맞는 `Base.hash`를 추가했다. `AGENTS.md`의 샌드박스 `JULIA_LOAD_PATH`에 `packages\NuriSystem`을 추가했다.
