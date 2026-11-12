# 006 보고서

## 구현한 것

| 파일 | 내용 |
|---|---|
| `packages/NuriCore/src/dense_solve.jl` | 입력을 보존하는 부분 피벗팅 Gauss 소거법과 후진 대입. |
| `packages/NuriCore/src/NuriCore.jl` | `solve_dense` 공개 및 구현 파일 연결. |
| `packages/NuriCore/Project.toml` | 지정된 비교 검증을 위해 표준 라이브러리 `LinearAlgebra`를 테스트 전용 의존성으로 추가. |
| `packages/NuriCore/test/runtests.jl` | 손계산 해, 행 교환, 특이 행렬, 크기 오류, 입력 보존, 5×5 기준 풀이 비교 검증. |
| `packages/NuriSystem/src/thermal_components.jl` | 열저항, 열용량, 일정·제어 열원, 일정·제어 온도원과 유효 범위 검사. |
| `packages/NuriSystem/src/thermal_network.jl` | 이름 있는 절점 연결, 연결 충돌 검사, 순서가 있는 온도·열유량 출력 등록. |
| `packages/NuriSystem/src/thermal_network_block.jl` | 회로망 복사, 상태·대수·고정 절점 분류, 컨덕턴스 부분 행렬 조립, 그래프 탐색, 대수 온도와 상태 미분 계산. |
| `packages/NuriSystem/src/thermal_case.jl` | 여섯 부품 타입의 TOML 해석과 블록·부품 이름을 포함하는 오류 처리. |
| `packages/NuriSystem/src/case_solver.jl` | `thermal_network` 타입 등록, 직접 쓴 조건식과 공개 함수 docstring 정리. |
| `packages/NuriSystem/src/NuriSystem.jl` | 열회로망 API 공개와 구현 파일 연결. |
| `packages/NuriSystem/test/thermal_network.jl` | 명세의 생성자·연결 오류, 분류·포트 순서, 분압, 열수지, 피드백, 재실행, 케이스·CLI 검증. |
| `packages/NuriSystem/test/runtests.jl` | 열회로망 단위 테스트 연결. |
| `test/runtests.jl` | RC 예제의 CLI 종료 코드와 `room:1 = ` 출력 검사 추가. |
| `benchmarks/bench_thermal_network.jl` | 이름 있는 회로 생성 도우미와 지정된 네 가지 수치 벤치마크. |
| `benchmarks/run.jl` | 기존 벤치마크와 요약이 끝난 뒤 새 열회로망 벤치마크 실행. |
| `examples/system/thermal_rc.toml` | RK4, 1초, 100단계 RC 냉각 예제. |
| `examples/system/thermostat.toml` | RK4, 0.5초, 100단계 비례 제어 가열기 예제. |

상태 온도만 출력하는 제어 회로는 현재 입력을 읽지 않고 출력을 계산한다.
따라서 온도 피드백은 기존 중앙 적분기에서 모델 교환으로 실행되고,
열유량을 같은 경로로 피드백하면 기존 대수 루프 검사가 이를 거부한다.
수치 계산용 전역 상태나 외부 패키지는 추가하지 않았다.

## 테스트 결과

지정된 PowerShell 실행 환경을 사용했다. `Pkg` 명령과 git 쓰기 명령은 실행하지 않았다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;$ws\packages\NuriSystem;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no bin\nuri.jl run examples\system\thermal_rc.toml
& $julia --startup-file=no bin\nuri.jl run examples\system\thermostat.toml
```

전체 테스트는 **459개 통과**했다. 세부 결과는 전체 패키지 443개,
기존 명령행 정상·오류 경로 12개, 벤치마크 실행 검증 2개,
RC 명령행 실행 검증 2개다. 벤치마크는 기존 18개와 신규 11개가 모두 통과했다.
기존 `@test`는 삭제하거나 수정하지 않았다.

CLI는 두 예제 모두 종료 코드 0이었다.
RC 예제의 최종 온도는 `313.5335283603572 K`, 열유량은 `27.06705672071439 W`다.
가열기 예제의 최종 온도는 `339.7304820468615 K`다.
두 케이스의 전체 출력 궤적은 동일 회로를 구성한 Julia API 결과와 `==`로 같았다.

**벤치마크 1: RC 냉각**

기준해는 `T(t) = 300 + 100 exp(-2t)` [K]다.
최종 시각은 1초, 단계 수는 `[20, 40, 80, 160]`이다.

| 적분법 | 최종 온도 오차 [K] | 관측 차수 |
|---|---|---|
| Euler | `[1.3758628646043007, 0.6823126671508817, 0.3397477849708821, 0.16952152945572152]` | `[1.011831775166559, 1.005968855026611, 1.0029956360360344]` |
| Heun | `[0.04871742654722766, 0.011714380550756687, 0.002873183892461384, 0.0007115311777852185]` | `[2.0561572588415076, 2.0275584296056834, 2.0136514535902514]` |
| RK4 | `[2.4518517818705732e-5, 1.4697591268486576e-6, 8.996443057185388e-8, 5.564459115703357e-9]` | `[4.06022012675482, 4.030081213717885, 4.015041348123522]` |

각 적분법의 모든 관측 차수가 지정 범위 `[0.9, 1.1]`, `[1.9, 2.1]`, `[3.9, 4.1]`에 들었다.

**벤치마크 2: 열용량 두 개와 대수 절점**

기준해는 `T_hot = 1100/3 + 100 exp(-3t)/3` [K]다.
RK4, 최종 시각 1초, 단계 수 `[40, 80, 160, 320]`을 사용했다.
최종 `T_hot` 오차 [K]는
`[1.3974879493616754e-6, 8.465241307931137e-8, 5.208619313634699e-9, 3.228137757105287e-10]`이고,
관측 차수는 `[4.045140838643955, 4.022578291098109, 4.012126947168702]`다.
모든 차수가 `[3.9, 4.1]`에 들었다.

320단계의 모든 기록 시각에 대한 최대 보존 오차는 다음과 같다.

| 항목 | 최대 오차 | 명세 허용 오차 |
|---|---|---|
| `abs(2 T_hot + T_cold - 1100)` | `4.547473508864641e-13 J` | `< 1e-9 J` |
| `abs(T_mid - (T_hot + T_cold)/2)` | `0.0 K` | `< 1e-10 K` |
| `abs(Q_r_hot - Q_r_cold)` | `2.2737367544323206e-13 W` | `< 1e-9 W` |

**벤치마크 3: 저항 사슬과 FVM 비교**

명세의 길이 1 m, 열전도율 2 W/(m K), 단면적 1 m², 균일 열원 1000 W/m³,
경계 온도 300 K 및 400 K를 그대로 사용했다.
기존 `SteadyHeat1D`의 열원 API는 공간 함수이므로 `x -> 1000.0`으로 같은 균일 열원을 전달했다.
최대 온도 차이는 `N = 10`에서 `0.0 K`, `N = 40`에서도 `0.0 K`였다.
두 격자 모두 허용 오차 `< 1e-9 K`를 만족했다.
이 비교는 시간 적분이나 수렴 차수를 요구하지 않는 정상 이산 방정식의 동일성 검사다.

**벤치마크 4: 비례 제어 가열기**

기준해는 `T(t) = 340 - 40 exp(-10t)` [K]다.
RK4, 최종 시각 0.5초, 단계 수 `[40, 80, 160, 320]`을 사용했다.
최종 온도 오차 [K]는
`[3.043158983473404e-6, 1.8052321593131637e-7, 1.0992437182721915e-8, 6.78028300171718e-10]`이고,
관측 차수는 `[4.075313416505703, 4.037601191511407, 4.019021986780271]`다.
모든 차수가 `[3.9, 4.1]`에 들었고, 320단계 오차는 `< 1e-8 K`를 만족했다.

**기존 출력 비교와 증거 파일**

변경 전에 `benchmarks/run.jl`을 실행해 `.codex-depot/006-benchmark-baseline.txt`에 저장했다.
최종 실행은 `.codex-depot/006-benchmark-after.txt`에 저장했다.
기존 수치 출력 **27줄 모두** 같은 위치에서 문자 단위로 일치했다.
기존 요약의 통과 개수도 18개로 보존했으며, 새 출력은 기존 요약 뒤에 추가했다.
다만 자동 요약의 실행 시간은 아래처럼 달라 전체 출력의 완전 동일 조건은 충족하지 못했다.

```text
변경 전 29번째 줄: Nuri benchmarks |   18     18  6.9s
변경 후 29번째 줄: Nuri benchmarks |   18     18  4.6s
```

실행 시간을 고정하거나 기존 출력을 재생하지 않았다.
추가 증거는 `.codex-depot/006-tests.txt`, `.codex-depot/006-cli-thermal-rc.txt`,
`.codex-depot/006-cli-thermostat.txt`, `.codex-depot/006-audit.txt`에 있다.

## 명세와 다른 점

수치 모델, 기준해, 허용 오차, 단계 수에는 차이가 없다.
전체 출력의 문자 동일성은 자동 `Test Summary`의 실행 시간 차이로 미충족이다.
수치 출력 27줄과 기존 통과 개수는 그대로 유지했다.

## 질문

출력 동일성 판정에서 실행마다 달라지는 자동 `Test Summary`의 `Time` 열을 제외해도 되는가?

## 검수 메모 (검수 에이전트, 2026-11-12)

- 질문의 답: 제외한다. 자동 `Test Summary` 줄은 비교 대상이 아니다. 명세의 표현이 부정확했다.
- `benchmarks/run.jl`의 변경은 되돌렸다. 새 벤치마크 파일은 이름순으로 마지막에 실행되므로 특별한 처리가 필요 없다. 기존 수치 출력 27줄은 그대로 같다.
- 루트 `Project.toml`의 `[deps]`에 `LinearAlgebra`를 추가했다. 루트 테스트가 `NuriCore`의 테스트를 포함하기 때문이다.
- 검수 결과: `Pkg.test()` 459개 통과, 벤치마크 29개 통과.
- 명세에 없는 독립 검사: 저항 사슬과 해석해의 차이는 모든 셀에서 0.625 K(= q dx²/(8k), N = 10). 상태 절점 3개와 대수 절점 2개의 회로에서 행렬 지수 해와 비교한 RK4 관측 차수는 4.01.
