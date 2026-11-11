# 003 보고서

## 구현한 것

- `packages/NuriHeat/src/NuriHeat.jl`: 정상 문제의 `assemble` 분리, 비정상 문제 타입, 시간 적분 기법 3개와 공통 θ 전진 루프, 안정 조건 검사, 케이스 실행 및 온도 요약 등록.
- `packages/NuriCore/src/NuriCore.jl`, `bin/nuri.jl`: 기존 솔버 등록부에 요약 콜백을 함께 저장하고 `result_summary`를 제공. CLI의 솔버 이름 분기를 제거하고 기본 텍스트 표현을 유지.
- `packages/NuriHeat/test/runtests.jl`, `packages/NuriCore/test/runtests.jl`: 입력 오류, 안정 한계, 조립 계수, 셀 중심 초기 조건, 세 기법의 케이스 실행, CLI 및 요약 콜백 검증.
- `benchmarks/bench_heat1d_transient.jl`, `benchmarks/bench_heat1d_steady.jl`: 명세 6–9의 수치 검증 추가. 기존 정상 벤치마크에서는 보고서 존재 검사만 제거.
- `examples/heat1d_transient/rod.toml`: 비정상 막대 예제. 이 보고서에 오차와 관측 차수를 기록.

## 테스트 결과

AGENTS.md에 지정된 PowerShell 환경과 Julia 실행 파일을 사용했다. Pkg 명령은 실행하지 않았다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
```

두 명령 모두 종료 코드 0. 전체 테스트는 패키지 73개, CLI 12개, 벤치마크·보고서 검증 3개로 총 88개 통과했다. 별도 벤치마크 실행도 12개 모두 통과했다.

### 시간 수렴 — 반이산 정확해 기준

N = 10, L = k = ρc = 1, q = 0, 양 끝 온도 0 K, T0(x) = sin(πx), t_end = 0.1 s.
기준해는 sin(πx_i) exp(-λ_h t_end), λ_h = (4/dx²) sin²(πdx/2)이다.
차수는 직전 행에서 현재 행으로 시간 간격을 절반으로 줄였을 때의 값이다.

| 기법 | n_steps | L∞ 오차 [K] | 관측 차수 |
|---|---:|---:|---:|
| ExplicitEuler | 40 | 4.491373956700e-3 | — |
| ExplicitEuler | 80 | 2.233995882793e-3 | 1.007530321 |
| ExplicitEuler | 160 | 1.114102485728e-3 | 1.003744575 |
| ExplicitEuler | 320 | 5.563307519789e-4 | 1.001867192 |
| ImplicitEuler | 40 | 4.399563535828e-3 | — |
| ImplicitEuler | 80 | 2.211046246062e-3 | 0.992631206 |
| ImplicitEuler | 160 | 1.108365262034e-3 | 0.996295801 |
| ImplicitEuler | 320 | 5.548964576456e-4 | 0.998142902 |
| CrankNicolson | 40 | 1.813025985820e-5 | — |
| CrankNicolson | 80 | 4.532342617103e-6 | 2.000070774 |
| CrankNicolson | 160 | 1.133071759696e-6 | 2.000017691 |
| CrankNicolson | 320 | 2.832670716879e-7 | 2.000004422 |

EE와 IE는 모든 차수가 [0.9, 1.1], CN은 [1.9, 2.1] 안에 있다.
n_steps = 40에서 CN 오차 1.813025985820e-5 K는 IE 오차의 1/50인 8.799127071655e-5 K보다 작다.

### 공간·시간 수렴 — 연속 정확해 기준

CrankNicolson, n_steps = N. 나머지 조건은 위와 같고 기준해는 sin(πx) exp(-π²t_end)이다.
L2 오차는 셀 폭 가중 평균 제곱 오차의 제곱근이다.

| N = n_steps | L2 오차 [K] | 관측 차수 |
|---:|---:|---:|
| 20 | 4.823467398501e-4 | — |
| 40 | 1.205291923296e-4 | 2.000688004 |
| 80 | 3.012869897662e-5 | 2.000172331 |
| 160 | 7.531949682320e-6 | 2.000043108 |

모든 차수가 [1.9, 2.1] 안에 있다.

### 정상 상태 및 기존 기능

- 명세 9의 조건에서 비정상 최종 온도와 정상해의 최대 차이: 2.8421709430404007e-13 K < 1e-8 K.
- 기존 선형 정상해 최대 오차: 5.684341886080802e-14 K. 에너지 상대 차이: 1.8189894035458565e-14.
- 기존 균일 열원 관측 차수: 2.000000000018, 2.000000000282, 2.000000000373. MMS 관측 차수: 2.001335495008, 2.000333760420, 2.000083433102.
- 비정상 예제 CLI 종료 코드 0. CLI 파일에 `heat1d` 문자열이 없음을 테스트했다. 기존 정상 예제와 CLI 검증도 모두 통과했다.
- `git diff --check` 통과. git 쓰기 명령은 실행하지 않았다. 기준해, 허용 오차, 격자열, 시간 단계열을 변경하지 않았다.

## 명세와 다른 점

없음

## 질문

없음
