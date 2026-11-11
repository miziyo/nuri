# 002 보고서

## 구현한 것

- `packages/NuriHeat/Project.toml`: 새 UUID, NuriCore 의존성과 테스트 설정.
- `packages/NuriHeat/src/NuriHeat.jl`: 균일 격자, 셀 중심 좌표, 정상 열전도 문제, 셀 중심 FVM 조립, 입력을 변경하지 않는 Thomas 알고리즘. `__init__`에서 솔버 등록.
- `Project.toml`, `bin/nuri.jl`: 루트 의존성·소스·워크스페이스 추가, NuriHeat 로드, 셀 수와 최소·최대 온도 출력.
- `examples/heat1d_steady/rod.toml`, `packages/NuriHeat/test/runtests.jl`: 예제와 알려진 4×4 해·잘못된 입력·API·CLI 검증.
- `benchmarks/bench_heat1d_steady.jl`: 선형 해, 균일 열원 및 제조해의 격자 수렴, 에너지 보존, 보고서 존재 검증.

## 테스트 결과

Julia 1.13.3에서 아래 환경과 명령으로 직접 실행했다. Pkg 명령은 실행하지 않았다.

```powershell
$ws = "C:\Users\USER\Desktop\julia"
$env:JULIA_DEPOT_PATH = "$ws\.codex-depot;"
$env:JULIA_LOAD_PATH = "$ws\packages\NuriCore;$ws\packages\NuriHeat;@stdlib"
$julia = "C:\Users\USER\.julia\juliaup\julia-1.13.3+0.x64.w64.mingw32\bin\julia.exe"
& $julia --startup-file=no packages\NuriHeat\test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no test\runtests.jl
```

세 실행 모두 종료 코드 0. NuriHeat 단위 테스트 15/15, 벤치마크 7/7 통과.
전체 테스트는 Workspace packages 43/43, CLI acceptance 12/12,
Benchmark and report acceptance 3/3 통과했다. CLI 하위 프로세스도 정상 종료했다.
`--compiled-modules=no` 재시도는 필요하지 않았다.

L2 오차는 `sqrt(sum(dx .* (T_num - T_exact).^2) / sum(dx))` [K],
관측 차수는 직전 격자 대비 `log(e_previous/e_current)/log(2)`다.

### 합격 기준 5: 균일 열원

명세 그대로 `q=1000 W/m³`, `k=2 W/(m·K)`, `L=1 m`, 양쪽 경계 `300 K`.

| N | dx [m] | L2 오차 [K] | 관측 차수 |
|---:|---:|---:|---:|
| 20 | 0.05 | 0.15624999999984368 | — |
| 40 | 0.025 | 0.03906249999948414 | 2.000000000017609 |
| 80 | 0.0125 | 0.009765624997960033 | 2.000000000282316 |
| 160 | 0.00625 | 0.002441406248858158 | 2.0000000003733778 |

모든 관측 차수가 1.9 이상이다.

### 합격 기준 6: 제조해

명세 그대로 `T=sin(πx/L)`, `q=k(π/L)²sin(πx/L)`, `k=1`, `L=1`, 양쪽 경계 `0 K`.

| N | dx [m] | L2 오차 [K] | 관측 차수 |
|---:|---:|---:|---:|
| 20 | 0.05 | 0.0014557255136760045 | — |
| 40 | 0.025 | 0.0003635946449875222 | 2.0013354950084463 |
| 80 | 0.0125 | 0.00009087763471985205 | 2.000333760419587 |
| 160 | 0.00625 | 0.00002271809482230582 | 2.0000834331017723 |

모든 관측 차수가 1.9 이상, 2.1 이하이다.

### 나머지 합격 기준

- 알려진 4×4 계의 해 `[1,2,3,4]`: 절대 허용 오차 `1e-12`, 상대 허용 오차 0으로 통과.
- `N<2`, `L<=0`, `k<=0`: `ArgumentError` 확인. `rod.toml` CLI 종료 코드 0 및 셀 수·최소·최대 온도 출력 확인.
- 선형 분포 (`N=10`): 최대 오차 `5.684341886080802e-14 K < 1e-10 K`.
- 균일 열원 (`N=40`): 경계 열유속 차이와 `qL`의 상대 차이 `1.8189894035458565e-14 < 1e-10`.
- 본 보고서에 기준 5·6의 측정 표를 포함했다. `git diff --check`에서 공백 오류 없음.

## 명세와 다른 점

구현 범위의 차이는 없음. 이번 실행의 사용자 지시에 따라 Git 쓰기 명령과 Pkg 명령을 실행하지 않았고, Manifest.toml을 수정하지 않았다. 검수자가 이후 `Pkg.resolve()`와 커밋을 수행한다. 전체 테스트는 Pkg 대신 위의 직접 실행 방식으로 검증했다.

## 질문

없음.
