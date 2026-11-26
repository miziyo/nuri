# 016 보고서

## 구현한 것

| 파일 | 변경 |
|---|---|
| `packages/NuriSystem/src/block_kernels.jl` | 블록과 대수 루프를 구체 커널 타입별로 묶고, 묶음 번호와 위치로 커널을 찾아 실행한다. 내부 상태와 작업 공간은 시뮬레이션별 객체를 공유한다. |
| `packages/NuriSystem/src/simulate.jl`, `simulate_events.jl` | `SystemRHS`에 커널 묶음과 전체 출력·우변용 출력·미분 순서를 저장한다. 기록 시각과 이벤트 처리에서는 전체 출력 순서를 사용한다. |
| `packages/NuriSystem/src/signal_blocks.jl` | `Sum`의 부호 곱을 포트 번호 순서대로 누적한다. |
| `packages/NuriSystem/src/precompile_workload.jl`, `NuriSystem.jl` | 패키지 캐시 생성 중 `dx/dt = 2 - x`를 DOPRI5와 BDF로 풀어 공통 준비 코드의 컴파일 결과를 저장한다. |
| `packages/NuriSystem/test/block_kernels.jl`, `runtests.jl` | 묶음 수와 평가 순서, 대수 루프, 객체 공유, 우변·출력 할당, 덧셈 순서, 묶음 번호 오류를 검증한다. |

## 테스트 결과

`AGENTS.md`의 샌드박스 환경 변수와 Julia 1.13.3 실행 파일을 사용했다. 원본 출력은 `.codex-depot/016-baseline/`에, 구현 후 출력은 `.codex-depot/016-after/`에 저장했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no bin\nuri.jl run <case.toml>
& $julia --startup-file=no -e 'import NuriSystem; @time Base.compilecache(Base.PkgId(NuriSystem))'
& $julia --startup-file=no benchmarks\compare\block_speed.jl measure .codex-depot\016-after\block_speed.csv 3
& $julia --startup-file=no benchmarks\compare\block_speed.jl judge .codex-depot\016-after\block_speed.csv benchmarks\data\block_speed_main.csv
```

| 검증 | 결과 |
|---|---|
| 루트 테스트 | 3,851개 통과. 패키지 검증 2,820개와 `test/cleanup.jl` 검사 997개 포함. |
| 블록 커널 단위 테스트 | 명세의 단위 테스트 1~7을 통과했다. 지정한 다섯 시스템에서 제자리 우변과 전체 출력의 두 번째 호출은 각각 0 B를 할당했다. |
| 벤치마크 실행기 | 기준 실행은 새 할당 검사 4개 실패(428/432), 구현 후에는 432/432 통과. |
| 벤치마크 출력 | `Test Summary` 이후, 할당 줄과 실패 진단을 제외한 367줄을 문자 순서대로 비교했다. 차이 0줄. |
| CLI 출력 | 시스템 11개와 정상·과도 열전도 2개가 전후 모두 종료 코드 0. 저장한 출력의 SHA-256을 비교했다. 차이 0줄. |
| 블록 속도 | 7개 모델 모두 합격. 우변 할당은 모두 0 B이고 첫 실행 시간은 main보다 0.337~2.479초 짧았다. |
| NuriSystem 캐시 생성 | 같은 명령으로 기존 캐시를 읽은 뒤 `Base.compilecache`의 경과 시간을 측정했다. 구현 전 0.931091초, 구현 후 4.094124초, 증가분 3.163033초. |

패키지별·루트 `Pkg.test()`와 `alternating_timing.jl events_system 10`, `system_work_precision.jl` 속도 판정은 검수 범위다.

### 출력이 달라진 줄

합격 기준 2와 3의 비교 범위에서는 차이가 없다. 기준 2에서 제외한 할당 줄 가운데 값이 바뀐 네 줄의 전체 내용을 아래에 적었다.

| 구현 전 | 구현 후 |
|---|---|
| `System speed 할당 건물 10방: 2784 byte (31 블록)` | `System speed 할당 건물 10방: 0 byte (31 블록)` |
| `System speed 할당 건물 100방: 27264 byte (301 블록)` | `System speed 할당 건물 100방: 0 byte (301 블록)` |
| `System speed 할당 bouncing_ball: 528 byte (7 블록)` | `System speed 할당 bouncing_ball: 0 byte (7 블록)` |
| `System speed 할당 bouncing_ball_contact: 1872 byte (20 블록)` | `System speed 할당 bouncing_ball_contact: 0 byte (20 블록)` |

### 관측 수렴 차수

대표 사례의 관측 차수를 소수점 아래 여섯 자리로 표시했다. 출력 원문의 차수는 모두 기준 실행과 일치했다.

| 문제 | 관측 차수 |
|---|---|
| 1차 지연 Euler | 1.011832, 1.005969, 1.002996 |
| 1차 지연 Heun | 2.056157, 2.027558, 2.013651 |
| 1차 지연 RK4 | 4.060220, 4.030083, 4.015031 |
| 세제곱 대수 루프 RK4, 상태 | 4.093471, 4.049852, 4.025649 |
| 열회로망 RC RK4 | 4.060220, 4.030081, 4.015041 |
| 막대·탱크 연동 RK4, 매크로 간격 | 1.010541, 1.001043, 0.998165 |

### 블록 속도 측정과 판정

`measure` 전체 출력. 모델마다 새 프로세스 3개의 중앙값이다.

```text
two_masses   blocks=1 kinds=1 first_run=0.770 s run=1.8179e-05 s rhs=62.0 ns 0 byte
grid100      blocks=1 kinds=1 first_run=0.772 s run=3.2827e-04 s rhs=695.9 ns 0 byte
grid10000    blocks=1 kinds=1 first_run=0.953 s run=1.6822e-01 s rhs=67178.6 ns 0 byte
building10   blocks=31 kinds=4 first_run=0.878 s run=1.1938e-04 s rhs=375.5 ns 0 byte
building100  blocks=301 kinds=4 first_run=0.894 s run=9.3336e-04 s rhs=3213.6 ns 0 byte
bounce       blocks=7 kinds=6 first_run=1.231 s run=1.5046e-03 s rhs=68.6 ns 0 byte
contact      blocks=20 kinds=9 first_run=1.488 s run=5.6279e-03 s rhs=148.6 ns 0 byte
```

`judge` 전체 출력. 두 명령 모두 종료 코드 0이었다.

```text
model         kinds   run 비   run 한계   첫 실행 차 [s]   rhs byte   판정
two_masses       1    1.247      1.256           -2.420          0   합격
grid100          1    1.052      1.060           -2.433          0   합격
grid10000        1    0.960      1.050           -2.468          0   합격
building10       4    0.554      0.900           -2.474          0   합격
building100      4    0.576      0.900           -2.479          0   합격
bounce           6    0.099      0.900           -0.467          0   합격
contact          9    0.099      0.900           -0.337          0   합격
판정: 합격
```

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 기준 출력 수집 명령이 PowerShell에서 해석되지 않았다. | 사용하지 않는 보조 함수의 인자 선언 문법이 PowerShell과 맞지 않았다. | 보조 함수를 제거하고 저장 함수를 실행했다. 구현 파일을 바꾸기 전에 기준 실행을 모두 마쳤다. | 해결 |
| 기준 미리 컴파일 시간의 첫 두 시도에서 측정값을 얻지 못했다. | `@time_imports`를 해당 실행에서 찾지 못했다. `-e` 인자에 넣은 패키지 이름의 따옴표도 PowerShell의 인자 처리 과정에서 빠졌다. | 모듈을 불러온 뒤 `Base.PkgId(NuriSystem)`로 캐시 대상을 지정했다. 구현 전후에 같은 명령을 실행했다. | 해결 |
| 실행 중인 Julia 프로세스의 명령줄을 조회할 수 없었다. | 샌드박스에서 `Get-CimInstance`가 접근을 거부했다. | 실행 도구의 세션과 종료 코드로 각 실행을 추적했다. | 우회 |
| TwoMasses의 풀이 시간이 허용 한계에 가까웠다. | 블록이 하나인 경우에도 묶음 준비와 선택의 고정 비용이 든다. 시제품도 같은 경향을 보였다. | 전 모델에 같은 코드 경로를 사용했다. TwoMasses는 18.179 µs로 명세의 한계 18.310 µs를 충족했다. | 받아들임 |

## 질문

없음.
