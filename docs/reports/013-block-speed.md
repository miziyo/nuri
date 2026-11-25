# 013 보고서

## 구현한 것

- `packages/NuriSystem/src/NuriSystem.jl`, `block_dependencies.jl`에 블록 의존 구조와 시뮬레이션별 작업 공간 인터페이스를 연결했다.
- `packages/NuriSystem/src/thermal_network.jl`, `thermal_network_block.jl`, `thermal_nonlinear.jl`, `thermal_dependencies.jl`에 사전 색인, 희소 열수지, 선형 대수 절점의 LU 재사용, 열 의존성 전파를 구현했다.
- `packages/NuriSystem/src/simulate.jl`, `system_jacobian_pattern.jl`, `simulate_bdf.jl`, `algebraic_loop.jl`, `cosimulation.jl`에서 제자리 우변과 출력 기록이 작업 공간을 공유한다. BDF와 NDF는 블록 연결에서 구한 희소 구조를 사용한다.
- `packages/NuriSystem/src/case_solver.jl`에서 케이스 파일의 시스템 조립을 검증에서도 재사용할 수 있게 했다. `examples/system/make_heat_grid_case.jl`은 벤치마크와 같은 열 격자를 TOML로 저장한다.
- `packages/NuriSystem/test/system_speed.jl`, `system_speed_fixtures.jl`, 패키지와 루트의 `test/runtests.jl`, `benchmarks/bench_system_speed.jl`에 명세의 검증을 추가했다. 시간 비교 결과는 `benchmarks/data/nuri_system_013.csv`에 저장했다.

## 테스트 결과

AGENTS.md의 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`, 실행 파일을 그대로 사용했다. 샌드박스 안에서 실행한 명령은 다음과 같다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no --project=. benchmarks\compare\system_work_precision.jl task013 benchmarks\data\nuri_system_013.csv 10000 benchmarks\data\nuri_system_main.csv
```

- 루트 테스트 3,217개가 통과했다. 패키지 검증 2,439개와 `test/cleanup.jl`의 정리 규칙 검사 750개를 포함한다. NuriSystem 테스트가 사용하는 표준 라이브러리는 `Test`뿐이다. 새 6×6 케이스의 `run_case`와 Julia API 결과가 `==`이고 CLI 종료 코드는 0이었다.
- 10×10 열 격자의 두 번째 제자리 우변은 0 byte를 할당했다. 50×50 및 100×100 부품 조립의 3회 최솟값은 각각 0.0056575 s, 0.0296249 s이고, 시간 비는 5.2364로 상한 8보다 작았다.
- 벤치마크 153개가 통과했다. 열회로망 RC의 관측 차수는 Euler [1.011832, 1.005969, 1.002996], Heun [2.056157, 2.027558, 2.013651], RK4 [4.060220, 4.030081, 4.015041]이었다. 막대와 탱크의 연동 차수는 [1.010541, 1.001043, 0.998165]였다.

### 벤치마크 1~3

```text
System speed 정확도 two_masses 2 평균: -0.02070242418602904 최악: -1.4750949177778576
System speed 정확도 building 10 평균: 0.3571142177591414 최악: -0.18130133192036446
System speed 정확도 building 20 평균: 0.4129764014482027 최악: -0.13320148606425875
System speed 정확도 building 50 평균: 0.4002203425141626 최악: -0.11535774406176103
System speed 정확도 building 100 평균: 0.3850976102035906 최악: -0.07552308767969151
System speed 정확도 heat_grid 100 평균: 0.36688962085619076 최악: -0.7002339578836976
System speed 정확도 heat_grid 400 평균: 0.3501695370507478 최악: -0.6748133866671315
System speed 정확도 heat_grid 900 평균: 0.3485596991126155 최악: -0.6671085289492193
System speed 정확도 heat_grid 2500 평균: -0.11764545003967664 최악: -1.097120925901292
System speed 정확도 전체 54점 평균: 0.27585328385766067 최악: -1.4750949177778576
System speed 구조 algebraic_loop 저장 원소: 0 누락: 0
System speed 구조 lag 저장 원소: 1 누락: 0
System speed 구조 radiation_shield 저장 원소: 0 누락: 0
System speed 구조 rod_tank 저장 원소: 1 누락: 0
System speed 구조 thermal_rc 저장 원소: 1 누락: 0
System speed 구조 thermal_rc_bdf 저장 원소: 1 누락: 0
System speed 구조 thermal_rc_ndf 저장 원소: 1 누락: 0
System speed 구조 thermostat 저장 원소: 1 누락: 0
System speed 구조 혼합 대수 루프 저장 원소: 13 누락: 0
System speed 구조 건물 10방 저장 원소: 28 누락: 0
System speed 구조 격자 5×5 저장 원소: 105 누락: 0
System speed 할당 격자 2500절점: 0 byte
System speed 할당 TwoMasses: 0 byte
System speed 할당 건물 10방: 2784 byte, 상한 3968 byte (31 블록)
System speed 할당 건물 100방: 27264 byte, 상한 38528 byte (301 블록)
```

### 수정 전후 출력 비교

수정 전에 벤치마크 전체 출력과 예제 10개의 CLI 출력을 `.codex-depot/task013-baseline/`에 저장했다. 수정 후 벤치마크는 `.codex-depot/task013-benchmarks.txt`, CLI는 `.codex-depot/task013-after/`에 저장했다.

`Test Summary`와 그 다음 줄, `System speed` 줄을 제외한 169줄 중 아래 한 줄만 달랐다.

```diff
-Rod monolithic RK4 steps: 1000 maximum error [K]: 1.6484591469634324e-12 orders: not applicable
+Rod monolithic RK4 steps: 1000 maximum error [K]: 1.7621459846850485e-12 orders: not applicable
```

최대 절대 오차 차이는 `1.1368683772161603e-13 K`로 허용치 `1e-11 K` 이하였다. 온도·시간의 최대 상대 차이, 관측 차수의 최대 절대 차이, 단계 수 차이는 각각 0이었다.

기존 `examples/system/` 케이스 8개와 정상·비정상 열전도 `rod.toml` 2개의 CLI 출력은 모두 바이트 단위로 일치했다. 다른 줄은 없으며 모든 수치 종류의 최대 차이는 0이다.

### 첫 실행 시간

- 새 프로세스에서 생성한 50×50 케이스를 CLI로 읽어 적분하고 2,500개 출력을 기록하는 데 6.5630842 s가 걸렸다. PowerShell의 `Stopwatch`로 프로세스 시작부터 종료까지 쟀다.
- 별도의 새 프로세스에서 100방 모델을 조립하고 `BDF(relative_tolerance=1e-6, absolute_tolerance=1e-6)`로 600 s까지 두 번 실행했다. `@time`의 첫 실행은 0.437428 s였고 이 가운데 99.04%가 컴파일이었다. 같은 프로세스의 두 번째 실행은 0.003049 s였다.

### 시간 비교 스크립트 전체 출력

```text
two_masses      2 tol=1e-03 build=1.0417 s run=0.000015 s scd=2.840
two_masses      2 tol=1e-04 build=1.0417 s run=0.000017 s scd=3.036
two_masses      2 tol=1e-05 build=1.0417 s run=0.000020 s scd=4.672
two_masses      2 tol=1e-06 build=1.0417 s run=0.000023 s scd=5.498
two_masses      2 tol=1e-07 build=1.0417 s run=0.000029 s scd=5.446
two_masses      2 tol=1e-08 build=1.0417 s run=0.000031 s scd=6.568
building       10 tol=1e-03 build=0.2171 s run=0.000231 s scd=2.571
building       10 tol=1e-04 build=0.2171 s run=0.000246 s scd=3.485
building       10 tol=1e-05 build=0.2171 s run=0.000291 s scd=4.955
building       10 tol=1e-06 build=0.2171 s run=0.000351 s scd=4.829
building       10 tol=1e-07 build=0.2171 s run=0.000349 s scd=5.709
building       10 tol=1e-08 build=0.2171 s run=0.000484 s scd=6.967
building       20 tol=1e-03 build=0.0003 s run=0.000392 s scd=2.557
building       20 tol=1e-04 build=0.0003 s run=0.000438 s scd=3.540
building       20 tol=1e-05 build=0.0003 s run=0.000584 s scd=5.012
building       20 tol=1e-06 build=0.0003 s run=0.000594 s scd=4.882
building       20 tol=1e-07 build=0.0003 s run=0.000716 s scd=5.812
building       20 tol=1e-08 build=0.0003 s run=0.000953 s scd=6.951
building       50 tol=1e-03 build=0.0006 s run=0.000981 s scd=2.690
building       50 tol=1e-04 build=0.0006 s run=0.001055 s scd=3.270
building       50 tol=1e-05 build=0.0006 s run=0.001231 s scd=4.851
building       50 tol=1e-06 build=0.0006 s run=0.001466 s scd=4.852
building       50 tol=1e-07 build=0.0006 s run=0.001716 s scd=5.840
building       50 tol=1e-08 build=0.0006 s run=0.002055 s scd=7.030
building      100 tol=1e-03 build=0.0015 s run=0.001860 s scd=2.675
building      100 tol=1e-04 build=0.0015 s run=0.001987 s scd=3.312
building      100 tol=1e-05 build=0.0015 s run=0.002313 s scd=4.869
building      100 tol=1e-06 build=0.0015 s run=0.002732 s scd=4.918
building      100 tol=1e-07 build=0.0015 s run=0.003354 s scd=5.913
building      100 tol=1e-08 build=0.0015 s run=0.003714 s scd=6.960
heat_grid     100 tol=1e-03 build=0.0681 s run=0.000245 s scd=1.910
heat_grid     100 tol=1e-04 build=0.0681 s run=0.000290 s scd=4.808
heat_grid     100 tol=1e-05 build=0.0681 s run=0.000354 s scd=3.655
heat_grid     100 tol=1e-06 build=0.0681 s run=0.000440 s scd=4.703
heat_grid     100 tol=1e-07 build=0.0681 s run=0.000483 s scd=6.232
heat_grid     100 tol=1e-08 build=0.0681 s run=0.000617 s scd=6.379
heat_grid     400 tol=1e-03 build=0.0035 s run=0.000904 s scd=1.913
heat_grid     400 tol=1e-04 build=0.0035 s run=0.001074 s scd=4.706
heat_grid     400 tol=1e-05 build=0.0035 s run=0.001430 s scd=3.660
heat_grid     400 tol=1e-06 build=0.0035 s run=0.001836 s scd=4.710
heat_grid     400 tol=1e-07 build=0.0035 s run=0.002077 s scd=6.250
heat_grid     400 tol=1e-08 build=0.0035 s run=0.002572 s scd=6.390
heat_grid     900 tol=1e-03 build=0.0080 s run=0.002945 s scd=1.916
heat_grid     900 tol=1e-04 build=0.0080 s run=0.003467 s scd=4.681
heat_grid     900 tol=1e-05 build=0.0080 s run=0.003674 s scd=3.660
heat_grid     900 tol=1e-06 build=0.0080 s run=0.005372 s scd=4.712
heat_grid     900 tol=1e-07 build=0.0080 s run=0.005438 s scd=6.258
heat_grid     900 tol=1e-08 build=0.0080 s run=0.007273 s scd=6.383
heat_grid    2500 tol=1e-03 build=0.0321 s run=0.010861 s scd=1.917
heat_grid    2500 tol=1e-04 build=0.0321 s run=0.013285 s scd=4.667
heat_grid    2500 tol=1e-05 build=0.0321 s run=0.015221 s scd=3.661
heat_grid    2500 tol=1e-06 build=0.0321 s run=0.019538 s scd=4.713
heat_grid    2500 tol=1e-07 build=0.0321 s run=0.024966 s scd=6.262
heat_grid    2500 tol=1e-08 build=0.0321 s run=0.030026 s scd=6.383
heat_grid    4900 tol=1e-03 build=0.0485 s run=0.030131 s scd=1.918
heat_grid    4900 tol=1e-04 build=0.0485 s run=0.037051 s scd=4.663
heat_grid    4900 tol=1e-05 build=0.0485 s run=0.042569 s scd=3.661
heat_grid    4900 tol=1e-06 build=0.0485 s run=0.062953 s scd=4.713
heat_grid    4900 tol=1e-07 build=0.0485 s run=0.068947 s scd=6.264
heat_grid    4900 tol=1e-08 build=0.0485 s run=0.083710 s scd=6.384
heat_grid   10000 tol=1e-03 build=0.0844 s run=0.119259 s scd=1.918
heat_grid   10000 tol=1e-04 build=0.0844 s run=0.147860 s scd=4.661
heat_grid   10000 tol=1e-05 build=0.0844 s run=0.186157 s scd=3.661
heat_grid   10000 tol=1e-06 build=0.0844 s run=0.255283 s scd=4.713
heat_grid   10000 tol=1e-07 build=0.0844 s run=0.300148 s scd=6.265
heat_grid   10000 tol=1e-08 build=0.0844 s run=0.367528 s scd=6.384
System speed 같은 허용 오차의 정확도 (Nuri − Simulink 두 풀이기 중 더 정확한 값)
model        size  count     mean    worst
two_masses      2      6   -0.021   -1.475
building       10      6   +0.357   -0.181
building       20      6   +0.413   -0.133
building       50      6   +0.400   -0.115
building      100      6   +0.385   -0.076
heat_grid     100      6   +0.367   -0.700
heat_grid     400      6   +0.350   -0.675
heat_grid     900      6   +0.349   -0.667
heat_grid    2500      6   -0.118   -1.097
heat_grid    4900      0        -        -
heat_grid   10000      0        -        -
all                   54   +0.276   -1.475
System speed 같은 정확도의 시간 비 (Nuri ÷ Simulink 실행 시간)
model        size  count     median    maximum
two_masses      2      1     0.0160     0.0160
building       10      3     0.0652     0.0817
building       20      7     0.0525     0.0779
building       50      4     0.0369     0.0604
building      100      4     0.0434     0.0489
heat_grid     100      4     0.0102     0.0144
heat_grid     400      4     0.0098     0.0133
heat_grid     900      5     0.0134     0.0139
heat_grid    2500      1     0.0010     0.0010
heat_grid    4900      0        NaN        NaN
heat_grid   10000      0        NaN        NaN
System speed 같은 허용 오차의 시간 비 (이번 측정 ÷ 기준 측정)
model        size  count     median    maximum
two_masses      2      6     0.5575     0.6412
building       10      6     0.8655     0.9878
building       20      6     0.9063     1.0460
building       50      6     0.5584     0.6250
building      100      6     0.3729     0.4219
heat_grid     100      6     0.3969     0.4309
heat_grid     400      6     0.0718     0.0862
heat_grid     900      6     0.0279     0.0364
heat_grid    2500      0        NaN        NaN
heat_grid    4900      0        NaN        NaN
heat_grid   10000      0        NaN        NaN
```

## 명세와 다른 점

커밋된 main 측정값과 비교했을 때 20방 건물의 허용 오차 `1e-5`에서 시간 비가 1.0460으로 상한 1.0을 넘었다. main은 0.0005581 s, 이번 측정은 0.0005838 s였다. 이 모델의 6점 중앙값은 0.9063이다. 명세에 따라 비교 스크립트를 한 번 실행한 결과를 기록했다. 속도 최종 판정은 검수 에이전트가 main과 이 작업을 연달아 재서 한다.

900절점 격자의 main 대비 최대 시간 비는 0.0364로 상한 0.1 이하였다. Simulink 비교값이 있는 건물·격자에서 같은 정확도의 최대 시간 비는 모두 1.0 미만이었다. 해당 모델 중 가장 큰 시간 비는 10방 건물의 0.0817이었다.

## 겪은 문제

- 기존 NuriSystem 테스트는 통과했지만 새 격자 할당 검사에서 우변이 512 byte를 할당했다. 할당 추적으로 추상 원소 벡터에 대한 `only`가 순회 튜플을 만드는 것을 확인했다. 블록이 하나임을 검사한 분기에서 인덱스로 읽도록 바꿨다. 같은 검사에서 0 byte를 확인했다.
- 첫 벤치마크에서 CSV의 `1.0e-7`과 거듭제곱으로 계산한 `1.0000000000000001e-7`이 사전의 서로 다른 키가 되었다. 명세가 정한 10의 정수 거듭제곱의 지수로 두 값을 대응시켰다. 풀이기의 허용 오차와 기준 scd는 원래 값을 사용했다.
- 조립 방식 변경 뒤 `Rod monolithic RK4`의 마지막 자릿수가 달랐다. CSC 열 순회에서 밀집 곱과 다른 순서로 전도 유출량을 빼는 데서 발생했다. 기존 기준과 출력은 그대로 두고 명세의 반올림 허용 범위와 비교했다.

## 질문

없음.

## 검수 결과 (검수 에이전트, 2026-11-24)

- 검수 수정 2건: `SystemRHS`의 단일 열회로망 특수 경로를 지웠다 (일반 경로도 함수 안에서 0 byte). 쓰이지 않는 `ThermalNetwork(nodes, connections, outputs)` 생성자를 지웠다.
- 루트 `Pkg.test()`, 패키지 4개의 단독 `Pkg.test()`, `benchmarks/run.jl`이 통과했다. 예제 10개의 CLI 출력이 main과 바이트 단위로 같다. 벤치마크 출력은 `Rod monolithic RK4` 한 줄만 다르다 (오차 차이 1.1e-13 K).
- main 대비 시간 비 (main과 연달아 세 번 잼, 점마다 세 회차 중앙값의 비, 최댓값): 격자 900 0.034, 격자 400 0.086, 격자 100 0.42, 건물 100 0.40, 건물 50 0.69, 건물 20 0.80, 건물 10 0.92, TwoMasses 0.57. 한 회차만 보면 건물 10방의 최댓값이 0.98, 1.00, 1.16으로 흔들렸다 (`docs/problems/013-block-speed.md` 3.5).
- `benchmarks/data/nuri_system_013.csv`는 검수 수정 뒤 코드의 두 번째 회차 측정으로 바꿨다. 위 "시간 비교 스크립트 전체 출력"은 검수 수정 전 코드의 측정이다.
- Simulink 대비 같은 정확도의 시간 비 최댓값 (세 회차): 건물 0.040~0.084, 격자 100~900 0.012~0.016, 격자 2,500 0.001, TwoMasses 0.014.
- 0.5 s 묶음 재측정 (2026-11-25, main과 번갈아 세 번): 건물 10방의 회차별 최댓값 1.027, 0.991, 0.812, 나머지 모델은 모두 0.84 이하. 1.0을 넘은 점은 1회차 허용 오차 1e-3 하나뿐이다 (자세한 표는 `docs/problems/013-block-speed.md` 3.6). 2회차 측정을 `benchmarks/data/nuri_system_013_long.csv`, `nuri_system_main_long.csv`에 남겼다.
- 준비 비용 개선 (2026-11-25, 사용자 결정 "방법 1"): `system_jacobian_pattern`, `evaluation_groups`, `is_algebraic_loop`, `prepare_simulation`에서 블록 함수의 결과를 형이 정해진 내부 함수나 지역 변수로 받는다. 건물 10방의 준비 비용이 약 60 µs에서 약 23 µs로 줄었다. main → 기존 013 → 방법 1을 10번 번갈아 잰 같은 회차 안의 비 중앙값: 건물 10방 1e-3 0.73 (기존 0.90), 건물 20방 1e-3 0.63 (기존 0.78). 테스트와 벤치마크 153개가 통과했다. 자세한 내용은 `docs/problems/013-block-speed.md` 3.7~3.9, 자료는 `benchmarks/data/nuri_system_013_method1_cycles.csv`다.
