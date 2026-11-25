# 015 보고서

## 구현한 것

| 파일 | 변경 |
|---|---|
| `packages/NuriODE/src/NuriODE.jl`, `state_events.jl`, `event_location.jl`, `event_integrator.jl` | 감시 함수의 방향 검사, δ 표본, Illinois 근 찾기, 동시 사건 처리, 기록, 재시작 통계를 추가했다. |
| `packages/NuriODE/src/bdf.jl`, `bdf_dense.jl` | 걸음을 받아들인 뒤 간격과 차수를 바꾸기 전에 적분기 전용 기록 사본을 갱신하고 q차 라그랑주 보간을 계산한다. |
| `packages/NuriSystem/src/NuriSystem.jl`, `block_events.jl`, `event_signal_blocks.jl`, `limited_second_order.jl` | 블록 이벤트 인터페이스, 모드별 미분, 절댓값과 네 가지 이벤트 블록을 추가했다. |
| `packages/NuriSystem/src/simulate.jl`, `simulate_events.jl`, `simulation_events.jl`, `event_case.jl`, `case_solver.jl` | 기록 격자의 가변 간격 적분, 사건 전 출력 보관, TOML 블록 설정, CLI 사건 수 요약을 연결했다. |
| `examples/system/bouncing_ball.toml`, `bouncing_ball_contact.toml` | 순간 충돌과 연속 접촉의 C21 케이스를 추가했다. |
| `packages/NuriODE/test/state_events.jl`, `packages/NuriSystem/test/state_events.jl`, `packages/NuriSystem/test/c21_system_fixtures.jl`, 각 `runtests.jl`, `test/runtests.jl` | 명세의 단위 시험 1~21, 사건 전 상태 복사, 목표 시각의 재설정, CLI 실행을 검증했다. |
| `benchmarks/c21_problems.jl`, `bench_events.jl`, `compare/events_work_precision.jl`, `compare/events_system_work_precision.jl` | C21 문제와 기준해 지표, E1~E6 판정, 각 층의 작업량·정밀도 측정을 추가했다. |

## 테스트 결과

`AGENTS.md`의 샌드박스 환경 변수와 Julia 1.13.3 실행 파일을 사용했다.

```powershell
& $julia --startup-file=no test\runtests.jl
& $julia --startup-file=no benchmarks\run.jl
& $julia --startup-file=no bin\nuri.jl run <case.toml>
& $julia --startup-file=no benchmarks\compare\events_work_precision.jl .codex-depot\task-015-ode-work-precision.csv
& $julia --startup-file=no benchmarks\compare\events_system_work_precision.jl .codex-depot\task-015-system-work-precision.csv
```

| 검증 | 결과 |
|---|---|
| 루트 테스트 | 3,742개 통과. 패키지 검사 2,735개, 새 CLI 검사 4개, `test/cleanup.jl` 검사 973개를 포함한다. |
| 벤치마크 실행기 | 430개 통과. C21 전용 검사는 163개다. |
| 기존 CLI | 11개 종료 코드 0. 사전·사후 파일의 SHA-256이 모두 일치했다. |
| 새 CLI | 순간 충돌은 `events = 243`, 연속 접촉은 `events = 90`을 출력했다. 연속 접촉의 모드 전환은 19건이다. |
| 기존 벤치마크 출력 | 명세가 제외한 줄을 빼고 유니코드 문자 순서를 직접 비교했다. 차이는 0줄이다. |
| 작업량·정밀도 | 두 스크립트를 각각 한 번 실행해 종료 코드 0과 114행 CSV를 얻었다. |

패키지별·루트 `Pkg.test()`와 MATLAB·Simulink를 사용하는 10회 교대 속도 판정은 검수 실행 범위다.

### 관측 수렴 차수

기존 벤치마크의 관측 차수는 기준 실행과 일치했다. 대표 출력의 값을 아래에 적었다.

| 문제 | 관측 차수 |
|---|---|
| 코어 자체 검사 | 2.0, 2.0 |
| 정상 열전도 MMS | 2.0013354950, 2.0003337604, 2.0000834331 |
| 과도 열전도 전진 Euler | 1.0075303205, 1.0037445754, 1.0018671916 |
| 과도 열전도 후진 Euler | 0.9926312057, 0.9962958005, 0.9981429020 |
| 과도 열전도 Crank–Nicolson | 2.0000707739, 2.0000176913, 2.0000044220 |
| 1차 지연 RK4 | 4.0602201375, 4.0300828964, 4.0150307875 |

### C21 정확도

E1의 오차는 19개 허용 오차 각각에서 계산한 값의 최댓값이다. E3~E6의 상대 허용 오차는 1e-10이다. 절대 허용 오차는 순간 충돌에 1e-10, 연속 접촉에 1e-13을 썼다.

| 기준 | 측정 항목 | NuriODE | NuriSystem | 판정 |
|---|---|---:|---:|---|
| E1 | 저항 없는 DOPRI5 튐 수 | 19점 모두 244 | 19점 모두 244 | 통과 |
| E1 | 첫 100번 최대 시간 오차 [s], ≤ 1e-10 | 9.22284471e-12 | 8.90310048e-12 | 통과 |
| E1 | 마지막 튐과 해석 극한의 차이 [s], ≤ 1e-9 | 1.77653448e-10 | 1.77507786e-10 | 통과 |
| E2 | 저항 있는 DOPRI5 튐 수 | 19점 모두 243 | 19점 모두 243 | 통과 |
| E3·E3s | 저항 있는 마지막 튐 오차 [s], 각각 ≤ 2e-8, ≤ 1e-7 | 2.61328736e-9 | 1.31352884e-8 | 통과 |
| E4 | 보정 초기 속도의 마지막 튐 오차 [s], ≤ 1e-7 | 1.62049432e-8 | — | 통과 |
| E5 | 연속 접촉 DOPRI5 최대 상대 오차, ≤ 1e-7 | 2.51333469e-9 | 2.39475515e-9 | 통과 |
| E6 | 연속 접촉 BDF 최대 상대 오차, ≤ 1e-6 | 1.10881818e-7 | 1.07486849e-7 | 통과 |
| E6 | 연속 접촉 NDF 최대 상대 오차, ≤ 1e-6 | 9.26211521e-8 | 9.10127996e-8 | 통과 |

### 출판값과의 비교

극한 시각과 보정 초기 속도는 닫힌 해를 기준으로 삼았다. [C21 기준해 설명](../../benchmarks/data/c21_reference_info.txt), [015 명세의 출판값 표](../tasks/015-state-events.md)

| 항목 | 기준해 | 출판값 | 차이 (기준해 − 출판값) |
|---|---:|---:|---:|
| 저항 없는 극한 시각 [s] | 27.129019335614225 | 27.129019 (Simulink) | +3.35614225e-7 |
| 저항 있는 극한 시각 [s] | 25.589457570117118 | 25.589465 (Simulink) | −7.42988288e-6 |
| 저항 있는 극한 시각 [s] | 25.589457570117118 | 25.5894 (Modelica) | +5.75701171e-5 |
| 보정 초기 속도 [m/s] | 4.405230456446481 | 4.39563 | +9.60045645e-3 |

최대 높이 h는 [m], 최대 눌림 w는 [mm]이다. NuriSystem 열은 E5의 DOPRI5 실행에서 읽었다. 표 2는 Heitmann, Junglas, Petrucha (2021)의 Simulink 해답이며, 원문 수치를 옮긴 [검수 시제품](../../prototypes/015-state-events/matlab/simulink_fidelity.m)을 사용했다.

| 번호 | 표 2 h | 기준해 h | NuriSystem h | 표 2 w | 기준해 w | NuriSystem w |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 10.00000000000 | 10.00000000000000 | 10.00000000000000 | 9.87399975 | 9.873999745619 | 9.873999745535 |
| 2 | 2.49475864884 | 2.49475864922217 | 2.49475864912523 | 4.97196356 | 4.971963558941 | 4.971963558775 |
| 3 | 0.63279737764 | 0.63279737814174 | 0.63279737807157 | 2.51186760 | 2.511867597197 | 2.511867597016 |
| 4 | 0.16059402954 | 0.16059402980268 | 0.16059402977118 | 1.26915027 | 1.269150274663 | 1.269150274506 |
| 5 | 0.04046743537 | 0.04046743554552 | 0.04046743553412 | 0.64034298 | 0.640342986771 | 0.640342986665 |
| 6 | 0.01002956662 | 0.01002956671200 | 0.01002956670784 | 0.32202875 | 0.322028752361 | 0.322028752274 |
| 7 | 0.00239944058 | 0.00239944062100 | 0.00239944061948 | 0.16086111 | 0.160861108097 | 0.160861108032 |
| 8 | 0.00053018975 | 0.00053018976231 | 0.00053018976179 | 0.07923061 | 0.079230614541 | 0.079230614520 |
| 9 | 0.00009492532 | 0.00009492532188 | 0.00009492532181 | 0.03784056 | 0.037840558829 | 0.037840558818 |
| 10 | 0.00000588511 | 0.00000588511602 | 0.00000588511601 | 0.01701582 | 0.017015816123 | 0.017015816116 |

### 같은 정확도의 시간 비

각 스크립트는 첫 풀이로 컴파일을 마치고 0.1 s 이상인 묶음 일곱 개를 잰다. 처음 두 묶음을 제외한 평균을 풀이 한 번의 시간으로 환산했다. 아래 수치는 저장된 MATLAB·Simulink 실행과 비교한 한 번의 측정이다.

NuriSystem의 연속 접촉 DOPRI5/ode45 비교는 16점에서 중앙값 1.0785, 최댓값 1.2365였다. 명세에 따라 이 쌍의 판정은 작업 016에 속한다.

```text
NuriODE ÷ MATLAB 같은 정확도의 시간 비
problem      pair             points     median    maximum
bounce_drag  dopri5/ode45         18     0.0070     0.0108
bounce_drag  bdf/ode15s           18     0.0276     0.0333
bounce_drag  ndf/ode15s           17     0.0252     0.0285
contact      dopri5/ode45         19     0.0280     0.0310
contact      bdf/ode15s           18     0.0378     0.0455
contact      ndf/ode15s           17     0.0329     0.0423
작업량-정밀도 CSV 저장 .codex-depot\task-015-ode-work-precision.csv
```

```text
NuriSystem ÷ Simulink 같은 정확도의 시간 비
problem      pair             points     median    maximum
bounce_drag  dopri5/ode45         19     0.5923     0.7114
bounce_drag  bdf/ode15s           16     0.3957     0.5626
bounce_drag  ndf/ode15s           15     0.3640     0.5072
contact      dopri5/ode45         16     1.0785     1.2365
contact      bdf/ode15s           12     0.4765     0.6012
contact      ndf/ode15s           10     0.4675     0.6429
작업량-정밀도 CSV 저장 .codex-depot\task-015-system-work-precision.csv
```

### 기준 실행과 달라진 전체 줄

기준 실행은 구현 전에 `.codex-depot/task-015-baseline/`, 변경 후 실행은 `.codex-depot/task-015-after/`에 저장했다. 아래는 명세가 제외를 허용한 줄의 전체 기록이다. 기존 CLI 출력 및 나머지 벤치마크 출력의 차이는 0줄이다.

```diff
- Nuri benchmarks |  265    265  1m18.9s
+ EVENTS NuriODE bounce_linear dopri5 rtol=0.001 atol=0.001 count=244 error_s=7.293721182577428e-12 limit_error_s=1.7702461718727136e-10 scd=11.137050842500505
+ EVENTS NuriSystem bounce_linear dopri5 rtol=0.001 atol=0.001 count=244 error_s=8.743228363528033e-12 limit_error_s=1.7557511000632076e-10 scd=11.058328178168296
+ EVENTS NuriODE bounce_drag dopri5 rtol=0.001 atol=0.001 count=243 error_s=0.018805360133431037 limit_error_s=0.020141206564481706 scd=1.7257183451735563
+ EVENTS NuriSystem bounce_drag dopri5 rtol=0.001 atol=0.001 count=243 error_s=0.0005180854204454022 limit_error_s=0.0007175021889764821 scd=3.285598629116473
+ EVENTS NuriODE bounce_linear dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=244 error_s=7.563727422166266e-12 limit_error_s=1.7765344750841905e-10 scd=11.121264130432774
+ EVENTS NuriSystem bounce_linear dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=244 error_s=7.837286375433905e-12 limit_error_s=1.772484381490358e-10 scd=11.105834283766926
+ EVENTS NuriODE bounce_drag dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=243 error_s=0.00787291425306691 limit_error_s=0.00867480980829427 scd=2.1038644786002356
+ EVENTS NuriSystem bounce_drag dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=243 error_s=0.0002737148304916559 limit_error_s=0.00040089169776891254 scd=3.5627016708902115
+ EVENTS NuriODE bounce_linear dopri5 rtol=0.0001 atol=0.0001 count=244 error_s=8.427036846114788e-12 limit_error_s=1.7635670701565687e-10 scd=11.074325107178872
+ EVENTS NuriSystem bounce_linear dopri5 rtol=0.0001 atol=0.0001 count=244 error_s=8.007816632016329e-12 limit_error_s=1.7677592722975533e-10 scd=11.09648588016101
+ EVENTS NuriODE bounce_drag dopri5 rtol=0.0001 atol=0.0001 count=243 error_s=0.0033212504629389628 limit_error_s=0.003790984327437741 scd=2.4786983720466798
+ EVENTS NuriSystem bounce_drag dopri5 rtol=0.0001 atol=0.0001 count=243 error_s=0.0002540588492649931 limit_error_s=0.00025782996047496454 scd=3.595065673337734
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=244 error_s=7.840839089112706e-12 limit_error_s=1.7618972947275324e-10 scd=11.105637458709442
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=244 error_s=8.29558643999917e-12 limit_error_s=1.7573498212186678e-10 scd=11.081152906968967
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=243 error_s=0.0016049364962356094 limit_error_s=0.001902494164266244 scd=2.794542146985012
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=243 error_s=0.0005931187199266219 limit_error_s=0.0006905509196393211 scd=3.2268583686111874
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0e-5 atol=1.0e-5 count=244 error_s=7.613465413669473e-12 limit_error_s=1.7606893720767403e-10 scd=11.118417620829268
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-5 atol=1.0e-5 count=244 error_s=7.510436716984259e-12 limit_error_s=1.7604051549824362e-10 scd=11.12433480889969
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0e-5 atol=1.0e-5 count=243 error_s=0.001187032367063523 limit_error_s=0.0013852086947849784 scd=2.9255374388841315
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-5 atol=1.0e-5 count=243 error_s=0.0002693557075801323 limit_error_s=0.0003397893147685238 scd=3.569673817428982
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=244 error_s=7.968736781549524e-12 limit_error_s=1.7550760844642355e-10 scd=11.09861051828813
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=244 error_s=8.44480041450879e-12 limit_error_s=1.7503154481346428e-10 scd=11.073410610142917
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=243 error_s=0.00034938517397620217 limit_error_s=0.000447085331558128 scd=3.4566955280792966
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=243 error_s=0.00021203792674029387 limit_error_s=0.0002685032486589023 scd=3.67358645085974
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0e-6 atol=1.0e-6 count=244 error_s=8.267164730568766e-12 limit_error_s=1.7605117363928002e-10 scd=11.082643408584367
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-6 atol=1.0e-6 count=244 error_s=6.81055212226056e-12 limit_error_s=1.7750778624758823e-10 scd=11.166817678993034
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0e-6 atol=1.0e-6 count=243 error_s=0.00013132442962771051 limit_error_s=0.00017812050944598923 scd=3.881654476761868
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-6 atol=1.0e-6 count=243 error_s=9.029554387751659e-5 limit_error_s=0.00013225153244889043 scd=4.044333681770189
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=244 error_s=6.73949784868455e-12 limit_error_s=1.7702106447359256e-10 scd=11.171372460982434
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=244 error_s=6.824762976975762e-12 limit_error_s=1.7693579934530135e-10 scd=11.165912427009404
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=243 error_s=4.727760815015358e-5 limit_error_s=7.071603335262466e-5 scd=4.3253445032237945
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=243 error_s=4.092978645076073e-5 limit_error_s=5.6658693729616516e-5 scd=4.38796052125989
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=244 error_s=7.918998790046317e-12 limit_error_s=1.7640289229348127e-10 scd=11.10132972339086
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=244 error_s=6.945555242054979e-12 limit_error_s=1.773763358414726e-10 scd=11.158293030139212
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=243 error_s=1.081975050709616e-5 limit_error_s=1.9008210781379375e-5 scd=4.965782753521562
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=243 error_s=4.185910874809906e-6 limit_error_s=8.771641148541676e-6 scd=5.378210022769983
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=244 error_s=7.535305712735862e-12 limit_error_s=1.759410395152372e-10 scd=11.122899123354536
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=244 error_s=7.414513447656645e-12 limit_error_s=1.7606183178031642e-10 scd=11.129917342805644
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=243 error_s=2.6489721705047486e-6 limit_error_s=6.744885123310951e-6 scd=5.5769226042772155
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=243 error_s=3.16376650388861e-6 limit_error_s=5.436652454449131e-6 scd=5.4997955763168
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0e-8 atol=1.0e-8 count=244 error_s=7.847944516470307e-12 limit_error_s=1.7627854731472326e-10 scd=11.105244075999662
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-8 atol=1.0e-8 count=244 error_s=7.16582349014061e-12 limit_error_s=1.7696066834105295e-10 scd=11.144733893658332
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0e-8 atol=1.0e-8 count=243 error_s=4.067369268057064e-7 limit_error_s=1.6347976092845329e-6 scd=6.39068639710625
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-8 atol=1.0e-8 count=243 error_s=4.4176105262749843e-7 limit_error_s=1.236301880425117e-6 scd=6.354812575867413
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=244 error_s=7.609912699990673e-12 limit_error_s=1.7711698774292017e-10 scd=11.118620325375261
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=244 error_s=8.022027486731531e-12 limit_error_s=1.7670487295617932e-10 scd=11.095715854282147
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=243 error_s=2.8208803115603587e-7 limit_error_s=7.078048191999642e-7 scd=6.54961534033581
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=243 error_s=2.1630401292327406e-7 limit_error_s=1.0441317321863153e-6 scd=6.664935423352088
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0e-9 atol=1.0e-9 count=244 error_s=9.2228447101661e-12 limit_error_s=1.7418244624423096e-10 scd=11.035135103742766
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-9 atol=1.0e-9 count=244 error_s=7.823075520718703e-12 limit_error_s=1.7558221543367836e-10 scd=11.106622477235364
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0e-9 atol=1.0e-9 count=243 error_s=5.692483284747141e-8 limit_error_s=1.4986724750087888e-7 scd=7.244698235961434
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-9 atol=1.0e-9 count=243 error_s=4.889897908810781e-8 limit_error_s=1.4841319995184676e-7 scd=7.310700207973101
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=244 error_s=7.222666909001418e-12 limit_error_s=1.7746160096976382e-10 scd=11.141302413233058
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=244 error_s=7.904787935331115e-12 limit_error_s=1.7677947994343413e-10 scd=11.102109776554148
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=243 error_s=2.4096170392340355e-8 limit_error_s=4.132699515935201e-8 scd=7.618051974422308
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=243 error_s=1.2891021583527618e-8 limit_error_s=1.9572976128756636e-8 scd=7.889712664453536
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0e-10 atol=1.0e-10 count=244 error_s=8.466116696581594e-12 limit_error_s=1.752589184889075e-10 scd=11.072315749524641
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-10 atol=1.0e-10 count=244 error_s=8.245848448495963e-12 limit_error_s=1.7547918673699314e-10 scd=11.08376465141518
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0e-10 atol=1.0e-10 count=243 error_s=6.6656618002980395e-9 limit_error_s=2.6132873642836785e-9 scd=8.1761567251775
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-10 atol=1.0e-10 count=243 error_s=1.4883298149470647e-8 limit_error_s=1.3135288412513546e-8 scd=7.827300818158623
+ EVENTS NuriODE bounce_compensated dopri5 rtol=1.0e-10 atol=1.0e-10 count=244 error_s=1.6204943165121222e-8 limit_error_s=1.6204943165121222e-8 scd=7.790352487810884
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=244 error_s=7.545963853772264e-12 limit_error_s=1.7713119859763538e-10 scd=11.122285279461666
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=244 error_s=7.961631354191923e-12 limit_error_s=1.7684698150333134e-10 scd=11.098997935336037
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=243 error_s=7.711022931289335e-10 limit_error_s=2.226236972546758e-9 scd=9.112888005354222
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=243 error_s=2.034941104511745e-9 limit_error_s=3.732473885520449e-9 scd=8.69144815565532
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0e-11 atol=1.0e-11 count=244 error_s=8.316902722071973e-12 limit_error_s=1.7577761468601238e-10 scd=11.080038378174473
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-11 atol=1.0e-11 count=244 error_s=8.65085780787922e-12 limit_error_s=1.7544365960020514e-10 scd=11.062940826320444
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0e-11 atol=1.0e-11 count=243 error_s=1.6566659155614616e-10 limit_error_s=2.4876101178961108e-11 scd=9.780765062888294
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-11 atol=1.0e-11 count=243 error_s=2.381881358815008e-10 limit_error_s=1.1318945780658396e-11 scd=9.623079874463308
+ EVENTS NuriODE bounce_linear dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=244 error_s=8.395062423005584e-12 limit_error_s=1.7645973571234208e-10 scd=11.075976070238728
+ EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=244 error_s=8.903100479074055e-12 limit_error_s=1.75820247250158e-10 scd=11.050458725212966
+ EVENTS NuriODE bounce_drag dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=243 error_s=1.206181821089558e-10 limit_error_s=1.9305446130601922e-11 scd=9.918587221263827
+ EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=243 error_s=1.0963674412778346e-10 limit_error_s=1.9610979506978765e-11 scd=9.960043870143968
+ EVENTS NuriODE bounce_linear dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=244 error_s=8.185452315956354e-12 limit_error_s=1.7544365960020514e-10 scd=11.086957317119923
+ EVENTS NuriSystem bounce_linear dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=244 error_s=7.251088618431822e-12 limit_error_s=1.765094737038453e-10 scd=11.139596787155027
+ EVENTS NuriODE bounce_drag dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=243 error_s=2.0090595853616833e-11 limit_error_s=1.9126034089822497e-10 scd=10.697007182609623
+ EVENTS NuriSystem bounce_drag dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=243 error_s=3.575095774976944e-11 limit_error_s=2.0368062791931152e-10 scd=10.446712319181268
+ EVENTS NuriODE contact dopri5 rtol=1.0e-10 atol=1.0e-13 heights=37 depressions=37 error=2.5133346901547387e-9 scd=8.599749674396351
+ EVENTS NuriSystem contact dopri5 rtol=1.0e-10 atol=1.0e-13 heights=37 depressions=36 error=2.394755150012486e-9 scd=8.620738884100968
+ EVENTS NuriODE contact bdf rtol=1.0e-10 atol=1.0e-13 heights=27 depressions=27 error=1.1088181804813878e-7 scd=6.95513966186465
+ EVENTS NuriSystem contact bdf rtol=1.0e-10 atol=1.0e-13 heights=28 depressions=26 error=1.0748684868476132e-7 scd=6.968644669637077
+ EVENTS NuriODE contact ndf rtol=1.0e-10 atol=1.0e-13 heights=30 depressions=30 error=9.262115206246613e-8 scd=7.033289821363502
+ EVENTS NuriSystem contact ndf rtol=1.0e-10 atol=1.0e-13 heights=28 depressions=27 error=9.101279961303871e-8 scd=7.0408975262457965
+ System speed 구조 bouncing_ball 저장 원소: 2 누락: 0
+ System speed 구조 bouncing_ball_contact 저장 원소: 5 누락: 0
+ Nuri benchmarks |  430    430  1m15.7s
```

### BDF·NDF 보간의 한계

재시작 직후 첫 걸음은 q = 1이므로 보간식은 두 마디를 잇는 직선이다. 그 안에서 감시 함수가 0을 떠났다 돌아오는 짧은 비행을 놓칠 수 있다. MATLAB `ode15s`에도 같은 한계가 있다. 순간 충돌에서는 재시작마다 1차 걸음 오차가 쌓여 멈춤 조건에 일찍 도달할 수 있다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 열 격자와 TwoMasses의 제자리 우변이 호출당 112바이트를 할당했다. | 새 미분 훅을 거치면서 컴파일러가 상태 슬라이스 두 개의 동적 호출을 인라인하지 못했다. `nothing` 분기만으로는 112바이트가 남았다. | 모드가 없는 분기에서 `nothing`을 전달하고 기본 훅을 인라인했다. 격자와 TwoMasses는 다시 0바이트이며 건물 10방과 100방도 각각 2,784바이트와 27,264바이트로 기준 출력과 같았다. | 해결 |
| 임시 벤치마크 점검에서 Julia가 파일 경로를 변수로 읽어 종료했다. | PowerShell이 `-e`에 전달한 식의 경로 인용 부호를 바꿨다. | 명세의 파일 실행 형식으로 벤치마크 실행기 전체를 검증했다. | 해결 |
| 출력 비교용 임시 `.ps1` 파일을 직접 실행할 수 없었다. | PowerShell의 실행 정책이 스크립트 파일 호출을 차단했다. | 비교 명령을 현재 PowerShell 세션의 명령으로 실행했다. | 우회 |
| 보고서 인코딩 검사에서 BOM이 있다고 잘못 판정했다. | 문자열의 문화권 기반 접두사 비교에서 U+FEFF가 무시됐다. | 엄격한 UTF-8 디코딩 뒤 첫 문자의 코드 단위를 직접 확인했다. | 해결 |
| 상승 교차가 기록 격자 끝에 정확히 걸린 Switch의 출력이 계속 하위 입력이었다. | 끝점에서 감시값이 0이면 사건은 검출되지만, `u₂ > threshold`는 거짓이다. 재시작 첫 표본은 이미 양수여서 같은 교차가 다시 검출되지 않는다. | 명세의 모드 판정과 δ 규칙을 적용했다. 재현 값과 경계 처리 질문을 아래에 적었다. | 결정 대기 |

## 질문

단위 시험 14의 램프에서 `Switch` 임계값만 0.4999999999999999로 바꾸면, 시각 0.5 s에 램프와 임계값이 부동소수점 값까지 일치한다. 종료 사건 1건이 기록되지만 Switch 출력은 1.0 s까지 −1로 유지되어 끝 적분값이 −0.9999999999999998이다. 상승 교차가 걸음 끝의 정확한 0에 도착했을 때 사건 뒤 모드를 교차 방향으로 정해야 하는지 확인이 필요하다.

검수 답 (2026-11-25): 교차 방향으로 정하는 것이 맞다. 검수 에이전트가 `Switch`의 `apply_event!`를 모드 뒤집기로, `refresh_mode!`를 "같으면 그대로"로 고치고 시험을 더했다 (문제 기록 1.19).
