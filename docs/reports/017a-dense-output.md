# 017a 보고서

## 구현한 것

- `packages/NuriODE/src/stepping.jl`과 `packages/NuriODE/src/NuriODE.jl`에 `advance_step!`, `integrator_time`, `interpolate_state!`, `event_pending`을 구현하고 공개했다. DOPRI5의 4차 연속 확장과 BDF·NDF의 라그랑주 보간을 그대로 쓴다.
- `packages/NuriODE/src/event_integrator.jl`에서 종료 사건 탐색과 재설정을 나눴다. 재설정 전에는 사건 전 상태와 걸음의 보간 구간을 유지한다. 다음 호출에서 시각을 전진시키지 않고 재설정한다.
- `packages/NuriSystem/src/simulate.jl`과 `simulate_events.jl`에서 가변 간격 적분기의 걸음 안에 있는 기록 시각을 한 번에 처리한다. 사건과 같은 시각의 기록에는 사건 뒤 모드를 쓴다. 고정 간격과 연동 해석은 기존 기록 격자를 사용한다. `simulate_dopri5.jl`의 파일 설명을 실제 역할에 맞췄다.
- `packages/NuriODE/test/stepping.jl`과 `packages/NuriSystem/test/dense_recording.jl`을 추가하고 각 패키지 테스트 실행기에 연결했다. 초기 시각, 걸음의 양 끝, 보간 범위, 사건 전후 상태, 종료 시각의 사건, 우변 호출 수를 검사한다.

## 테스트 결과

AGENTS.md의 Julia 1.13.3 경로와 `JULIA_DEPOT_PATH`, `JULIA_LOAD_PATH`를 사용했다. 아래 명령의 `$julia`는 해당 실행 파일이다.

| 실행 명령 | 결과 |
|---|---|
| `& $julia --startup-file=no test\runtests.jl` | 전체 통과. 패키지 검증 4,264개, `test/cleanup.jl` 규칙 검사 1,023개, 루트 CLI와 벤치마크 실행 검사 모두 통과 |
| `& $julia --startup-file=no packages\NuriODE\test\runtests.jl` | 통과. 새 한 걸음·보간 1,074개, 톱니 사건 307개, 종료 시각 사건 24개 |
| `& $julia --startup-file=no packages\NuriSystem\test\runtests.jl` | 통과. 새 호출 수·정확도 6개, 사건 전후 모드 30개, 종료 기록과 같은 시각의 사건 3개 |
| `& $julia --startup-file=no benchmarks\run.jl` | 변경 전후 각각 432/432 통과 |
| `& $julia --startup-file=no bin\nuri.jl run <케이스 파일>` | 예제 13개가 변경 전후 모두 종료 코드 0 |

기존 관측 수렴 차수 출력은 문자 단위로 같았다. 예를 들어 공간 수렴의 `Observed orders`는 2.0, 2.0, 적분 대수 루프의 상태 x는 4.0934713545527455, 4.049852222554926, 4.025649227213827이었다.

DOPRI5, BDF, NDF의 기존 `solve_ode`와 목표 시각 API는 감쇠 문제로 비교했다. 기존 `solve_events`와 `advance_events_to!`는 종료·비종료 사건이 함께 있는 톱니 문제로 비교했다. 해당 경로의 시각, 상태 및 사건 기록을 부동소수점 비트열로 출력하고 통계, 재시작 수, 감시 함수 호출 수를 함께 비교했다. `legacy-ode.txt`는 전후 바이트 단위로 같았다.

단독·루트 `Pkg.test()`와 명세의 세 속도 판정은 검수 에이전트의 실행 범위다.

### 테스트 7의 우변 호출 수

| 방법 | `n_steps = 10` | `n_steps = 10000` | 호출 수 비 |
|---|---:|---:|---:|
| DOPRI5 | 326 | 332 | 1.0184 |
| BDF | 267 | 267 | 1.0000 |

두 방법과 두 격자에서 전체 기록값의 오차는 1e-6 미만이었다. 테스트 8의 두 기록 격자에서 사건 시각은 DOPRI5 0.5000000000000002 s, BDF와 NDF 0.5000000000000004 s였다. 100개 간격 격자의 0.50 s는 세 방법 모두 사건 전이므로 출력은 −1이었다. 끝 기록 시각과 사건 시각이 정확히 같은 별도 검사에서는 사건 뒤 값 1을 기록했다.

### 벤치마크 출력 전후 비교

수정 전 전체 출력은 `.codex-depot/017a-before/`, 수정 후 전체 출력은 `.codex-depot/017a-after/`에 저장했다. 두 `benchmarks.txt`에서 `Test Summary` 직전까지 373줄을 비교했다. 바뀐 줄은 모두 43개로, `EVENTS NuriSystem` 41개와 BDF 오차 2개였다. `EVENTS NuriODE`와 `System speed`를 포함한 나머지 330줄은 문자 단위로 같았다. 줄 번호는 전체 출력의 1부터 센 번호다.

| 줄 | 전 | 후 |
|---:|---|---|
| 3 | `EVENTS NuriSystem bounce_linear dopri5 rtol=0.001 atol=0.001 count=244 error_s=8.743228363528033e-12 limit_error_s=1.7557511000632076e-10 scd=11.058328178168296` | `EVENTS NuriSystem bounce_linear dopri5 rtol=0.001 atol=0.001 count=244 error_s=7.293721182577428e-12 limit_error_s=1.7702461718727136e-10 scd=11.137050842500505` |
| 5 | `EVENTS NuriSystem bounce_drag dopri5 rtol=0.001 atol=0.001 count=243 error_s=0.0005180854204454022 limit_error_s=0.0007175021889764821 scd=3.285598629116473` | `EVENTS NuriSystem bounce_drag dopri5 rtol=0.001 atol=0.001 count=243 error_s=0.018805360133431037 limit_error_s=0.020141206564481706 scd=1.7257183451735563` |
| 7 | `EVENTS NuriSystem bounce_linear dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=244 error_s=7.837286375433905e-12 limit_error_s=1.772484381490358e-10 scd=11.105834283766926` | `EVENTS NuriSystem bounce_linear dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=244 error_s=7.563727422166266e-12 limit_error_s=1.7765344750841905e-10 scd=11.121264130432774` |
| 9 | `EVENTS NuriSystem bounce_drag dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=243 error_s=0.0002737148304916559 limit_error_s=0.00040089169776891254 scd=3.5627016708902115` | `EVENTS NuriSystem bounce_drag dopri5 rtol=0.00031622776601683794 atol=0.00031622776601683794 count=243 error_s=0.007872914253255203 limit_error_s=0.008674809808599804 scd=2.103864478589849` |
| 11 | `EVENTS NuriSystem bounce_linear dopri5 rtol=0.0001 atol=0.0001 count=244 error_s=8.007816632016329e-12 limit_error_s=1.7677592722975533e-10 scd=11.09648588016101` | `EVENTS NuriSystem bounce_linear dopri5 rtol=0.0001 atol=0.0001 count=244 error_s=8.427036846114788e-12 limit_error_s=1.7635670701565687e-10 scd=11.074325107178872` |
| 13 | `EVENTS NuriSystem bounce_drag dopri5 rtol=0.0001 atol=0.0001 count=243 error_s=0.0002540588492649931 limit_error_s=0.00025782996047496454 scd=3.595065673337734` | `EVENTS NuriSystem bounce_drag dopri5 rtol=0.0001 atol=0.0001 count=243 error_s=0.0033212504629389628 limit_error_s=0.003790984327437741 scd=2.4786983720466798` |
| 15 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=244 error_s=8.29558643999917e-12 limit_error_s=1.7573498212186678e-10 scd=11.081152906968967` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=244 error_s=7.840839089112706e-12 limit_error_s=1.7618972947275324e-10 scd=11.105637458709442` |
| 17 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=243 error_s=0.0005931187199266219 limit_error_s=0.0006905509196393211 scd=3.2268583686111874` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-5 atol=3.1622776601683795e-5 count=243 error_s=0.0016049364962356094 limit_error_s=0.001902494164266244 scd=2.794542146985012` |
| 19 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-5 atol=1.0e-5 count=244 error_s=7.510436716984259e-12 limit_error_s=1.7604051549824362e-10 scd=11.12433480889969` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-5 atol=1.0e-5 count=244 error_s=7.613465413669473e-12 limit_error_s=1.7606893720767403e-10 scd=11.118417620829268` |
| 21 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-5 atol=1.0e-5 count=243 error_s=0.0002693557075801323 limit_error_s=0.0003397893147685238 scd=3.569673817428982` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-5 atol=1.0e-5 count=243 error_s=0.001187032367063523 limit_error_s=0.0013852086947849784 scd=2.9255374388841315` |
| 23 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=244 error_s=8.44480041450879e-12 limit_error_s=1.7503154481346428e-10 scd=11.073410610142917` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=244 error_s=7.968736781549524e-12 limit_error_s=1.7550760844642355e-10 scd=11.09861051828813` |
| 25 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=243 error_s=0.00021203792674029387 limit_error_s=0.0002685032486589023 scd=3.67358645085974` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-6 atol=3.162277660168379e-6 count=243 error_s=0.00034938517397620217 limit_error_s=0.000447085331558128 scd=3.4566955280792966` |
| 27 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-6 atol=1.0e-6 count=244 error_s=6.81055212226056e-12 limit_error_s=1.7750778624758823e-10 scd=11.166817678993034` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-6 atol=1.0e-6 count=244 error_s=8.267164730568766e-12 limit_error_s=1.7605117363928002e-10 scd=11.082643408584367` |
| 29 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-6 atol=1.0e-6 count=243 error_s=9.029554387751659e-5 limit_error_s=0.00013225153244889043 scd=4.044333681770189` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-6 atol=1.0e-6 count=243 error_s=0.00013132442817465062 limit_error_s=0.00017812050651144773 scd=3.881654481567188` |
| 31 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=244 error_s=6.824762976975762e-12 limit_error_s=1.7693579934530135e-10 scd=11.165912427009404` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=244 error_s=6.73949784868455e-12 limit_error_s=1.7702106447359256e-10 scd=11.171372460982434` |
| 33 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=243 error_s=4.092978645076073e-5 limit_error_s=5.6658693729616516e-5 scd=4.38796052125989` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-7 atol=3.162277660168379e-7 count=243 error_s=4.7277609485973926e-5 limit_error_s=7.071603455344189e-5 scd=4.325344490952882` |
| 35 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=244 error_s=6.945555242054979e-12 limit_error_s=1.773763358414726e-10 scd=11.158293030139212` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=244 error_s=7.918998790046317e-12 limit_error_s=1.7640289229348127e-10 scd=11.10132972339086` |
| 37 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=243 error_s=4.185910874809906e-6 limit_error_s=8.771641148541676e-6 scd=5.378210022769983` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0000000000000001e-7 atol=1.0000000000000001e-7 count=243 error_s=1.0819749324042505e-5 limit_error_s=1.900821120059959e-5 scd=4.965782801008213` |
| 39 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=244 error_s=7.414513447656645e-12 limit_error_s=1.7606183178031642e-10 scd=11.129917342805644` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=244 error_s=7.535305712735862e-12 limit_error_s=1.759410395152372e-10 scd=11.122899123354536` |
| 41 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=243 error_s=3.16376650388861e-6 limit_error_s=5.436652454449131e-6 scd=5.4997955763168` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.162277660168379e-8 atol=3.162277660168379e-8 count=243 error_s=2.6489721705047486e-6 limit_error_s=6.744885123310951e-6 scd=5.5769226042772155` |
| 43 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-8 atol=1.0e-8 count=244 error_s=7.16582349014061e-12 limit_error_s=1.7696066834105295e-10 scd=11.144733893658332` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-8 atol=1.0e-8 count=244 error_s=7.847944516470307e-12 limit_error_s=1.7627854731472326e-10 scd=11.105244075999662` |
| 45 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-8 atol=1.0e-8 count=243 error_s=4.4176105262749843e-7 limit_error_s=1.236301880425117e-6 scd=6.354812575867413` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-8 atol=1.0e-8 count=243 error_s=4.067362411319664e-7 limit_error_s=1.634800053551544e-6 scd=6.3906871292369045` |
| 47 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=244 error_s=8.022027486731531e-12 limit_error_s=1.7670487295617932e-10 scd=11.095715854282147` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=244 error_s=7.609912699990673e-12 limit_error_s=1.7711698774292017e-10 scd=11.118620325375261` |
| 49 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=243 error_s=2.1630401292327406e-7 limit_error_s=1.0441317321863153e-6 scd=6.664935423352088` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-9 atol=3.1622776601683795e-9 count=243 error_s=2.8208803115603587e-7 limit_error_s=7.078048191999642e-7 scd=6.54961534033581` |
| 51 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-9 atol=1.0e-9 count=244 error_s=7.823075520718703e-12 limit_error_s=1.7558221543367836e-10 scd=11.106622477235364` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-9 atol=1.0e-9 count=244 error_s=9.2228447101661e-12 limit_error_s=1.7418244624423096e-10 scd=11.035135103742766` |
| 53 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-9 atol=1.0e-9 count=243 error_s=4.889897908810781e-8 limit_error_s=1.4841319995184676e-7 scd=7.310700207973101` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-9 atol=1.0e-9 count=243 error_s=5.692912807830908e-8 limit_error_s=1.4987251972797822e-7 scd=7.244665467754917` |
| 55 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=244 error_s=7.904787935331115e-12 limit_error_s=1.7677947994343413e-10 scd=11.102109776554148` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=244 error_s=7.222666909001418e-12 limit_error_s=1.7746160096976382e-10 scd=11.141302413233058` |
| 57 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=243 error_s=1.2891021583527618e-8 limit_error_s=1.9572976128756636e-8 scd=7.889712664453536` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683795e-10 atol=3.1622776601683795e-10 count=243 error_s=2.4100888396105802e-8 limit_error_s=4.1333347411409704e-8 scd=7.6179669483622545` |
| 59 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-10 atol=1.0e-10 count=244 error_s=8.245848448495963e-12 limit_error_s=1.7547918673699314e-10 scd=11.08376465141518` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-10 atol=1.0e-10 count=244 error_s=8.466116696581594e-12 limit_error_s=1.752589184889075e-10 scd=11.072315749524641` |
| 61 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-10 atol=1.0e-10 count=243 error_s=1.4883298149470647e-8 limit_error_s=1.3135288412513546e-8 scd=7.827300818158623` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-10 atol=1.0e-10 count=243 error_s=6.665615615020215e-9 limit_error_s=2.6130528851808776e-9 scd=8.17615973434319` |
| 64 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=244 error_s=7.961631354191923e-12 limit_error_s=1.7684698150333134e-10 scd=11.098997935336037` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=244 error_s=7.545963853772264e-12 limit_error_s=1.7713119859763538e-10 scd=11.122285279461666` |
| 66 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=243 error_s=2.034941104511745e-9 limit_error_s=3.732473885520449e-9 scd=8.69144815565532` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683794e-11 atol=3.1622776601683794e-11 count=243 error_s=7.711022931289335e-10 limit_error_s=2.226236972546758e-9 scd=9.112888005354222` |
| 68 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-11 atol=1.0e-11 count=244 error_s=8.65085780787922e-12 limit_error_s=1.7544365960020514e-10 scd=11.062940826320444` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0e-11 atol=1.0e-11 count=244 error_s=8.316902722071973e-12 limit_error_s=1.7577761468601238e-10 scd=11.080038378174473` |
| 70 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-11 atol=1.0e-11 count=243 error_s=2.381881358815008e-10 limit_error_s=1.1318945780658396e-11 scd=9.623079874463308` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0e-11 atol=1.0e-11 count=243 error_s=2.2539481392414018e-10 limit_error_s=3.700506567838602e-11 scd=9.647056080792307` |
| 72 | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=244 error_s=8.903100479074055e-12 limit_error_s=1.75820247250158e-10 scd=11.050458725212966` | `EVENTS NuriSystem bounce_linear dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=244 error_s=8.395062423005584e-12 limit_error_s=1.7645973571234208e-10 scd=11.075976070238728` |
| 74 | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=243 error_s=1.0963674412778346e-10 limit_error_s=1.9610979506978765e-11 scd=9.960043870143968` | `EVENTS NuriSystem bounce_drag dopri5 rtol=3.1622776601683794e-12 atol=3.1622776601683794e-12 count=243 error_s=1.176445607597998e-10 limit_error_s=2.191313797084149e-11 scd=9.92942814742219` |
| 76 | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=244 error_s=7.251088618431822e-12 limit_error_s=1.765094737038453e-10 scd=11.139596787155027` | `EVENTS NuriSystem bounce_linear dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=244 error_s=8.185452315956354e-12 limit_error_s=1.7544365960020514e-10 scd=11.086957317119923` |
| 78 | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=243 error_s=3.575095774976944e-11 limit_error_s=2.0368062791931152e-10 scd=10.446712319181268` | `EVENTS NuriSystem bounce_drag dopri5 rtol=1.0000000000000002e-12 atol=1.0000000000000002e-12 count=243 error_s=2.376765451117535e-11 limit_error_s=1.9461410261101264e-10 scd=10.624013674103274` |
| 80 | `EVENTS NuriSystem contact dopri5 rtol=1.0e-10 atol=1.0e-13 heights=37 depressions=36 error=2.394755150012486e-9 scd=8.620738884100968` | `EVENTS NuriSystem contact dopri5 rtol=1.0e-10 atol=1.0e-13 heights=37 depressions=37 error=2.511896849488403e-9 scd=8.5999981987795` |
| 82 | `EVENTS NuriSystem contact bdf rtol=1.0e-10 atol=1.0e-13 heights=28 depressions=26 error=1.0748684868476132e-7 scd=6.968644669637077` | `EVENTS NuriSystem contact bdf rtol=1.0e-10 atol=1.0e-13 heights=27 depressions=27 error=1.0980510020458116e-7 scd=6.959377487397178` |
| 84 | `EVENTS NuriSystem contact ndf rtol=1.0e-10 atol=1.0e-13 heights=28 depressions=27 error=9.101279961303871e-8 scd=7.0408975262457965` | `EVENTS NuriSystem contact ndf rtol=1.0e-10 atol=1.0e-13 heights=30 depressions=30 error=9.263564143761334e-8 scd=7.03322188695131` |
| 156 | `BDF Thermal RC maximum error [K]: 7.868382795095386e-6` | `BDF Thermal RC maximum error [K]: 9.780708182915987e-6` |
| 157 | `BDF Integrated cubic loop final error: 2.3079662625491437e-9` | `BDF Integrated cubic loop final error: 5.997325691620148e-8` |

### 예제 CLI 출력 전후 비교

13개 중 9개의 출력은 바이트 단위로 같았다. 변경 허용 대상인 `bouncing_ball.toml`도 여기에 포함되며, 사건 수는 전후 모두 243이었다. 4개 예제에서 달라진 23줄을 아래에 모두 실었다.

| 테스트 9의 예제 | `git diff --no-index --exit-code` 결과 |
|---|---|
| 고정 간격 RK4 `examples/system/thermal_rc.toml` | 출력 없음, 종료 코드 0 |
| 연동 해석 `examples/system/rod_tank.toml` | 출력 없음, 종료 코드 0 |

| 예제 | 줄 | 전 | 후 |
|---|---:|---|---|
| `examples/system/bouncing_ball_contact.toml` | 4 | `v:1 = 4.620821343409161e-11` | `v:1 = 6.658172622748036e-12` |
| `examples/system/bouncing_ball_contact.toml` | 5 | `x:1 = -9.809999914805688e-6` | `x:1 = -9.80999999631335e-6` |
| `examples/system/bouncing_ball_contact.toml` | 6 | `w:1 = 9.809999914780568e-6` | `w:1 = 9.809999996311713e-6` |
| `examples/system/bouncing_ball_contact.toml` | 7 | `speed:1 = 4.620821343409161e-11` | `speed:1 = 6.658172622748036e-12` |
| `examples/system/bouncing_ball_contact.toml` | 8 | `v_speed:1 = 2.1351989887705645e-21` | `v_speed:1 = 4.433126267431146e-23` |
| `examples/system/bouncing_ball_contact.toml` | 9 | `drag:1 = -4.270397977541129e-24` | `drag:1 = -8.866252534862292e-26` |
| `examples/system/bouncing_ball_contact.toml` | 12 | `spring:1 = 9.809999914805688` | `spring:1 = 9.80999999631335` |
| `examples/system/bouncing_ball_contact.toml` | 13 | `damper:1 = -2.3104106717045806e-8` | `damper:1 = -3.3290863113740178e-9` |
| `examples/system/bouncing_ball_contact.toml` | 14 | `force:1 = 9.809999891701581` | `force:1 = 9.809999992984263` |
| `examples/system/bouncing_ball_contact.toml` | 15 | `contact_acceleration:1 = -1.0829841912141092e-7` | `contact_acceleration:1 = -7.015737324422844e-9` |
| `examples/system/bouncing_ball_contact.toml` | 16 | `acceleration:1 = -1.0829841912141092e-7` | `acceleration:1 = -7.015737324422844e-9` |
| `examples/system/bouncing_ball_contact.toml` | 17 | `minus_v:1 = -4.620821343409161e-11` | `minus_v:1 = -6.658172622748036e-12` |
| `examples/system/bouncing_ball_contact.toml` | 18 | `relax:1 = -0.019619999829561138` | `relax:1 = -0.019619999992623427` |
| `examples/system/bouncing_ball_contact.toml` | 19 | `w_rate:1 = -4.620821343409161e-11` | `w_rate:1 = -6.658172622748036e-12` |
| `examples/system/bouncing_ball_contact.toml` | 20 | `y:1 = -2.511960908377353e-17` | `y:1 = -1.6364676540953083e-18` |
| `examples/system/bouncing_ball_contact.toml` | 21 | `guard:1 = 9.809999891701581` | `guard:1 = 9.809999992984263` |
| `examples/system/bouncing_ball_contact.toml` | 23 | `apex:1 = 4.620821343409161e-11` | `apex:1 = 6.658172622748036e-12` |
| `examples/system/thermal_rc_bdf.toml` | 4 | `room:1 = 313.53352870862426` | `room:1 = 313.53353390632844` |
| `examples/system/thermal_rc_bdf.toml` | 5 | `room:2 = 27.06705741724852` | `room:2 = 27.067067812656887` |
| `examples/system/thermal_rc_dopri5.toml` | 4 | `room:1 = 313.53352832368626` | `room:1 = 313.53352868679644` |
| `examples/system/thermal_rc_dopri5.toml` | 5 | `room:2 = 27.06705664737251` | `room:2 = 27.06705737359289` |
| `examples/system/thermal_rc_ndf.toml` | 4 | `room:1 = 313.53352970658227` | `room:1 = 313.53353254168957` |
| `examples/system/thermal_rc_ndf.toml` | 5 | `room:2 = 27.067059413164543` | `room:2 = 27.067065083379134` |

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 첫 걸음 전 BDF·NDF에서 초기 상태를 읽을 저장소가 필요했다. | `work.x`는 0으로 할당되며 첫 걸음을 받아들여야 현재 상태를 담는다. | 첫 걸음 전에는 적분기 생성 시 초기 상태를 복사한 기록의 첫 열에서 반환한다. 비영 초기값으로 검증했다. | 해결 |
| 한 걸음 API가 종료 사건을 남긴 채로 목표 시각 API를 호출할 수 있다. | 사건 시각은 이미 갱신되어 있어 같은 목표 시각에서는 기존 전진 반복문에 진입하지 않는다. | 목표 시각을 검증한 뒤 대기 중인 사건을 적용한다. 끝 시각에서 두 API를 이어 호출하는 테스트와 기존 경로의 비트열 비교를 추가했다. | 해결 |
| Windows에서 소스 이름에 와일드카드를 넘긴 첫 검색이 실패했다. | `rg`가 위치 인자의 와일드카드를 경로 문자로 받았다. | 디렉터리와 `-g` 패턴을 분리하거나 파일명을 직접 전달했다. | 해결 |
| 출력 비교 환경에서 `python` 실행 파일을 찾지 못했다. | 이 셸의 PATH에서 해당 명령을 사용할 수 없었다. | PowerShell에서 줄별 서수 비교와 CLI의 SHA-256 비교를 수행했다. | 해결 |

## 질문

없음

