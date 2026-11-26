# 017a — 기록 시각의 밀집 출력

먼저 `AGENTS.md`, `ROADMAP.md`의 "2단계 작업" 표, `docs/tasks/014-dormand-prince.md`, `docs/tasks/015-state-events.md`, `docs/problems/017-electrical-diode.md`(1.22, 1.23)를 읽는다. 참고 시제품은 `prototypes/017-electrical-diode/dense_output_check.jl`이다. 시제품은 코드 규칙을 따르지 않는다. 동작은 이 명세의 글을 따른다. 이 명세에 쓰지 않은 004~016의 규칙은 그대로 둔다.

## 목표

1. `NuriODE`에 적분기를 **한 걸음씩** 진행하고, 마지막 걸음 안의 상태를 **보간**하는 공통 함수 4개를 더한다. `DormandPrinceIntegrator`, `BDFIntegrator`(BDF, NDF), `EventIntegrator`가 이 함수를 가진다.
2. `NuriSystem.simulate`는 가변 간격 방법(`DormandPrince`, `BDF`, `NDF`)에서 기록 시각에 걸음을 자르지 않는다. 적분기는 자기 간격으로 진행하고, 기록 시각의 상태는 그 시각을 포함한 걸음의 보간식으로 계산한다. 이벤트가 있는 시스템도 같다.
3. 연동 해석 블록(`CoSimulationBlock`)이 있는 시스템과 고정 간격 방법(`Euler`, `Heun`, `RK4`)은 바뀌지 않는다.

작업 번호: 017은 세 작업으로 나눈다 (문제 기록 1.23). 017a(이 작업)는 밀집 출력, 017b는 회로망 핵심과 전기 부품, 017c는 고정 간격 이벤트다. 017b의 시간 측정이 이 작업의 결과를 쓴다.

## 배경

### 문제 (문제 기록 1.22)

015의 `advance_events_to!`, 014의 `advance_dopri5_to!`, 010의 `advance_bdf_to!`는 목표 시각에서 걸음을 자른다. `simulate`는 기록 시각마다 이 함수를 부른다. 그래서 기록 시각이 촘촘하면 걸음 수가 기록 수로 정해진다. BDF는 잘린 뒤마다 차수와 간격을 다시 키우므로 기록 수보다도 많은 걸음을 쓴다.

### 시제품 측정 (`dense_output_check.jl`, 2026-11-26)

"자름"은 기록 시각마다 `advance_events_to!`, "밀집"은 끝 시각까지 걸음을 자유롭게 진행하고 기록 시각을 보간한 것이다. 오차는 자체 기준해와의 상대 오차(성분별 최대 절대 오차 / 기준 최대 크기의 최댓값)다.

| 문제 (기록 수) | 방법, 허용 오차 | 자름: 걸음, 오차, 시간 | 밀집: 걸음, 오차, 시간 |
|---|---|---|---|
| 정류기 (4000) | DOPRI5 1e-6 | 4000, 7.0e-10, 0.053 s | 256, 1.7e-6, 0.0044 s |
| 정류기 (4000) | BDF 1e-6 | 18455, 1.8e-7, 0.048 s | 339, 3.7e-6, 0.0023 s |
| 정류기 (4000) | DOPRI5 1e-10 | 4971, 4.0e-12, 0.074 s | 1432, 7.0e-10, 0.023 s |
| 정류기 (4000) | BDF 1e-10 | 19360, 1.0e-9, 0.059 s | 1276, 1.3e-9, 0.0090 s |
| C21 이상 다이오드 (5000) | DOPRI5 1e-10 | 97322, 5.7e-11, 1.58 s | 93614, 9.2e-11, 1.54 s |
| C21 이상 다이오드 (5000) | BDF 1e-10 | 57625, 1.1e-9, 0.38 s | 30569, 2.6e-9, 0.22 s |
| C21 Shockley 전체 (5000) | BDF 1e-6 | 29368, 8.1e-6, 0.19 s | 4312, 2.5e-5, 0.046 s |

- 밀집 출력의 오차는 허용 오차 수준이다. 자름의 오차가 더 작은 이유는 걸음이 기록 간격으로 강제되어 작았기 때문이다.
- C21의 DOPRI5는 사건(150번) 사이 간격이 정확도로 정해져서 걸음 수가 거의 같다.

### 기존 기준의 사전 확인 (검수 에이전트, 2026-11-26)

이 명세의 3절과 같은 기록 반복문을 `NuriSystem` 안에 임시로 덮어써서 기존 테스트와 벤치마크를 돌렸다. 사건 앞 기록은 `affect!` 안에서 사건 전 모드로 계산해 두 단계 처리를 흉내 냈다.
- `packages/NuriSystem/test/runtests.jl`: 모두 통과 (밀집 경로 25번 사용).
- `benchmarks/run.jl`: 432개 모두 통과 (밀집 경로 97번 사용). 이 작업 전과 다른 줄은 43줄이다: NuriSystem 층 `EVENTS` 41줄, `bench_ode_bdf.jl`의 `BDF Thermal RC maximum error [K]` (7.87e-6 → 9.78e-6)와 `BDF Integrated cubic loop final error` (2.31e-9 → 6.00e-8). 예: `EVENTS NuriSystem bounce_drag dopri5 rtol=0.001`의 scd 3.29 → 1.73 (걸음이 커져 느슨한 허용 오차의 오차가 커짐), `rtol=1e-10`은 판정 기준 안.
- 테스트 7의 우변 호출 수 (n_steps 10 → 10000): DOPRI5 326 → 332 (1.02배), BDF 267 → 267 (1.00배).
- 테스트 8의 사건 시각: t* − 0.5 = 2.2e-16 (DOPRI5), 4.4e-16 (BDF, NDF). 그래서 기록 시각 0.50의 출력은 사건 **전** 값 −1이다. 테스트 8은 0.5가 아니라 기록된 사건 시각으로 판정한다.

## 구현할 것

### 1. `NuriODE`: 한 걸음 진행과 보간 (새 파일 `stepping.jl`)

```julia
advance_step!(integrator) -> integrator
integrator_time(integrator) -> Float64
interpolate_state!(y, integrator, t) -> y
event_pending(integrator::EventIntegrator) -> Bool
```

공통 규칙:
- `advance_step!`는 받아들인 걸음 하나만큼 진행한다. 목표는 문제의 끝 시각 `last(t_span)`이다. 끝 시각 앞에서는 걸음을 자르지 않는다. 이미 끝 시각이면 `ArgumentError("integrator is already at t_end")`.
- `integrator_time`은 현재 시각 [s]이다.
- `interpolate_state!`는 마지막 걸음 `[t_l, t_r]` 안의 시각 t에서 상태를 `y`에 쓴다. `t == t_r`이면 현재 상태를 복사한다. 범위 밖이면 `ArgumentError("interpolation time $t is outside the last step [$t_l, $t_r]")`. 걸음을 하나도 진행하지 않았으면 `t == t0`만 받고 처음 상태를 복사한다.

방법별:
- `DormandPrinceIntegrator`: `advance_dopri5_step!(integrator, t_end)`, 보간은 014의 `dense_output!`.
- `BDFIntegrator`: `advance_bdf_step!(integrator, t_end)`, 보간은 015의 `bdf_interpolate!`.
- `EventIntegrator`: 아래 2절.

docstring에 보간식(014 DOPRI5 밀집 출력식, 015 BDF 라그랑주 보간식)과 범위 규칙을 쓴다.

### 2. `NuriODE`: `EventIntegrator`의 두 단계 사건 처리

기록 시각 t_k가 종료 사건 시각 t* 앞에 있으면, 그 시각의 출력은 **사건 전 모드**로 계산해야 한다 (예: `Switch`는 사건 전 위치). 015는 `advance_event_step!` 안에서 `affect!`까지 한 번에 처리한다. 그러면 호출자가 사건 전에 기록할 기회가 없다. 그래서 종료 사건 처리를 두 단계로 나눈다.

- 새 필드: `step_start_s::Float64` (마지막 걸음의 왼쪽 끝), `pending_terminal::Bool`, `pending_time_s::Float64`, `pending_limit_s::Float64`.
- 내부 함수를 둘로 나눈다:
  - `find_event_step!(integrator, stop_s)`: 015의 `advance_event_step!`에서 `apply_terminal_events!` 호출 **전까지**와 같다 (재시작, 걸음, 감시 함수, 근 찾기, 비종료 사건 관찰). 종료 사건이 있으면 `apply_terminal_events!`를 부르지 않는다. 대신 `pending_terminal = true`, `pending_time_s = t*`, `pending_limit_s = limit_s`로 두고, `time_s = t*`, `state = x(t*⁻)`(보간한 사건 전 상태, 새 배열)로 둔다. 종료 사건이 없으면 015와 같다. 두 경우 모두 `step_start_s`는 이 걸음의 왼쪽 시각이다.
  - `apply_pending_events!(integrator)`: 015의 `apply_terminal_events!(integrator, pending_time_s, pending_limit_s)`를 부르고 `pending_terminal = false`로 둔다. 이 뒤 `step_start_s = time_s = t*`다.
- 015의 `advance_event_step!(integrator, stop_s)`는 `find_event_step!` 다음에 사건이 있으면 바로 `apply_pending_events!`를 부른다. 그래서 `advance_events_to!`와 `solve_events`의 결과는 **비트 단위로 같아야 한다** (사건 기록, 상태, 통계, 재시작 수, 감시 함수 호출 수).
- `advance_step!(integrator::EventIntegrator)`:
  - `pending_terminal`이면 `apply_pending_events!`만 하고 돌아간다 (길이 0인 걸음. 시각은 t*, 상태는 사건 뒤 x⁺). 이 검사는 끝 시각 검사보다 **먼저** 한다. 그래서 t* = t_end인 사건도 처리된다.
  - 아니면 (끝 시각이면 공통 규칙의 `ArgumentError`) `find_event_step!(integrator, t_end)`.
- `event_pending(integrator)`는 `pending_terminal`이다. 이것이 참이면 현재 시각 t*의 상태는 사건 **전** 상태다.
- `interpolate_state!(y, integrator::EventIntegrator, t)`: 범위는 `[step_start_s, time_s]`. `t == time_s`이면 `integrator.state`를 복사한다 (사건 대기 중이면 사건 전 상태). 그 밖에는 지금 풀이기의 보간식을 쓴다. 재시작은 다음 걸음 처음에 하므로(015의 `pending_restart`), 사건 시각 앞의 보간에는 사건 전 걸음의 풀이기가 그대로 남아 있다.
- 재시작한 풀이기의 시작 간격 계산(`first_stop_s`)은 `advance_step!`에서는 문제의 끝 시각, `advance_events_to!`에서는 지금처럼 목표 시각이다.
- 통계(`statistics`)는 `advance_step!`마다 015의 `update_event_statistics!`로 갱신한다.

### 3. `NuriSystem`: 밀집 기록

`simulate`의 두 경로 (이벤트 없음, 이벤트 있음)에서 방법이 `DormandPrince`, `BDF`, `NDF`이고 `CoSimulationBlock`이 없으면 아래 기록 반복문을 쓴다. 나머지 경우(고정 간격, 연동 블록)는 지금 코드를 그대로 쓴다.

```
기록 시각 t_1 = 0, …, t_{N+1} = t_end
t_1에서 출력을 기록한다 (지금과 같다: 이벤트 경로는 시작 모드 정리 뒤).
k = 2
while k <= N + 1
    advance_step!(integrator)
    while k <= N + 1 && t_k <= integrator_time(integrator)
        if t_k == integrator_time(integrator) && 이벤트 경로 && event_pending(integrator)
            break        # 사건 시각과 같은 기록은 사건을 처리한 뒤(다음 advance_step!) 기록한다
        end
        interpolate_state!(x_k, integrator, t_k)
        출력을 계산해 기록한다 (지금 모드 그대로)
        k += 1
    end
end
```

- 적분기는 지금처럼 `first_stop_s = t_2`로 만든다 (시작 간격 상한만 정한다).
- 사건 시각과 기록 시각이 같으면 015와 같이 사건 **뒤** 출력을 기록한다.
- 기록 시각이 사건 시각 앞이면 사건 **전** 모드로 출력을 계산한다 (두 단계 처리 덕분에 그때 모드는 아직 바뀌지 않았다).
- 이벤트 경로의 사건 기록(`SimulationEvent`), 정렬, 오류 메시지는 바뀌지 않는다.
- 상태 벡터 `x_k`는 반복문 밖에서 한 번 할당한다.
- `simulate`의 docstring을 고친다: "기록 격자 사이에서 가변 간격을 쓰는" → 가변 간격 방법은 기록 시각에서 걸음을 자르지 않고 보간으로 기록한다. 연동 블록이 있으면 기록 시각(매크로 경계)에서 걸음을 자른다.
- 이 변경의 이유(문제 기록 1.22의 걸음 수)를 반복문 위 주석에 쓴다.

## 단위 테스트

### `packages/NuriODE/test/` (새 파일 `stepping.jl`)

1. **DOPRI5:** `x' = −x`, `x(0) = 1`, `t ∈ [0, 2]`, `rtol = atol = 1e-8`. `advance_step!`를 끝까지 되풀이한다. 매 걸음의 중점에서 `interpolate_state!`가 `dense_output!`와 `==`, `t_r`에서 현재 상태와 `==`, 모든 보간값이 `exp(−t)`와 `< 1e-7`. 마지막 시각이 2.0과 `==`. 한 번 더 부르면 `ArgumentError`. 마지막 걸음 밖의 보간은 위 메시지의 `ArgumentError`.
2. **BDF, NDF:** 1과 같은 문제, `rtol = atol = 1e-8`. 보간값이 `bdf_interpolate!`와 `==`, `exp(−t)`와 `< 1e-6`.
3. **걸음 수:** 1과 2의 문제에서 `advance_step!`의 걸음 수가 `solve_ode`의 걸음 수와 같다 (끝 시각 앞에서 자르지 않음).
4. **두 단계 사건:** 015 테스트 1의 톱니 (`x' = 1`, 감시 함수 `x − 0.3`, `affect!`: `x ← 0`). DOPRI5, BDF, NDF 각각 `advance_step!`를 되풀이한다. `event_pending`이 참인 때가 3번이고, 그때 시각이 0.3, 0.6, 0.9와 `< 1e-13`, `interpolate_state!`(그 시각)가 0.3과 `< 1e-12`. 바로 다음 `advance_step!` 뒤에는 `event_pending`이 거짓, 시각은 그대로, 상태는 0. 사건 기록과 끝 상태가 `solve_events`와 같다 (`==`).
5. **사건 앞 보간:** 4의 문제에서 `advance_step!`를 부르기 직전의 시각을 t_a로 둔다. 그 호출 뒤 사건이 대기 중이면 중점 `t_m = (t_a + t*) / 2`에서 보간한다. 톱니의 해는 `x = t − t_r`이다 (t_r은 직전 재설정 시각, 처음에는 0). 보간값이 `t_m − t_r`과 `< 1e-12`.
6. **기존 결과 불변:** 015의 NuriODE 테스트가 바뀌지 않고 통과한다.

### `packages/NuriSystem/test/` (새 파일 `dense_recording.jl`)

7. **걸음이 기록 수와 무관함:** 테스트 안에서 우변 호출을 세는 블록을 정의한다 (`derivatives!`가 닫힌 `Ref{Int}`를 늘린다. 식은 `dx/dt = −x`). `Integrator` 없이 이 블록 하나로 시스템을 만든다. DOPRI5(`1e-8`)와 BDF(`1e-8`)에서 `t_end = 10`, `n_steps = 10`과 `n_steps = 10000`의 호출 수를 비교한다: 10000의 호출 수 ≤ 1.2 × 10의 호출 수. 기록값이 `exp(−t)`와 `< 1e-6`.
8. **사건 전 모드:** 015 테스트 14의 `Switch` 시스템 (램프 `t`가 제어 입력, `threshold = 0.5`, `u₁ = 1`, `u₃ = −1`). DOPRI5, BDF, NDF 각각 `1e-10`, `t_end = 1`, `n_steps = 100`과 `n_steps = 7`.
   - 사건 시각 t*는 `event_times(result, "switch")[1]`로 읽는다 (0.5와 `< 1e-12`). 사건 시각은 근 구간의 오른쪽 끝이라 0.5와 몇 eps 다를 수 있으므로 0.5로 판정하지 않는다.
   - 기록 시각 `t_k < t*`의 `Switch` 출력은 모두 −1, `t_k ≥ t*`의 출력은 모두 1.
   - 사건이 1개, 끝 적분값이 0과 `< 1e-10`.
9. **바뀌지 않는 경로:** `rk4` 시스템과 연동 블록 시스템(`examples/system/rod_tank.toml`)은 지금 코드 경로를 그대로 쓴다. 기존 테스트가 바뀌지 않고 통과해야 한다. 보고서에 두 예제의 CLI 출력 전후 `diff` 결과(빈 결과여야 함)를 적는다.

## 벤치마크

새 벤치마크 파일은 없다. 기존 벤치마크의 판정 기준을 모두 통과해야 한다.

- `benchmarks/run.jl` 출력에서 바뀌어도 되는 줄은 NuriSystem의 가변 간격 경로를 쓰는 줄뿐이다: `EVENTS NuriSystem`으로 시작하는 줄, `BDF Thermal RC maximum error [K]`, `BDF Integrated cubic loop final error`. `Test Summary` 줄부터 끝까지는 비교하지 않는다. 그 밖의 줄(`System speed`, `EVENTS NuriODE` 줄 포함)은 문자 단위로 같아야 한다 (사전 확인에서 같았다). 바뀐 줄은 모두 보고서에 전후로 적는다.
- `examples/`의 CLI 출력: `thermal_rc_dopri5.toml`, `thermal_rc_bdf.toml`, `thermal_rc_ndf.toml`, `bouncing_ball.toml`, `bouncing_ball_contact.toml`은 바뀌어도 된다 (보고서에 전후를 적는다). 나머지 예제는 문자 단위로 같아야 한다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 패키지마다 단독 `Pkg.test()`와 루트 `Pkg.test()`가 통과한다. 기존 `@test`를 삭제하거나 약하게 만들지 않는다.
2. `benchmarks/run.jl`이 통과한다. 출력은 위 "벤치마크"의 규칙을 따른다.
3. 단위 테스트 1~9를 만족한다.
4. **속도 (검수 에이전트가 같은 컴퓨터에서 판정):** 016의 세 속도 판정이 계속 합격한다.
   - `alternating_timing.jl events_system 10`: 모든 쌍, 맞춘 점 5개 이상, 모든 점의 10회차 중앙값 ≤ 1.0.
   - `system_work_precision.jl`: Simscape 대비 시간 비 최댓값이 모든 건물·격자 크기에서 1.0 미만 (013).
   - `block_speed.jl measure … 3` 뒤 `judge`가 "합격"이다 (016).
   검수 에이전트가 이 작업 전후의 값을 검수 기록에 적는다.
5. `test/cleanup.jl`의 규칙 검사를 새 파일도 통과한다. 새 코드는 `AGENTS.md`의 코드 규칙을 모두 따른다.
6. `docs/reports/017a-dense-output.md`가 있다. 보고서는 바뀐 벤치마크 줄과 예제 출력의 전후 표, 테스트 7의 호출 수를 포함한다.

## 범위 밖

- 회로망 핵심과 전기 부품 (017b), 고정 간격 이벤트 (017c).
- 연동 해석 블록이 있는 시스템의 밀집 기록 (매크로 경계에서 입력을 바꾸므로 걸음을 잘라야 한다).
- `solve_ode`, `solve_events`, `advance_*_to!`의 동작 변경 (그대로 둔다).
- 보간의 정확도 개선 (DOPRI5 4차 보간, BDF q차 보간을 그대로 쓴다). BDF 재시작 직후 첫 걸음은 1차라 보간이 직선이다 (015의 한계와 같다).
