# 042 — 마찰 클러치 모드 정리의 두 결함 고침 (문턱 감시 함수 반복, 반올림 미끄럼 방향 뒤집기)

먼저 `AGENTS.md`, `docs/tasks/032-driveline-clutches.md`(마찰 클러치 핵심 `FrictionClutch`: 모드, 감시 함수, 되맞춤, `settled_mode`), `docs/tasks/035-clutch-threshold-guard.md`(문턱 감시 함수 4), `docs/tasks/034-cone-clutch.md`(`ConeClutch{:conserving}`의 묶인 모드), `docs/problems/041-friction-dog-clutch.md`(0.3, 0.6: 결함을 찾은 경위)를 읽는다. 참고: `prototypes/042-event-robustness/notes.md`(재현과 시험 고침 결과), `prototypes/042-event-robustness/repro.jl`(재현 모델), `prototypes/042-event-robustness/experiment_d1_d2.patch`(검수 에이전트의 시험 고침. 동작은 이 명세의 글을 따른다).

## 목표

1. D1: 문턱 입력이 있는 마찰 클러치 (`DiscFrictionClutch`, `LoadedContactRotationalFriction`, `LoadedContactTranslationalFriction`, `ConeClutch{:ps}`)가 잠긴 채 입력 계단으로 정지 한계를 넘을 때 모드 정리가 끝없이 되풀이되는 결함을 고친다.
2. D2: 미끄럼 모드에서 반올림 수준의 미끄럼으로 방향이 뒤집히는 결함을 고친다 (`FrictionClutch` 전부와 `ConeClutch{:conserving}`).
3. 기존 결과는 바뀌지 않는다 (검수 에이전트가 시험 고침으로 확인: 벤치마크 2324줄이 문자까지 같다).

## 배경

### D1 (041 문제 0.3)

- 재현 (`repro.jl` `disc_system`): 관성 0.05 (a), 0.1 (b), 토크 원천 (a, 입력 1 = `Step(0.5, 0, 1e5)`), `DiscFrictionClutch()` (a − b, 입력 2 = 압력 `Constant(2e5)`). DOPRI5와 BDF rtol 1e-8에서 0.5 s에 "network modes did not settle".
- 원인: 잠김 (모드 0)에서 토크 계단으로 감시 2 (tM − τ)가 양수 → 미끄럼 −1. 그 순간 미끄럼 S = 0이고 문턱 여유 m = P − p_min > 0이라 감시 4가 양수다. 모드 정리는 양수 감시 함수마다 `next_mode`를 부르고, 지금 `next_mode(::FrictionClutch, ±1, 4)`는 |S| ≈ 0이면 0 (잠김)을 돌려준다. 잠김에서 다시 감시 2 → −1. 끝없이 되풀이.
- 035의 감시 4 잠김 규칙의 뜻은 "마찰이 생기는 순간 (m이 0을 올라 지나는 사건)에 반올림으로 들어간 미끄럼을 잠근다"이다. 이 규칙은 사건에서만 필요하다.

### D2 (041 문제 0.6)

- 재현 (`repro.jl` `fundamental_system`): 관성 0.05 (a, 1 rad/s), 0.1 (b, 1 rad/s), 감쇠 0.05 (a − 기준), 0.3 (b − 기준), 토크 원천 (a, 입력 1 = `Step(0.505, 0, 12)`), `FundamentalFrictionClutch(; initial_state=:locked)` (a − b, 입력 tK 5, tP 6, tM −6 상수). 1 s 끝 ω_H: DOPRI5 모든 rtol −41.886, BDF rtol 1e-4 −145.76, NDF rtol 1e-10 −145.76.
- 원인: 잠긴 동안 BDF/NDF가 쌓은 미끄럼 S ≈ 1e-15. 계단에서 감시 2로 −1이 된 뒤, 모드 정리가 감시 1 (모드 −1에서 +S, 반올림 양수)로 032 3인자 `next_mode`를 불러 +1로 뒤집는다. 거꾸로 미끄러진다 (에너지가 생김).
- 미끄럼이 실제로 0을 지나는 사건에서는 `velocity_reset` (감시 1 → 잠김)이 `next_mode`보다 먼저 받는다. 그러므로 `next_mode`가 반올림 미끄럼에서 모드를 바꾸지 않아도 사건 동작은 같다.

## 구현할 것

1. `packages/NuriNetwork/src/friction_clutches.jl`:
   - 반올림 미끄럼 판정 도우미 하나 (예: `clutch_slip_is_rounding(component, point, view)`): |S| ≤ 1e-12 max(|e_1|, |e_2|, 1) (e_1, e_2는 포트 1, 2의 위치량). `next_mode`, `settled_mode`, 새 `velocity_reset` 분기가 이 도우미를 쓴다 (지금 같은 식이 `next_mode`와 `settled_mode`에 따로 있다).
   - `next_mode(component::FrictionClutch, mode, guard, view, point)`:
     - mode = ±1이고 guard = 1 또는 4이고 반올림 미끄럼이면 mode를 그대로 돌려준다.
     - guard = 4 (그 밖): mode를 그대로 돌려준다 (잠김은 아래 `velocity_reset`이 맡는다).
     - 그 밖: 3인자 `next_mode(component, mode, guard)` (지금과 같다).
     - docstring을 새 규칙으로 고친다 (D1, D2 이유 포함).
   - `velocity_reset(component::FrictionClutch, mode, guard, view, point)`: 지금 규칙 (mode ±1, guard 1 → `(0, 0.0, nothing)`)에 더해, mode ±1이고 guard 4이고 반올림 미끄럼이면 `(0, 0.0, nothing)`. 되맞춤 뒤 `mode_after_reset`이 잠긴 점의 토크로 잠김과 미끄럼을 정한다 (`resolves_after_reset` true). 인자 이름 `component`를 쓴다 (지금은 `::FrictionClutch`).
2. `packages/NuriNetwork/src/cone_clutch.jl` `next_mode(component::ConeClutch{:conserving}, ...)`: guard = 3 (클러치 미끄럼 감시)이고 클러치 모드 ±1이고 반올림 미끄럼이면 mode를 그대로 돌려준다. 그 밖은 지금과 같다. docstring에 한 줄 더한다.
3. 단위 테스트 (`packages/NuriNetwork/test/friction_clutch_settling.jl`, `runtests.jl`에 더한다):
   1. D1 재현 모델 (위 배경): DOPRI5와 BDF rtol 1e-8 (atol 1e-11)이 오류 없이 1 s까지 돈다. 두 방법의 끝 ω_H, ω_R 상대 차이 ≤ 1e-6. 0.5 s 뒤 미끄러진다 (끝 |ω_H − ω_R| > 1).
   2. 같은 D1 모델을 `LoadedContactRotationalFriction()` (입력 수직력 `Constant(1e4)`, 입력 순서는 기존 테스트와 같게)과 `ConeClutch()` (`:ps`, 수직력 `Constant(1e4)`)로 바꿔도 오류 없이 돈다 (DOPRI5 rtol 1e-8).
   3. D2 재현 모델: DOPRI5, BDF, NDF × rtol 1e-4, 1e-6, 1e-8, 1e-10 (atol 1e-3 rtol). 끝 ω_H가 DOPRI5 rtol 1e-10 결과와 상대 1e-3 안 (고치기 전 BDF 1e-4, NDF 1e-10이 −145.76).
   4. `next_mode` 직접 검사 (LocalView와 NetworkPoint로 점을 만든다. 포트 위치량 (ω_1, ω_2)):
      - `FundamentalFrictionClutch()`: mode −1, guard 1, (1.0, 1.0 + 1e-15) → −1. (1.0, 1.1) → 1. mode 1, guard 1, (1.0, 1.0 − 1e-15) → 1.
      - `DiscFrictionClutch()`: mode −1, guard 4, (1.0, 1.0) → −1. mode 1, guard 4, (1.0, 1.5) → 1.
      - `velocity_reset(DiscFrictionClutch(), −1, 4, view, (1.0, 1.0)) == (0, 0.0, nothing)`, (1.0, 1.5)이면 `nothing`.
      - `ConeClutch(; shift_linkage=:conserving)`: 묶인 모드 (1, 2) guard 3, (1.0, 1.0 + 1e-15) → 그대로. (1.0, 0.5) → (−1, 2).
4. 기존 테스트 변경 (아래 표).

## 기존 테스트 변경

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/cone_clutch.jl` 109~110행 | `next_mode(linked, cone_clutch_mode(1, 2), 3, nothing, nothing) == cone_clutch_mode(-1, 2)` | 같은 검사를 미끄럼이 반올림이 아닌 점 (예: 포트 위치량 (1.0, 0.5))으로 한다. 기대값은 그대로 (−1, 2) | 새 규칙이 점의 미끄럼을 본다 (`nothing` 점에서는 계산할 수 없다) |

그 밖의 기존 테스트와 기준값, 허용 오차는 바꾸지 않는다. 검수 에이전트의 시험 고침으로 `Pkg.test()`는 이 한 검사만 실패했다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 새 단위 테스트 통과.
2. 기존 벤치마크 2324줄 문자까지 불변 (실행 시간 값 제외). 기존 CLI 예제 출력 불변.
3. 루트 `Pkg.test()` 통과.

## 범위 밖

- D3 (사건 재시작의 왼쪽 감시 값을 t + δ에서 읽어 δ 안의 교차를 잃음): 일반 고침을 시도했으나 시작 탐침 시험과 c21_cutoff 벤치마크 (사건 149 → 157~160)를 깨서 버렸다 (`notes.md`). 부품이 사건 뒤 자기 구간을 맞추는 방법 (041)을 쓴다.
- D4 (입력에만 기대는 감시 함수의 큰 걸음 건너뜀): 사용자 결정 대기 (기본 최대 걸음).
- Synchronizer: 다음 작업.

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 감시 4 잠김을 `velocity_reset`으로 옮긴다 | 모드 정리 (`resets_while_settling` false)는 `velocity_reset`을 부르지 않으므로 반복이 끊긴다. 사건에서는 되맞춤 뒤 `mode_after_reset`이 잠김과 미끄럼을 바르게 정한다 | 032 감시 1 잠김과 같은 경로 |
| 반올림 미끄럼에서 미끄럼 방향을 바꾸지 않는다 | 실제 0 지남은 사건에서 `velocity_reset`이 먼저 잠근다. 모드 정리의 반올림 값은 방향 정보가 없다 | 032 `settled_mode`의 1e-12 기준, 041 `FrictionDogClutch` |
| 041 `FrictionDogClutch`는 바꾸지 않는다 | 이미 같은 규칙을 자기 `next_mode`에 가진다 | 041 |
