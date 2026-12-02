# 042 보고서

## 구현한 것

- `packages/NuriNetwork/src/friction_clutches.jl`
  - `clutch_slip_is_rounding(component, point, view)`: |S| ≤ 1e-12 max(|e_1|, |e_2|, 1)인지 판정하는 공유 도우미 (상수 `CLUTCH_ROUNDING_SLIP_RATIO`). `next_mode`, `settled_mode`, `velocity_reset`이 이 도우미를 쓴다.
  - `next_mode(::FrictionClutch, mode, guard, view, point)`: 모드 ±1에서 guard 1 또는 4이고 반올림 미끄럼이면 모드를 그대로 돌려준다. guard 4의 그 밖의 경우도 모드를 그대로 돌려준다 (잠김은 `velocity_reset`이 맡는다). 나머지는 3인자 `next_mode`. docstring에 D1, D2 이유를 적었다.
  - `velocity_reset(component::FrictionClutch, ...)`: 기존 규칙 (모드 ±1, guard 1)에 더해 모드 ±1, guard 4, 반올림 미끄럼이면 `(0, 0.0, nothing)`. docstring 추가.
  - `settled_mode`: 중복된 반올림 식을 도우미 호출로 바꿨다 (계산식은 같다).
- `packages/NuriNetwork/src/cone_clutch.jl`: `next_mode(::ConeClutch{:conserving}, ...)`가 guard 3, 클러치 모드 ±1, 반올림 미끄럼이면 mode를 그대로 돌려준다. docstring에 설명 추가.
- `packages/NuriNetwork/test/friction_clutch_settling.jl` (새 파일), `packages/NuriNetwork/test/runtests.jl`에 `include` 추가: 명세 단위 테스트 1~4 (D1 Disc DOPRI5/BDF, D1 Loaded-Contact와 Cone `:ps`, D2 Fundamental 3방법 × 4 rtol, `next_mode`/`velocity_reset` 직접 검사).
- `packages/NuriNetwork/test/cone_clutch.jl`: 명세의 "기존 테스트 변경" 표대로 `next_mode(linked, (1, 2), 3, ...)` 검사를 포트 위치량 (1.0, 0.5)의 LocalView/NetworkPoint로 바꿨다. 기대값 (−1, 2)는 그대로.

## 테스트 결과

테스트를 실행하지 못했다. 이 세션에는 파일 읽기와 쓰기 도구만 있고 Julia나 셸 명령을 실행할 수 없었다 (사용자 지시). 관측 수렴 차수는 해당 없음 (이 작업은 수렴 차수 검증이 없다). 모든 합격 기준 (새 테스트 통과, 벤치마크 2324줄 불변, 루트 `Pkg.test()` 통과)은 검수 에이전트가 확인해야 한다.

코드를 읽고 확인한 것:

- 새 `next_mode`는 모드 0, 2, 3이나 `nothing` 점에서는 점을 읽지 않는다. 기존 `nothing, nothing` 검사 (cone_clutch.jl의 나머지 줄, friction_clutches.jl 1번)는 그대로 통과해야 한다.
- 새 테스트 파일에서 `== true`, `== false`, `if !(`, 삼항 연산자, 한 줄 `&&`/`||` 사슬을 쓰지 않았다. 파일은 `#`로 시작한다 (`test/cleanup.jl`).

## 명세와 다른 점

없음. 검수 에이전트의 시험 고침 patch는 쓰지 않고 명세 글에 따라 구현했다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트와 벤치마크를 실행하지 못함 | 이 세션에 파일 도구만 있고 Julia 실행 수단이 없음 | 기존 코드와 테스트 패턴을 읽고 따라 썼다. 실행 확인은 검수 에이전트에게 넘긴다 | 결정 대기 |
| D2 모델의 출력 행 번호가 명세와 다르게 읽힘 | `repro.jl` `fundamental_system`은 클러치를 센서보다 먼저 더한다. 출력은 부품 추가 순서이므로 행 1, 2는 클러치 출력 (S, M)이고 센서 ω_H는 행 3, ω_R은 행 5다. `repro.jl`과 명세는 행 1을 "ω_H"라 부른다 | 모델은 `repro.jl`과 같은 순서로 두어 모드 정리 순서를 바꾸지 않았다. 테스트는 행 1 (S), 3 (ω_H), 5 (ω_R)을 모두 DOPRI5 rtol 1e-10 기준 해와 상대 1e-3으로 비교한다 | 받아들임 |
| `cone_settled_clutch_mode`와 `cone_clutch.jl` 연결 모드 분기에 같은 반올림 식이 남음 | 명세가 도우미를 쓸 곳을 `next_mode`, `settled_mode`, `velocity_reset`으로만 정함 | 명세 범위 밖이라 바꾸지 않았다 | 받아들임 |

D2 행 번호: 행 1이 S라면 명세의 "끝 ω_H −41.886"은 S 값이고, 센서 ω_H의 값은 다르다. 이 추정은 코드를 읽고 한 것이며 실행해 확인하지 않았다. 행 3과 5의 검사가 실패하면 검사 대상 행을 명세의 의도에 맞게 정해 주기 바란다.

## 질문

없음
