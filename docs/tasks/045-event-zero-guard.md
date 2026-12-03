# 045 — cone 위치 경계의 반올림 띠 (경계에 붙어 쉰 링이 사건 순간 떠나거나 닿는 경우)

먼저 `AGENTS.md`, `docs/tasks/034-cone-clutch.md`(`ConeClutch{:conserving}`의 연결 모드와 감시 함수), `docs/tasks/044-network-robustness.md`(E: 뒤 멈춤 반올림 진입), `docs/problems/044-network-robustness.md`(2.2)를 읽는다. 참고: `prototypes/045-event-zero-guard/notes.md`(결함 경위와 버린 설계 둘), `prototypes/045-event-zero-guard/experiment_band.patch`(검수 에이전트의 시험 고침. 동작은 이 명세의 글을 따른다), `prototypes/045-event-zero-guard/repro.jl`(재현 모델), `prototypes/045-event-zero-guard/expected_benchmark_changes.diff`(바뀌는 기존 벤치마크 줄).

## 목표

`ConeClutch{:conserving}`의 링이 위치 경계 (간격 경계 x = gap, 뒤 멈춤 x = 0)에 붙어 쉬면 위치가 경계 ± 반올림 (0, ±4e-19, 1e-16 m)이다. 그때 사건이 오면 두 가지가 틀린다.

1. 링이 경계를 떠나는데 감시 값이 0 (또는 반올림 음수)이라 떠남을 놓치고, 옛 접촉 식 k (x − gap)이 경계 밖으로 이어져 링을 붙든다.
2. 링이 빈 구간인데 감시 값 x − gap이 반올림 양수라 모드 정리가 링 접촉으로 보낸다. 곧 링이 물러나면 1과 같이 붙든다. 반대로 접촉을 거절하면 감시 값이 양수로 남아, 나중에 링이 실제로 밀고 들어와도 교차가 없다.

위치 감시 함수에 반올림 띠 ε = 1e-12 gap [m]을 둔다. 닿음은 띠 밖 (x > gap + ε, x < −ε)에서, 떠남은 반대쪽 띠 밖 (x < gap − ε, x > ε)에서 판정한다. 경계에 붙어 쉰 링의 반올림 위치는 띠 안이라 모든 연결 감시 값이 음수로 남고, 링이 실제로 움직이면 띠를 지날 때 보통의 교차로 잡힌다.

## 배경

- 재현 (`repro.jl`): 질량 0.5 kg (s), `ConeClutch(; shift_linkage=:conserving, initial_position_m=0.003, linkage_viscous_N_s_m=0.0)` (B = b, F = f, S = s, 관성 1 kg·m² 둘), 힘 원천 (s) 입력 `Step(0.5, 0.0, -0.01; zero_crossing=true)`. 링은 간격 경계에 서 있다 (연결 모드 1, 감시 1 = gap − x = 0). 맞는 해: 0.5 s부터 자유 운동, x(1) = 0.003 − ½ (0.01/0.5) 0.5² = 0.0005, v(1) = −0.01. 지금: 링이 x = gap − 1e-8에 붙든다 (DOPRI5, BDF, NDF rtol 1e-8).
- Synchronizer 손 조립 (`prototypes/046-synchronizer/sy_nuri.jl`): SY3 (dog dynamicmodal) BDF rtol 1e-6에서 X2 Simscape 차이 0.857 (경우 1). SY3 DOPRI5 rtol 1e-13에서 0.857 (경우 2, 빈 구간의 x = gap + 1.07e-16이 링 접촉으로 감). SY2 (dog backlash) NDF rtol 1e-10과 DOPRI5 rtol 1e-13에서 0.537 (경우 2의 거절 쪽: x = gap + 2.3e-16에서 감시 값이 양수로 남아 1.135 s에 링을 3.05 mm까지 뚫음).
- 띠를 두면 (`experiment_band.patch`) 9개 손 조립 모델 모두 DOPRI5 rtol 1e-12와 1e-13의 차이 ≤ 3.1e-8 (DS2 backlash), 나머지 ≤ 2e-11. Simscape 차이 ≤ 8.5e-8 (DS2 1.0e-5). 재현 모델 맞음.
- 버린 설계 (`notes.md`): (a) 사건 뒤 정확히 0인 감시 함수의 방향을 시험점 (t + δ)으로 정하기: 경우 1은 고치지만 경우 2를 못 고치고, 띠가 있으면 결과가 같아 쓰이지 않는 코드가 된다 (구현 에이전트의 구현과 보고서는 `rejected_probe_implementation.patch`, `rejected_probe_report.md`로 보관). (b) 반올림 수준이면 링 접촉 진입을 거절: SY3는 고치지만 SY2를 깬다 (경우 2의 거절 쪽).
- 044 E (뒤 멈춤 진입은 링 속도 < −1e-12 m/s일 때만)는 (b)와 같은 거절 모양이다. 띠가 있으면 E가 고친 경우 (시작 시험점의 위치 −6e-57)는 `next_mode`까지 오지 않는다 (감시 값 −(−6e-57) − ε < 0). E를 빼도 044 R4 (Synchronizer 손 조립 SY1~SY3)가 통과한다.

## 구현할 것

1. `packages/NuriNetwork/src/cone_clutch.jl` `cone_link_guards`: ε = 1e-12 gap (`ring_hub_gap_m`)으로

       l = 0:  g1 = x − gap − ε,   g2 = −x − ε (back_stop일 때, 아니면 −1)
       l = −1: g1 = x − ε,          g2 = −1
       l = 1:  g1 = gap − ε − x,    g2 = N − N_min
       l = 2:  g1 = gap − ε − x,    g2 = N_min − N

   x는 dir · 위치다. 수직력 감시 함수는 바꾸지 않는다. 주석 (또는 docstring)에 띠의 뜻, ε의 크기 이유 (아래 결정 이유), 경계에 붙어 쉰 링의 경우를 쓴다.
2. 같은 파일 `cone_next_link_mode`에서 044 E 규칙 (l = 0의 감시 2에서 링 속도 ≥ −1e-12면 0에 남음)을 뺀다. l = 0의 감시 2는 지금처럼 −1로 간다.
3. `ConeClutch` docstring의 감시 함수 설명 (있으면)을 띠에 맞게 고친다.

## 단위 테스트 (`packages/NuriNetwork/test/cone_band.jl`, `runtests.jl`에 더한다)

1. 재현 모델 (`repro.jl`의 `zero_guard_system`), DOPRI5, BDF, NDF × rtol 1e-8 (atol 1e-11), t_end 1, `n_steps` 10: cone X (출력 3행) 끝 값이 0.0005와 1e-7 안, 센서 속도 (출력 1행) 끝 값이 −0.01과 1e-7 안. 사건 2개 (계단, 링이 띠를 지나 떠남).
2. 같은 모델에서 0.5 s 계단을 +0.01 N (미는 쪽)으로 바꾸면 끝 cone X > 0.003.
3. 불변식: `initial_mode`의 모드에서 위치 감시 함수가 모두 음수다 (l = 0: 감시 1, 2. l = −1: 감시 1. l = 1, 2: 감시 1. 수직력 감시 함수는 시작 모드 정리가 맡으므로 보지 않는다. 예: x₀ 0.0035이고 잠김이면 처음 l = 1이고 감시 2 = N − N_min = 499 > 0). 경우: (x₀ 0, back_stop), (x₀ 0.003), (x₀ 0.0035, `initial_state=:locked`), (x₀ −0.001, back_stop false), (x₀ −0.001, back_stop, 뒤 접촉), (direction `:negative`, x₀ −0.003). v_S = 0, 회전 속도 0인 점 (`LocalView([1, 2, 3], 4:4, 1:1, 1:0, 1:1, 1:5)`, `NetworkPoint(zeros(4), [x₀], Float64[], 0.0)`. 회로망 해의 S 속도는 점의 z[3]).
4. 반올림 위치: 연결 모드 0에서 x = 0.003 + 1e-16 → 감시 1 < 0. 연결 모드 1에서 x = 0.003 − 4e-19 → 감시 1 < 0. 연결 모드 0에서 x = −1e-60 → 감시 2 < 0.
5. Synchronizer 손 조립 (044 테스트 `network_robustness.jl`의 R4 도우미를 다시 쓰거나 같은 모델을 옮긴다. 하중은 R4와 같다), t_end 3, `n_steps` 3000:
   - SY3 (dynamicmodal) BDF rtol 1e-6 (atol 1e-9): 2.004 s 기록 (2005번째)의 X2 (cone X)가 Simscape −3.68768e-6과 1e-6 안 (고치기 전 0.00299488).
   - SY3 DOPRI5 rtol 1e-13 (atol 1e-16): 같은 기록의 X2가 −3.68768e-6과 1e-7 안 (고치기 전 0.0029947).
   - SY2 (backlash) NDF rtol 1e-10 (atol 1e-13): 1.135 s 기록 (1136번째)의 X2가 Simscape 0.0030015259와 1e-7 안 (고치기 전 0.0030509). 끝 ω_H가 Simscape 0.0144185845와 상대 1e-5 안.

## 기존 테스트 변경

| 파일 | 지금 | 바꿀 것 | 이유 |
|---|---|---|---|
| `packages/NuriNetwork/test/cone_clutch.jl` 204, 211행 | 주석 "x₀ = 0에서 시작 감시 함수 −s가 정확히 0이다. 모드 정착의 시험점이 뒤 접촉으로 보내야 한다", `@test guard_values[2] == 0.0` | 주석: "x₀ = 0에서 시작 감시 함수 −s − ε는 띠 폭만큼 음수다. 밀면 띠를 지날 때 뒤 접촉으로 간다". `@test guard_values[2] == -1e-12 * 0.003` | 띠 (구현 1). 같은 testset의 뒤 접촉 끝 위치 (−5e-6)와 사건 수 검사는 그대로 통과한다 (검수 확인) |
| `packages/NuriNetwork/test/network_robustness.jl` testset "9. E: cone 뒤 멈춤 반올림 진입" | `next_mode` (위치 −1e-60, v_S 0) → 연결 0 | testset 이름을 "9. E (045에서 띠로 바꿈): 반올림 위치의 뒤 멈춤 감시 값"으로 바꾸고, 같은 점에서 `guards!`의 감시 2가 음수인지 검사한다. v_S = −0.1인 점의 `next_mode` → −1 검사는 그대로 둔다 | E 규칙을 뺐다 (구현 2). 반올림 위치는 띠로 감시 값이 음수라 `next_mode`까지 오지 않는다 |

그 밖의 기존 테스트와 기준값, 허용 오차는 바꾸지 않는다. 검수 에이전트의 시험 고침으로 `Pkg.test()`는 이 두 검사만 실패했다.

## 허용 의존성

새 의존성 없음.

## 합격 기준

1. 새 단위 테스트 통과, 루트 `Pkg.test()` 통과.
2. 벤치마크 2324줄 통과. 기존 줄 중 바뀌는 줄은 `expected_benchmark_changes.diff`의 CONE K3, K4 18줄이고 (사건 수 같음, 한계 안), 그 값과 같아야 한다 (실행 시간 값 제외). 다른 줄이 바뀌면 보고서에 적는다.
3. 기존 CLI 예제 출력 불변.

## 범위 밖

- 다른 부품의 위치 경계 (hard stop, dog clutch 연결, detent 매듭): 결함이 나오면 그 작업에서 한다. Synchronizer의 detent 중심 매듭은 046에서 표로 피한다.
- 사건 뒤 시험점 (버린 설계 a).

## 결정 이유

| 결정 | 이유 | 과거 사례 |
|---|---|---|
| 위치 감시 함수에 반올림 띠 | 경계에 붙어 쉰 링에서 감시 값이 0 또는 반올림 양·음수라 떠남과 닿음을 모두 틀릴 수 있다. 띠 안이면 모든 연결 감시 값이 음수이고, 실제 움직임은 띠를 지날 때 보통의 교차로 잡힌다 | 041 반올림 미끄럼 규칙, 044 E |
| ε = 1e-12 gap (3e-15 m) | 관찰한 가장 큰 잔차가 2.3e-16 m (8e-14 gap)이다. 띠 때문에 생기는 힘 오차 k ε = 3e-9 N은 N_min 1 N보다 아주 작다. 띠를 넘는 움직임은 실제 교차다 | — |
| 시험점 설계 (a)를 버림 | 띠가 있으면 결과가 같아 쓰이지 않는 코드가 된다. 경우 2도 못 고친다 | — |
| 거절 규칙 (b)와 044 E를 뺌 | 전환을 거절하면 감시 값이 양수로 남아 나중의 실제 교차를 놓친다 (SY2 0.537) | — |
| CONE K3, K4 18줄이 바뀜 | 닿음과 떠남 사건이 ε/v (약 1e-14 s)만큼 옮겨진다. 사건 수는 같고 모두 한계 안 | — |
