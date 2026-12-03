# 045 보고서

## 구현한 것

- `packages/NuriNetwork/src/cone_clutch.jl`
  - `cone_link_guards`: 위치 감시 함수에 반올림 띠 ε = 1e-12 gap [m]을 넣었다. l = 0: g1 = x − gap − ε, g2 = −x − ε (back_stop일 때, 아니면 −1). l = −1: g1 = x − ε. l = 1, 2: g1 = gap − ε − x. 수직력 감시 함수 (l = 1, 2의 g2)는 그대로다. 띠의 뜻, ε의 크기 이유, 경계에 붙어 쉰 링의 경우를 함수 앞 주석에 썼다.
  - `cone_next_link_mode`: 044 E 규칙 (l = 0의 감시 2에서 링 속도 ≥ −1e-12면 0에 남음)을 뺐다. l = 0의 감시 2는 −1로 간다.
  - `ConeClutch` docstring: 위치 감시 함수의 띠 설명을 더했다.
- `packages/NuriNetwork/test/cone_band.jl` (새 파일, `runtests.jl`에 `network_robustness.jl` 뒤에 포함): 명세의 단위 테스트 1~5.
  - 1: 재현 모델 DOPRI5, BDF, NDF × rtol 1e-8. cone X(3행) ≈ 0.0005 (1e-7), 센서 속도(1행) ≈ −0.01 (1e-7), 사건 2개.
  - 2: 계단 +0.01 N이면 끝 cone X > 0.003 (DOPRI5).
  - 3: 시작 모드의 위치 감시 함수가 모두 음수인 불변식 6경우 (시작 연결 모드도 함께 검사).
  - 4: 반올림 위치 세 점의 감시 값 < 0.
  - 5: Synchronizer 손 조립 SY3 BDF rtol 1e-6, SY3 DOPRI5 rtol 1e-13, SY2 NDF rtol 1e-10 (`network_robustness.jl`의 `synchronizer_system`을 다시 쓴다. 출력 행 6이 cone X다).
- 기존 테스트 변경 (명세 표대로):
  - `packages/NuriNetwork/test/cone_clutch.jl` 5번 testset: 주석과 `@test guard_values[2] == -1e-12 * 0.003`.
  - `packages/NuriNetwork/test/network_robustness.jl` testset 9: 이름을 "9. E (045에서 띠로 바꿈): 반올림 위치의 뒤 멈춤 감시 값"으로 바꾸고 반올림 위치 점의 `guards!` 감시 2 < 0을 검사한다. v_S = −0.1 점의 `next_mode` → −1 검사는 그대로다.

## 테스트 결과

테스트를 실행하지 못했다. 이 세션에는 파일 읽기·쓰기 도구만 있고 Julia나 셸 명령을 실행할 수 없다. 전체 테스트, 벤치마크 2324줄, 관측 수렴 차수, `expected_benchmark_changes.diff`의 CONE K3, K4 18줄과의 비교, CLI 예제 출력은 모두 확인하지 못했다. 검수 에이전트가 실행해야 한다.

코드로 확인한 것 (실행이 아니라 읽기):

- x₀ = 0의 시작 감시 2는 `-0.0 - 1e-12 * 0.003`이라 `-1e-12 * 0.003`과 비트가 같다 (같은 곱셈, 부호만 반대).
- `test/cleanup.jl`의 금지 표기 (`== true`, `== false`, `if !(`)를 쓰지 않았고 새 파일은 `#`로 시작한다.

## 명세와 다른 점

없음

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 테스트와 벤치마크를 실행하지 못함 | 세션에 Julia와 셸 실행 수단이 없음 | 기존 코드 (`cone_clutch.jl`, `local_view.jl`, 기존 테스트)를 읽고 호출 규칙을 맞춰 썼다. 실행 검증은 검수 에이전트에게 넘긴다 | 결정 대기 중 |
| `test/cone_clutch.jl` 1번 testset의 주석 (102행 부근, "044: ... 링 속도 dir v_S가 음수일 때만 뒤 접촉 (−1)으로 간다")이 E 규칙을 뺀 뒤 사실과 다름 | 명세의 "기존 테스트 변경" 표가 이 주석을 바꾸라고 하지 않았고, AGENTS.md는 그 밖의 기존 테스트를 바꾸지 말라고 한다 | 그대로 둠. 같은 줄의 검사 (v_S = −0.1 → 뒤 접촉)는 E 규칙 없이도 통과한다 | 받아들임 |

## 질문

없음. 다만 단위 테스트 1의 "사건 2개"와 2의 끝 cone X > 0.003은 명세 글대로 검사했고 실행해 보지 못했다. 사건 수가 방법별로 다르면 명세가 틀린 것이므로 검수 에이전트가 알려 주면 된다.
