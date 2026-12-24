# 193. 시작 걸음의 시험점에서 모의가 멈추는 오류: 결과

요청: 접합 용량이 pF인 회로를 0 상태에서 시작하면 `network Newton iteration did not converge at t = 1.0e-6` 오류로 모의 전체가 멈춘다.

## 원인

BDF·NDF와 DOPRI5는 첫 걸음의 크기를 고르려고 Euler 시험점 x + h₀ f에서 우변을 한 번 더 구한다. 상태가 모두 0이면 h₀ = 1e-6 s다. 5 pF에 0.1 A가 흐르면 전압 기울기가 1e10 V/s 정도다. 시험점의 접합 전압은 수천 V가 되고 회로망 Newton이 실패한다. 이 `ConvergenceError`를 아무도 잡지 않았다.

같은 종류의 실패를 처리하지 않는 곳이 두 군데 더 있었다.

- BDF·NDF의 걸음 안 Newton. DOPRI5는 전부터 이 실패를 걸음 거부로 처리했다.
- 사건이 있는 시스템의 시작 모드 탐침 (`start_event_modes!`). 탐침 간격이 1e-9 × (모의 길이)라서 긴 모의에서 시험점이 멀어진다.

## 한 일

- `NuriODE.evaluate_trial_slope!`: 시험점의 우변이 `ConvergenceError`를 내거나 유한하지 않으면 h₀를 1/10로 줄여 다시 구한다. 최대 20번 줄인다. 그래도 실패하면 우변의 오류를 그대로 던진다. BDF, NDF, DOPRI5가 함께 쓴다.
- BDF·NDF의 `simplified_newton!`: 시험 상태에서 우변이 `ConvergenceError`를 내면 수렴하지 않은 것으로 보고 걸음을 줄인다.
- `NuriSystem.probe_start_state!`: 시작 모드 탐침도 실패하면 간격을 1/10로 줄인다.

실패가 없으면 걸음 선택과 결과는 전과 같다.

## 시험

- `packages/NuriODE/test/stiff_start.jl`: 범위를 벗어나면 실패하거나 NaN을 주는 우변 (시간 상수 1 ps), 언제나 실패하는 우변, 걸음 안에서 실패하는 우변.
- `packages/NuriNetwork/test/lib_electrical/capacitive_start.jl`: NPN과 PNP를 서로 물린 사이리스터 등가 회로에 t = 0부터 12 V를 건다. BDF와 NDF, 사건 있음과 없음, 모의 길이 1 ms와 100 s.
- 위 회로망 시험은 고치기 전 코드에서 실패한다.
- NuriODE 시험 전체, NuriSystem 시험 (속도 예제 반복 제외), 전기 반도체·스위치 시험 12개 파일, 정리 규칙 시험: 통과.

## 남은 한계

- 고정 간격 적분법 (Euler, Heun, RK4)은 걸음을 줄이지 않으므로 이런 회로에서는 여전히 멈춘다. BDF나 NDF를 쓴다.
- 처음 상태 자체에서 대수 풀이가 실패하면 줄일 간격이 없으므로 오류로 끝난다.
