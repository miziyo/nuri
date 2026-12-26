# 251b 보고서: 강성 회로의 기록 출력 (2026-12-26)

명세 파일은 없다. `docs/accuracy.md`의 "느리거나 덜 정확한 것"에 모은 문제의 원인을 찾아 고치는 작업이다 (사용자 지시, 2026-12-24).

## 원인

Simscape 예제 `OpAmpCircuitDifferentiator` (미분 회로)의 출력이 기본 허용 오차 1e-8에서 7배 틀렸다. 오류도 내지 않았다.

- BDF와 NDF는 걸음 사이의 기록 시각에서 상태를 다항식으로 채운다. 채운 상태에는 허용 오차 크기의 오차가 있다.
- 이 회로의 출력은 커패시터의 전류로 정해진다. 전류는 (입력 − 커패시터 전압) / 직렬 저항이다. 직렬 저항이 1e-6 Ω이라 전압의 오차가 출력에서 1e10배로 커진다.
- 풀이 자체 (걸음 끝의 상태)는 허용 오차 안에서 맞았다. 틀린 것은 기록한 출력이다.

## 구현한 것

- `NuriODE`의 `bdf_record.jl` (새 파일): 기록 상태를 방정식 dx/dt = f(x,t)에 한 번 맞춘다 (`settle_record_state!`).
  - 식: r = h f(y,t) − h dy/dt, δ = M⁻¹ r − a₀ M⁻¹ (M⁻¹ r), y ← y + δ. M = a₀ I − h J는 그 걸음에서 이미 분해한 행렬이다.
  - 빠르게 사라지는 성분에서는 상태의 오차를 지운다. 느린 성분은 거의 바꾸지 않는다.
  - 강성 걸음에서만 한다. 허용 오차 크기의 상태 오차가 기울기에서 10배보다 크게 불어나는 걸음이다 (`slope_error_growth`). 다른 걸음의 기록은 전과 같다.
  - δ가 허용 오차보다 크거나 우변을 풀지 못하면 전처럼 채운 값을 쓴다.
- 사건 시각과 사건 뒤의 상태는 바꾸지 않는다. 적분 걸음도 바뀌지 않는다.
- `NuriSystem`의 `simulate.jl`: 지연 블록의 기록에 넣는 걸음 끝 상태도 같은 길로 구한다.
- Simscape 예제 비교에서 이 예제에만 쓰던 허용 오차 1e-13을 지웠다. 이제 기본값 1e-8로 푼다.

## 테스트 결과

미분 회로 (1 kHz, 직렬 저항 1e-6 Ω, 출력의 크기 1 V)의 출력 오차:

| 허용 오차 | 전 | 지금 |
|---|---|---|
| 1e-6 | 2.7e3 | 2.2e-5 |
| 1e-8 (기본) | 29 | 6.3e-7 |
| 1e-10 | 0.14 | 5.5e-7 |
| 1e-12 | 1.8e-3 | 5.5e-7 |

Simscape 예제 `OpAmpCircuitDifferentiator`: 5.5e-7 (허용 오차 1e-8). 전에는 1e-13으로 풀어야 7.2e-5였다.

다른 Simscape 예제 (한계 1e-4)도 고친 코드로 다시 풀었다. 표 (`docs/simscape-examples.md`)의 값과 같거나 작았다. 나빠진 예제는 없다.
Simscape 라이브러리 원본이 클라우드에 없어서 풀지 못한 예제가 약 10개 있다.
`LithiumBatteryCellOneRCBranchEquivalentCircuit`는 원본이 없으면 견주는 열이 달라져 1.7e-5가 나온다. 고치기 전 코드도 똑같다.

풀이 시간은 바뀌지 않았다 (다른 계산이 함께 도는 컴퓨터에서 한 번씩 쟀다. 약 10%까지는 흔들린다).

| 예제 | 전 (s) | 지금 (s) |
|---|---|---|
| CavitationInTwoPhaseFluid | 95.0 | 95.6 |
| ClosedLoopCompressibility | 26.6 | 27.6 |
| FluidVaporizationInPipe | 128.8 | 127.8 |
| HeatSinkUsingPSStateSpaceBlock | 33.4 | 29.9 |
| HydraulicActuatorWithAnalogControl | 44.7 | 40.7 |
| MedicalVentilatorWithLungModel | 169.5 | 161.1 |

새 시험:

- `NuriODE`의 `bdf_record.jl`: 시간 상수 1e-10 s로 sin t를 따라가는 상태의 출력 오차가 7~10에서 1e-6 아래로 준다. BDF와 NDF, 조밀과 희소, 사건 적분기를 모두 본다. 기록해도 적분 걸음은 한 비트도 바뀌지 않는다. 우변을 풀지 못하면 채운 값을 쓴다.
- `NuriNetwork`의 `recording.jl`: 미분 회로의 출력이 2e-6 안에서 맞는다.

합친 코드로 모두 통과했다 (2026-12-26): `bench_valve_sweep.jl` 114개 비교, `NuriNetwork` 전체, `NuriODE`, `NuriSystem`, `NuriDiagram`, `NuriMultibody`, `NuriCoupling3D`, `NuriOperations`, 1D 벤치마크 251개, 정리 규칙. 처음에는 `bench_slider_crank.jl` 하나가 실패했다. main에 이미 있던 문제였고 251c에서 고쳤다.

## 명세와 다른 점

없음.

## 알려진 제한

- 사건 시각의 출력 (`event_signal`)과 감시 함수는 바로잡은 상태를 쓰지 않는다. 강성 출력을 감시하는 스위치는 허용 오차 크기의 상태 오차를 그대로 본다.
- 1D와 3D를 잇는 풀이 (`SystemStepper`)와 연동 해석은 걸음 끝의 상태를 그대로 쓴다. 걸음 끝에서도 오차가 커질 수 있다.
- Dormand–Prince의 기록은 바꾸지 않았다.

## 사용자 확인 필요

없음.

## 겪은 문제와 해결

| 문제 | 원인 | 해결 | 상태 |
|---|---|---|---|
| 기록마다 바로잡으면 기록이 많은 풀이가 느려진다. 기록 수와 우변 계산 수의 관계를 정한 시험도 있다 | 기록 하나에 우변을 한 번 더 계산한다 | 강성 걸음에서만 한다. 강성이 없는 문제의 계산 수는 전과 같다 | 해결 |
