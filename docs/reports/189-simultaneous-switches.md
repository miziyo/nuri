# 189. 같은 순간에 바뀌는 스위치를 놓치는 문제: 결과

요청: `NetworkBlock`의 출력을 같은 `NetworkBlock`의 입력에 되먹이면 기록 점의 대수 출력이 틀린 스위치 모드의 값 (단락 전류 2e5 A)이 된다.

## 원인

기록만 틀린 것이 아니다. 계산 중인 스위치 모드가 틀렸다.

변환기의 위 스위치와 아래 스위치는 같은 순간에 바뀐다. 두 감시 함수는 반올림만큼 다른 값으로 0을 지난다. 한 스위치가 먼저 사건을 내면 적분기는 그 시각에서 다시 시작한다. 그때 다른 스위치의 감시 함수가 정확히 0이거나 이미 0을 막 지난 값이면, 그 뒤에 부호가 바뀌지 않는다. 사건 찾기는 부호가 바뀔 때만 교차를 잡으므로 그 스위치의 전환을 놓친다. 두 스위치가 함께 켜진 채 (또는 함께 꺼진 채) 다음 사건까지 계산이 이어진다.

부하 전류는 다이오드와 전원이 정하므로 거의 맞았다. 그래서 상태 값만 보면 문제가 보이지 않았다.

세 가지 경우가 있었다.

1. 감시 함수가 정확히 0이다. `SwitchingDevice` (변환기와 초퍼의 스위칭 소자)에서 생겼다. 작업 137의 Hard Stop과 같은 종류다.
2. 양쪽 방향 감시 함수 (`guard_directions`가 0)는 재시작 직후의 교차를 보지 않는다. `ElectricalSwitch`에서 생겼다. 되먹임이 없어도 생긴다.
3. 대수 고리 안의 값은 다시 풀 때마다 반올림만큼 다르다. 모드를 정리할 때 0이던 값이 재시작에서 +2.8e-14가 되었다.

## 한 일

- `threshold_guard`: 문턱 스위치의 감시 함수를 "지금 모드가 신호와 맞지 않으면 양수"인 상승 방향 함수로 쓴다. 신호가 정확히 문턱이면 전과 같이 꺼짐이다. `ElectricalSwitch`, `GangedSwitch` (SPDT, DPST, DPDT, 3상 스위치), `HBridge`, `EEComparator`에 썼다.
- 이 네 부품과 `SwitchingDevice`의 `crosses_from_rest`를 true로 두었다.
- `NetworkBlock.event_values!`: 모드를 정리한 바로 그 시각에 교차하지 않은 것으로 정리된 감시 함수는, 다시 푼 값이 0 가까이 (1e-9)이거나 양수여도 교차 전으로 본다. `crosses_from_rest`가 true인 부품에만 쓴다.
- `NuriODE`와 `NuriSystem`은 바꾸지 않았다.

## 결과

작은 하프 브리지 (400 V, R-L 부하)에서 중간 마디 전압이 틀린 경우의 수. 시작 위상 10가지마다 한 번씩 풀었다.

| 스위치, 게이트 연결, 적분법 | 전 | 후 |
|---|---|---|
| `ElectricalSwitch`, 신호 그대로, BDF와 DOPRI5 | 1 / 10 | 0 / 10 |
| `ElectricalSwitch`, 되먹임, DOPRI5와 RK4 | 2 / 10 | 0 / 10 |
| `ElectricalSwitch`, 떠 있는 게이트 되먹임, BDF | 7 / 10 | 0 / 10 |
| `SwitchingDevice`, 떠 있는 게이트 되먹임, BDF | 4 / 10 | 0 / 10 |

Electrical 스레드의 3상 인버터 (게이트 멀티플렉서, 전기 포트)에서는 기록 점 81개 가운데 45개가 틀렸다. 고친 뒤 위·아래 스위치의 사건이 모두 짝으로 나오고 단락 전류가 없다.

## 시험

- 새 시험: `packages/NuriNetwork/test/lib_electrical/complementary_switches.jl` (345개). 스위치 3종, 게이트 연결 3종, 시작 위상 10가지, DOPRI5·BDF·NDF·RK4.
- 정지면, 클러치, 변속기, 고정 간격 사건 등 사건을 쓰는 벤치마크 59개: 모두 통과.
- 스위치, 변환기, H-브리지, 논리, 고장 부품의 전기 벤치마크 21개: 모두 통과.
- `lib_electrical` 시험 전체, NuriNetwork의 전기·정지면·클러치·기어 시험, 정리 규칙 시험: 통과. 나머지 NuriNetwork 시험은 매일 도는 전체 시험에서 확인한다.

- 기존 시험 두 줄의 기대값을 바꿨다: `ElectricalSwitch`와 `HBridge`의 `guard_directions`가 0에서 1이 되었다. 정확도 한계는 바꾸지 않았다.

## 남은 한계

- 다음 부품은 양쪽 방향 감시 함수를 그대로 쓴다: `Relay`, `SpiceControlledSwitch`, `SPMTSwitch`, `EECircuitBreaker`, 고장 부품, 순서 논리 부품 등. 다른 부품과 같은 순간에 바뀌면 전환을 놓칠 수 있다. 문제가 보이면 `threshold_guard`로 바꾼다.
- 두 스위치가 함께 꺼지는 짧은 순간은 인덕터 때문에 강성이다. RK4 같은 양함수 고정 간격 적분법은 떠 있는 게이트 되먹임 회로에서 "initial residual is not finite" 오류로 멈춘다. BDF, NDF, DOPRI5를 쓴다.
