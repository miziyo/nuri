# 229 보고서: 일정 간격으로 읽는 블록과 계전기, Simscape 예제 7개 더 풀기

명세 파일은 없다. 223, 228에 이은 일이다. 예제마다의 상태는 `docs/simscape-examples.md`에 있다.

## 구현한 것

- **이산 상태 공간** (`discrete_state_space`, `packages/NuriSystem/src/signal_sampled.jl`): 표본 간격마다 입력을 읽고 다음 표본까지
  출력을 유지한다. 표본 유지, 한 표본 늦추기, 이산 전달 함수를 모두 이 블록 하나로 만든다. 같은 시각에 읽는 블록이 이어져 있으면
  뒤 블록은 앞 블록의 새 값을 받는다.
- **되돌림이 있는 계전기** (`relay`, `HysteresisRelay`): 켜지는 값과 꺼지는 값 사이에서는 앞 상태를 지킨다.
- **시작 시각의 정리**: 사건 가장자리를 보는 블록이 있으면 시작 시각에도 한 번 정리한다. 적응 간격과 고정 간격 풀이기 모두 그렇다.
- **PS Switch (`ps_switch`)의 두 가지를 고쳤다.** 문턱에서 시작하면 바로 다음 순간의 쪽을 고른다. 문턱을 지난 직후 반올림 때문에 앞의
  쪽으로 되돌아가던 것을 막았다.
- **예제 옮기기**: Unit Delay, Zero-Order Hold, Discrete Transfer Fcn, Relay, S-R 플립플롭, 손으로 바꾸는 스위치, 이름이 같은 Simscape
  블록 둘, 집 난방 예제의 온도 조절기 (MATLAB Function).

```toml
[[block]]
name = "hold"
type = "discrete_state_space"
D = [[1.0]]
sample_time = 0.001

[[block]]
name = "thermostat"
type = "relay"
on_threshold = 2.0
off_threshold = -2.0
```

- **저장소 (Reservoir) 블록의 입력 차례**: 압력과 온도를 모두 신호로 주면 Simscape는 온도 포트가 앞이다. 옮기는 도구가 둘을 바꾸어
  이었다. 기체 오리피스 예제가 풀리지 않던 까닭이다.

## 테스트 결과

- NuriSystem, NuriDiagram의 시험과 정리 규칙을 모두 통과했다.
- 새 시험 (`test/signal_sampled.jl`): 점화식, 표본 제어 고리의 해석해, 계전기로 켜고 끄는 삼각파, 시작 시각의 표본.
- 예제 128개: 맞음 92, 다름 7, 못 풂 29 (전에는 85, 7, 36). 전에 맞던 85개는 모두 그대로 맞는다.

## 명세와 다른 점

없음 (명세 파일 없음).

## 읽을 때 주의할 점

- 집 난방의 온도 조절기는 MATLAB Function 블록이다. 일반 MATLAB 코드를 옮기지 않는다. 이 함수 하나만 표본 유지와 계전기로 손으로 옮겼다.
- 손으로 바꾸는 스위치의 위치가 자료에 없다. 첫째 입력으로 두었고, 이때 정답과 맞는다.
- S-R 플립플롭은 S와 R이 모두 1일 때 앞 값을 지킨다. 이 입력은 정의되지 않은 상태다.
- `CircuitBreakerWithProbeBlock`은 탐침 블록이 어느 부품의 어느 값을 읽는지가 자료에 없어서 풀지 못했다.

## 다른 툴보다 덜 정확하거나 느린 것

- 표본마다 적분을 다시 시작한다. 표본 간격 1 ms로 10초를 푸는 유압 예제가 약 30초 걸린다.
- `PneumaticActuatorWithHumidity`는 맞지만 (1.4e-5) 푸는 데 154초 걸린다. 원인은 아직 모른다. 전에는 시간 제한에 걸려 못 푼 것으로 셌다.
- `GammaStirlingEngine`은 200초 안에 끝나지 않는다.

## 질문

없음.
