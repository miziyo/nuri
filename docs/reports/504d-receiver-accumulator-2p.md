# 504d 결과: Receiver Accumulator (2P)

명세는 [docs/tasks/504d-receiver-accumulator-2p.md](../tasks/504d-receiver-accumulator-2p.md). 식은 [탐침 보고](504d-receiver-accumulator-2p-probe.md).
물성은 Nuri 2P 기본 물 표다 (Simscape에도 같은 표를 넣었다).

## 탐침 기록의 식 잔차

국소 풀이기 (후진 오일러) 기록의 이웃한 두 줄 차분과 `receiver_accumulator_rates`를 비교했다 (I3은 국소 풀이기가 아니라 뺐다).

| 값 | 최대 차이 |
|---|---|
| 시작 상태 (15 경우) | 상대 2.1e-16 |
| dp/dt | 8.0e-6 Pa/s |
| dM_L/dt, dM_V/dt | 1.5e-12 kg/s |
| 영역 에너지 (질량 × du/dt) | 2.4e-6 W (D2 8.3 W, P1 4.6e-7 W) |
| Q_H | 2.8e-10 W |
| 액체 부피 분율 z | 5.6e-16 |

D2의 8.3 W는 유출 유량이 역류 문턱 근처일 때 두 영역 사이 에너지 배분이 다른 것이다. PC 탐침 보고서의 "알려진 차이"와 같은 값이다.

## 동적 시험 모델 (Simscape ode15s, rtol 1e-10)

Nuri는 BDF (rtol 1e-8), 기록 201점. 값은 기록 최댓값으로 나눈 최대 차이다.

| 모델 | 압력 | 온도 | L | 조임 유량 |
|---|---|---|---|---|
| RA1 | 2.9e-8 | 7.9e-8 | 1.1e-7 | 1.5e-7 |
| RA2 | 1.4e-8 | 1.9e-8 | 1.7e-7 | 3.3e-7 |

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| RA2 시작 Newton이 수렴하지 않음 | 2상 에너지 절점 시작값 1.5e6 J/kg에서 낮은 건도 흐름이 Local Restriction (2P)을 지나면 공통 Newton이 수렴하지 않는다 (저장조 → 조임 → 대기 저장조만으로도 재현, 건도 0.01 이하) | 시험에서 조임 쪽 절점을 5e5 J/kg에서 시작 | 우회 (공통 부품 문제, 고치지 않음) |
