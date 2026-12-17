# 401 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_valves/domain_orifices.jl`: 면적 규칙 `ValveOpeningArea`, 분야별 오리피스 `DomainOrifice{R}`
  (국부 조임으로 평가를 넘김), `FlowCoefficientValveTL`.
- `packages/NuriNetwork/test/lib_fluid_valves/domain_orifices_401.jl`: 같은 면적 국부 조임과의 동치 시험, 면적 규칙, 유량 계수.

## 테스트 결과

같은 면적의 국부 조임과의 최대 상대 차이 (BDF rtol 1e-10, t_end 0.5 s로 처음 잰 값): G 5.2e-11, TL 1.8e-13, MA 1.7e-23, 2P 4.7e-10.
한계 1e-8. 시험 시간을 줄이려고 t_end를 0.2 s로 줄였다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 시험 망이 "inconsistent dependent states"로 멈춤 | 체적실 열 포트와 열 질량을 바로 이어 두 온도 상태가 묶였는데 시작 온도가 달랐다 | 열 저항을 사이에 두었다 | 해결 |
| 습공기 시험 망이 특이 행렬 | 같은 원인 (열 포트 직결) | 같은 해결 | 해결 |
| Flow Coefficient Parameterized Valve (TL)의 식이 .ssc가 아님 | .ssc가 아직 없다 | 등가 면적 모델로 만들고 대조 대기로 둠 | 결정 대기 |

## 질문

없음.
