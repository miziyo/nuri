# 403 — 분야별 방향 밸브 (G 3개, TL 4개, MA 4개, 2P 2개)

## 식의 출처

- 경로 구조와 열림 h = h₀ + s u는 402와 같다. 경로마다 그 분야의 국부 조임 (Local Restriction (G), (TL), (MA), (2P))을 쓴다.
  Simscape 문서는 분야별 방향 밸브의 각 경로가 그 분야의 국부 조임 식을 쓴다고 설명한다. 국부 조임은 묶음 8에서 `.ssc`로 검증했다.
- 확인 대기: 4방향 2위치 밸브의 기본 h₀, 분야별 매개변수 기본값 (PC 큐 매개변수 CSV).

## 구조

- `DomainSpoolValve{R}`: 경로 k마다 국부 조임 R의 하위 보기 (port_from 절점들 + port_to 절점들, k번째 내부 미지수 구간)를 만들어 평가한다.
- 블록: `TwoWayDirectionalValveG`, `ThreeWayDirectionalValveG`, `FourWayThreePositionValveG`,
  `TwoWayDirectionalValveTL`, `ThreeWayDirectionalValveTL`, `FourWayTwoPositionValveTL`, `FourWayThreePositionValveTL`,
  `TwoWayDirectionalValveMA`, `ThreeWayDirectionalValveMA`, `FourWayTwoPositionValveMA`, `FourWayThreePositionValveMA`,
  `FourWayTwoPositionValve2P`, `FourWayThreePositionValve2P`.

## 시험

- 분야마다 4방향 3위치 밸브 (스풀 위치 일정)와, 경로 넷을 같은 면적의 고정 국부 조임 네 개로 바꾼 망을 BDF (rtol 1e-10)로 풀어 비교한다 (한계 1e-9).
- 경로 수, 포트 분야 수, 내부 미지수 수, 2위치 기본 h₀, 매개변수 오류.

## 알려진 한계

- 경로마다 하위 보기를 평가할 때 새로 만든다 (작은 메모리 할당). 최적화는 뒤로 미룬다 ("일단 만들고 최적화").
