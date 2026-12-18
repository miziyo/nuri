# 304d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/transistors.jl`: `BipolarJunction`, `BipolarTransistor`, `JFETChannel`,
  `MOSFETChannel`, `FieldEffectTransistor`, `CapacitorTriangle`과 블록 생성자 6개.
- `packages/NuriNetwork/src/lib_electrical/case_registry_304d.jl`: 케이스 파일 type 6개 등록.
- `benchmarks/lib_electrical/transistors_fixtures.jl`, `bench_transistors.jl`: 시험 모델 Q1~Q6.
- `packages/NuriNetwork/test/lib_electrical/transistors.jl`.

## 테스트 결과

단위 시험 42개 통과. 기준해 상대 오차 (rtol 1e-10, BDF / NDF): Q1 9.0e-11 / 1.0e-10, Q2 1.6e-11 / 1.7e-11,
Q3 1.4e-11 / 1.4e-11, Q4 5.6e-12 / 1.0e-11, Q5 9.5e-12 / 8.5e-12, Q6 3.4e-11 / 3.9e-11.

## 명세와 다른 점

- 전송 시간, 표면 전위 MOSFET, 4단자, 몸체 다이오드, 열 포트, 고장이 없다 (docs/tasks/304d).

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| MOSFET 세 용량 (C_GS, C_GD, C_DS)으로 회로망이 "singular" | 세 용량이 고리라서 상태 셋이 독립이 아니다 | 상태 둘, 내부 전류 둘인 `CapacitorTriangle`을 만들었다 | 해결 |
| 삼각형 내부 변수를 전압 변화율로 두면 Newton이 수렴하지 않았다 | 용량 (1e-10)과 단자 컨덕턴스 (1e4)의 비가 커서 행렬 조건이 나쁘다 | 내부 변수를 가지 전류로 바꿨다 | 해결 |
| t = 0에 원천 값이 있으면 BDF가 "step size too small at t = 0" | 용량 0 V 시작이 원천과 맞지 않아 ps 과도가 생기고, BDF 최소 걸음은 16 eps·max(|t|, 1) ≈ 3.5e-15 s다 | 모든 원천을 t = 0에서 0인 사인으로 바꿨다 | 우회 |
| DOPRI5로는 풀리지 않았다 | 단자 용량과 작은 단자 저항으로 ns 시간 상수가 있어 강성이다 | 벤치마크는 BDF와 NDF만 쓴다 | 받아들임 |

## 질문

없음
