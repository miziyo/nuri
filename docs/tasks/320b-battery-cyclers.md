# 320b Battery Cyclers (Charger, Discharger, Cycler)

| Simscape 블록 | Nuri | 포트 | 입력 |
|---|---|---|---|
| Charger | `BatteryCharger` | p, n | 트리거 |
| Discharger | `BatteryDischarger` | p, n | 트리거 |
| Cycler | `BatteryCycler` | p, n | iT, vT, c (구성에 따라) |

## 식 출처

PC의 batt_lib 원본을 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다).

## 식

- i는 p → 블록 → n이 양, v = v_p − v_n. 상태 없음.
- Charger: 꺼짐 i = 0, 정전류 i = −I_cc, 정전압 v = V_cv. 트리거 상승 에지 (0.5) 또는 시작 때 높음 → 정전류,
  v ≥ V_th → 정전압, −i ≤ I_end → 꺼짐. 꺼짐이 아닐 때 트리거 무시. 같은 순간 연쇄 바뀜.
- Discharger: 꺼짐 i = 0, 정전류 i = +I_dc. 트리거 → 정전류, v ≤ V_th → 꺼짐.
- Cycler: Galvanostat i = s iT, Potentiostat v = vT, Cycler는 c < 1 i = 0, 1 ≤ c < 2 i = s iT, c ≥ 2 v = vT.
  s = +1 (Discharge), −1 (Charge).

## 구현 방법

- 트리거 에지는 모드에 "트리거가 이미 높음" 표시를 두어 양방향 감시 함수의 `settled_mode`로 처리한다.
  꺼짐 → 정전류 → 정전압 연쇄는 시작 단계에서 바로 판정한다.

## 시험 모델 (`benchmarks/lib_electrical/battery_cyclers_fixtures.jl`)

커패시터 전지 (1000 F, 0.1 Ω)로 사건 시각과 출력을 닫힌 꼴로 구한다. K1 CC-CV와 무시되는 둘째 트리거,
K2 방전 끝, K3 Cycler c 전환, K4 충전 Galvanostat, K5 Potentiostat.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 닫힌 꼴과 상대 오차 5e-8 안.
