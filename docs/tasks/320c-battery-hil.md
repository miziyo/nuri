# 320c Battery HIL (Active Interface, Passive Interface, Passive Balancing Interface)

| Simscape 블록 | Nuri | 포트 | 입력 | 출력 |
|---|---|---|---|---|
| Active Interface | `BatteryActiveInterface` | p, n (, H) | V_csc,charge, I_csc,discharge (, SOC_in) | V_bat, I_csc, IsCharging (, SOC_out, T) |
| Passive Interface | `BatteryPassiveInterface` | p, n (, H) | I_csc,discharge (, SOC_in) | V_bat (, I_csc, SOC_out, T) |
| Passive Balancing Interface | `BatteryPassiveBalancingInterface` | PB₁…PB_m, NB₁…NB_m | i₁…i_m | v₁…v_m |

## 식 출처

PC의 batt_lib 원본을 제 말로 옮긴 수학 명세 (원본 코드는 저장소에 넣지 않는다).

## 식

- i는 p → 블록 → n이 양 (전지 방전). V_bat = v_p − v_n. 상태 없음. SOC_out = SOC_in, T = T_H (열 흐름 0).
- Passive: i = I_csc,discharge.
- Active: V_csc,charge < V_bat이면 방전 (IsCharging 0, i = I_csc,discharge),
  아니면 충전 (IsCharging 1, V_csc,charge = V_bat − i R_csc).
- Balancing: 회로 k는 PB_k → NB_k 이상 전류원 i_k, v_k = v(PB_k) − v(NB_k).

## 구현 방법

- 두 인터페이스는 한 부품 `BatteryHILInterface(; active)`이고 이름 있는 생성자로 나눈다.
- 능동 조건은 양방향 감시 함수 V_bat − V_csc,charge와 `settled_mode`로 정한다 (모드 1 방전, 0 충전).

## 시험 모델 (`benchmarks/lib_electrical/battery_hil_fixtures.jl`)

커패시터 전지 (직렬 0.1 Ω)로 출력을 닫힌 꼴로 구한다. H1 능동 (V_csc 10 → 11.5 → 10 V, SOC·열 포트),
H2 수동 사인 전류, H3 직렬 셀 둘 블리드.

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 닫힌 꼴과 상대 오차 2e-8 안.
