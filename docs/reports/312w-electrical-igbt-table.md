# 312w 보고서: N-Channel IGBT 표 방식, 전압에 따라 변하는 용량, 맞춤 속도

## 구현한 것
- `packages/NuriNetwork/src/lib_electrical/igbt.jl`:
  - `EEIGBTTable` (포트 G, C, E): i_C = 표(V_GE, V_CE)의 2차원 직선 보간 (PC 측정 `docs/problems/312s-pc-probe.md` 2절).
    V_GE가 표 아래이면 끝 값 (0 A), 위이면 직선 연장. V_CE는 양쪽 끝 구간 직선 연장 (V_CE < 0이면 역방향 전류).
    `table_transit_time_s` TT > 0이면 TT di/dt = 표 − i (상태 i).
  - 3차원 표 (V_GE × V_CE × T)는 소자 온도에서 직선 보간해 2차원 표로 만든다 (끝 구간 직선 연장).
  - `NChannelIGBT(; parameterization=:table, table_gate_V, table_collector_V, table_current_A, table_temperatures_K,
    table_transit_time_s)`. 표 방식에는 R_C, R_E가 없다 (기록의 단자 전압으로 표가 정확히 맞음). R_G와 용량은 식 방식과 같다.
  - `EEIGBTCapacitors` (상태 v_GE, v_CE): 용량 표와 비선형 C_GC. i = C(v) dv/dt, 표는 직선 보간이고 밖은 끝 값.
    `capacitance_spec=:input_table` (C_ies, C_res, C_oes의 V_CE 표), `:terminal_table` (C_GE, C_GC는 행 V_GE·열 V_CE 표,
    C_CE는 V_CE 표; C_GC의 가로축도 V_CE), `gate_collector_charge=:nonlinear` (V_CG < `oxide_voltage_V`이면
    C_GC = `oxide_capacitance_F`, 계단). 고정 용량에 C_CE > 0이어도 이 부품을 쓴다 (세 용량 고리).
  - 상수 맞춤 속도: 이분법 4겹 (200번씩)을 Illinois 할선법으로 바꿨다. `NChannelIGBT()`가 60 s → 12 ms. 맞춘 값은 같다
    (I_S 9.7573237e-6, K 1.9728172, 고온 V_th 5.22458).
- 케이스 키: `parameterization`, `table_*`, `cap_*`, `C*_table_F`, `gate_collector_charge`, `oxide_*`
  (`case_registry_312v.jl`, 표는 행마다 V_GE인 중첩 목록).
- 벤치마크 `bench_igbt.jl`에 7사례 (모두 15사례). 단위 시험 `test/lib_electrical/igbt.jl`에 표·용량 시험.

## 테스트 결과 (Simscape 기록, 열 최대 크기로 나눈 최대 차이, BDF rtol 1e-8)
| 사례 | i_C | i_G | 비고 |
|---|---|---|---|
| ig_table (V_GE 7 V, V_CE −3 → 12 V) | 4.9e-13 | 1.1e-6 | V_CE ≤ 8 V (표 안)만 |
| ig_table_beyond (V_GE 20 V, 표 위) | 3.3e-13 | 8.4e-7 | V_CE ≤ 8 V만 |
| ig_table_hot (3차원 표, 75 °C) | 1.8e-12 | 6.7e-7 | |
| ig_table_tail (TT 2 µs, 300 V 저항 부하) | 2.2e-2 | 4.2e-2 | 판정 안 함 (아래) |
| ig_cap_vge0 (C_ies·C_res·C_oes 표) | 1.3e-6 | 2.2e-5 | |
| ig_cap_two (C_GE·C_GC·C_CE 표) | 5.5e-5 | 5.6e-4 | R_G 1 Ω (아래), 한계 1e-3 |
| ig_cap_oxide (비선형 C_GC) | 3.0e-4 | 3.0e-4 | R_G 1 Ω (아래) |

## 명세와 다른 점
- **2차원 표의 V_CE 끝 너머는 끝 구간 직선 연장이다. Simscape는 다르다.** (스레드가 정한 방침: Nuri는 직선 연장, 문서에 적기.)
  Simscape 기록을 보면 끝 (8 V)부터 3.86 V 간격으로 기울기가 바뀐다 (V_GE 7 V: 2.30 → 4.58 → 2.55 A/V, V_GE 20 V:
  30 → 79.4 → 51.7 → 26.1 → 25.8 A/V). 꺾이는 V_CE (8, 11.86, 15.72, 19.58 V)는 두 V_GE에서 같다. 규칙은 찾지 못했다.
  3차원 표는 Simscape도 끝 구간 직선 연장이라 맞는다. 그래서 ig_table, ig_table_beyond는 V_CE ≤ 8 V만 판정하고,
  꺼짐 동안 V_CE가 280 V인 ig_table_tail은 판정하지 않는다 (켜짐 구간 i_C 99.565 A는 같다).
- 용량 사례 ig_cap_two, ig_cap_oxide는 R_G를 1 Ω으로 둔다 (Simscape 사례는 기본 1 mΩ). 1 mΩ이면 게이트 전류를 R_G
  양단 전압 (µV)으로 재게 되어 풀이기 허용 오차 (rtol 1e-8 × 12 V = 1.2e-7 V)가 게이트 전류를 수 % 흔든다 (0.77 %, 3 %).
  1 Ω의 RC 지연 (약 3e-8 s)이 남은 3e-4 차이다. V_GE = 0인 ig_cap_vge0은 허용 오차가 atol이라 기본 1 mΩ 그대로 2.2e-5다.
- 사인 원천 사례의 t = 0 기록은 뺀다. Simscape 기록은 t = 0에서 모든 전류가 0이다 (시작 기울기가 기록되지 않음).
- 아직 없는 것: 열 포트 형태 (`n_igbt_thermal`, 손실 = v_GE i_G + v_CE i_C, 접합–포트 10 K/W, 1 J/K). PC 기록 ig_heat는
  `:vcesat_eg` 온도 방식이라 V_th(T) 규칙 (312v에서 못 찾음)을 모르면 비교할 수 없다 → 미룸.

## 겪은 문제
| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 312v NuriDiagram 시험이 1시간 넘게 끝나지 않음 | `NChannelIGBT()` 맞춤이 이분법 4겹 (200⁴번 계산)으로 60 s. 블록 목록은 생성자를 해석 모드로 돌려 몇 시간 | Illinois 할선법 (겹마다 약 10번), 정밀도가 바닥이면 멈춤 → 12 ms | 해결 |
| V_CE 사인 사례 회로망 Newton 실패 | 용량 부품의 내부 변수를 전류로 두면 ∂ẋ/∂z가 용량 (상태)에 따라 바뀜. 공통 숨은 제약 풀이는 이 값을 모드 준비 때 한 번만 구함 → 용량이 몇 배 바뀌면 발산 | 내부 변수를 전압 변화율 w = ẋ로 (∂ẋ/∂z = I, 전류 = C(x) w는 대수 행) | 해결 |
| 용량 사례 게이트 전류 0.77~3 % 차이 | R_G 1 mΩ 양단 µV를 허용 오차로 잼 (위) | 시험 회로 R_G 1 Ω (R_G 1 Ω에서 3e-4 확인) | 받아들임 |
| 2차원 표 밖 Simscape 규칙 | 모름 (위) | 표 안만 판정, 문서에 적음 | 받아들임 |

## 질문
없음
