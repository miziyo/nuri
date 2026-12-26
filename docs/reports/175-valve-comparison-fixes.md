# 175 밸브 비교의 고침 (1차: 풀이와 기체·습공기 유량 식)

날짜: 2026-12-24. 비교 결과와 원인 표는 [docs/problems/175-pc-valve-comparison.md](../problems/175-pc-valve-comparison.md)에 있다.
사용자 결정 (2026-12-24): Simscape로 틀렸다고 확인된 식은 기존 시험의 기준식도 함께 바꾼다. 바꾼 곳은 이 문서에 모두 적는다.
판정 한계 1e-5는 바꾸지 않았다.

## 바꾼 것

| 번호 | 바꾼 곳 | 내용 | 결과 |
|---|---|---|---|
| 1 | `network_block.jl` (`restore_network_recording_state!`) | 상태가 없는 회로망은 기록 시각의 해를 되돌리지 않고 다음 기록의 Newton 시작값으로 둔다 | 예전에는 기록마다 처음 시작값 (1 atm, 유량 0)에서 다시 풀어 Newton이 발산했다. 습공기 4개가 이것만으로 풀린다 |
| 2 | `LocalRestrictionMA`의 `newton_step_scale` | 유량 걸음을 최대 면적 막힘 유량의 2배 (또는 현재 유량의 2배)로 제한하고, 부호가 바뀌면 현재 크기까지만 둔다 | 닫힌 면적으로 선형화한 첫 걸음이 유량을 반대로 크게 보내 조임 압력 식이 발산하던 것을 막는다 |
| 3 | `nozzle_valve_flow` (gas_elements.jl), `LocalRestrictionG`·`LocalRestrictionMA`의 `nozzle_flow` 칸, `valve_nozzle` (domain_orifices.jl) | 기체·습공기 밸브 (오리피스, 방향, 유량·압력·온도 제어)의 유량을 Simscape 밸브 문서의 이상 노즐 식으로 바꿨다. 층류 쪽은 √(x/√(x² + (1 − B_lam)²)) (x = 1 − p_out/p_in)를 곱한다. 조임 압력은 p_R = p_in으로 둔다 | 기체 9개가 2e-6~9e-6로 맞는다 (예전 0.11). 습공기 13개가 모두 풀린다 |
| 4 | `benchmarks/compare/simscape_valve_sweep.jl` | 2상 사례는 절점 에너지를 1e5 J/kg (저장조 액체 근처)에서 시작한다 | 2상 6개가 t = 0에서 풀린다 |

`nozzle_flow`는 기본이 꺼짐이다. Local Restriction (G, MA) 블록 자체는 그대로다.

## 바꾼 기준식 (사용자 결정)

| 시험 | 예전 기준 | 새 기준 |
|---|---|---|
| 401 분야별 Orifice (G, MA) | 같은 면적의 Local Restriction (압력 회복 식) | 같은 면적의 `valve_nozzle(Local Restriction)` |
| 403 분야별 4방향 밸브 (G, MA) | 고정 Local Restriction 넷 | `valve_nozzle`을 씌운 고정 Local Restriction 넷 |
| 404 유량 제어 밸브 (G, MA) | 같은 면적의 Local Restriction | `valve_nozzle`을 씌운 같은 면적의 Local Restriction |
| 408 온도 제어 밸브 (G, MA) | 다 열린 면적의 Local Restriction | `valve_nozzle`을 씌운 같은 면적의 Local Restriction |

허용 오차는 모두 그대로다. 밸브 시험 796개가 통과한다.

## 지금 Simscape와 맞는 사례 (이 PR에서 더한 기록)

g_2way 9.5e-6, g_3way 4.7e-6, g_4way3 4.4e-6, g_check 1.8e-6, g_pilot_check 6.2e-6, g_orifice 9.5e-6, g_reducing 2.4e-6,
g_relief 1.8e-6. 기록은 브랜치 claude/project-thread-3vghyk에서 가져왔다.

## 남은 차이

| 사례 | 차이 | 원인 (추정 포함) | 상태 |
|---|---|---|---|
| 습공기 11개 (볼 빼고) | 1.6e-4~2.2e-4 | 막힘 흐름 (r < 0.53)에서만 커진다. γ가 약 1e-3 다른 것과 크기가 맞다. 비교에 쓴 습공기 표가 달랐다. Simscape의 표를 쓰면 7e-6 아래다 | 끝 (보고서 175b) |
| g_ball, ma_ball | 0.23 | 175 문서 2번 (회전 볼 중심 거리)과 16번 (입구 속도 보정) | 끝 (보고서 175b) |
| g_gate, ma_gate | 1.6e-3 | 열림이 아니라 면적을 매끈하게 자른다 | 끝 (보고서 175b) |
| g_poppet, ma_poppet | 1.3e-4, 4.5e-4 | 게이트와 같다 | 끝 (보고서 175b) |
| 2상 6개 | 6e-3 → 1.8e-6 아래 | 압력 회복. Simscape 밸브는 기본으로 끈다 | 끝 (보고서 175b) |
| ma_reducing의 옛 풀이 실패 | 해결 | 3번 식으로 풀린다 | 끝 |

## 겪은 문제

| 문제 | 원인 | 해결 | 상태 |
|---|---|---|---|
| 습공기 밸브 "singular network equations" | 특이 행렬이 아니라 Newton 발산 (z가 1e35까지 커져 야코비안이 NaN). NaN이면 ArgumentError라 적분기가 걸음을 줄이지도 못한다 | 1번, 2번 | 해결 |
| 조임 압력 위쪽 걸음 제한을 넣으니 13개 중 10개가 다시 실패 | 전체 걸음 비율이 줄어 절점 압력도 느려졌다 | 넣지 않았다 | 버림 |
| 노즐 식의 x = 0에서 야코비안 NaN | √x 꼴의 기울기가 무한대 | (1 − r^e)/x를 따로 (작은 x는 급수) 계산해 매끈한 꼴로 씀 | 해결 |
| 노즐 식으로 바꾼 뒤 t = 0 Newton 실패 (g_3way 등 4개) | 압력 회복 식이 큰 유량에서 해가 없음 | 노즐 모드에서 p_R = p_in | 해결 |
| 습공기 γ를 건공기로 두면 | 차이가 2배로 커짐 | 블록 습도로 γ를 구한다 | 확인 |
| 빠른 시험에서 IL 펌프 시험 2개 (503, 503b) Newton 실패 | 상태 없는 회로망을 앞 기록의 해에서 시작하게 바꿨더니 표 펌프 회로는 그 시작값에서 발산 | 앞 해에서 실패하면 처음 시작값에서 한 번 더 푼다 (solve_network!) | 해결 |

# 175 밸브 비교의 고침 (2차: 유압, 등온 액체, 176 유동력)

날짜: 2026-12-24. 판정 한계 1e-5는 그대로다. 번호는 175 문서 "차이가 난 사례와 원인" 표의 번호다.

## 바꾼 것

| 번호 | 바꾼 곳 | 내용 | 결과 |
|---|---|---|---|
| 1 | 유압 밸브 기본값 (볼, 게이트, 니들, 포핏, 릴리프, 체크, 감압, 보상기, 카트리지 삽입체, 3방향 보상 유량 제어, 유압 작동기 4종, 보상 유량 제어, 셔틀, 카운터밸런스) | 열림 매끈하게 하기 기본값 0.01 → 0 | h_check 등 11개 4e-3 → 1e-15 |
| 2 | `RotaryBallGeometry` | 두 원의 중심 거리 (R+r)cos φ → (R+r)(1 − 2φ/π), 회전각은 매끈하게 하지 않고 [0, π/2]로 자른다 | il_ball 0.23 → 2e-15, g_ball·ma_ball 0.23 → 1.5e-2 (16번 남음) |
| 3 | 새 `HydraulicGateGeometry`, `GateValveH` | 지름이 같은 두 원의 겹친 면적 (중심 거리 \|d − h\|, h_max = 2d) | h_gate 0.24 → 3e-15 |
| 4 | `FourWayDirectionalValveVariantH`, 새 `SeriesValvePath`, `SpoolValveH`의 `series_paths` | A~K의 유로 표 (처음 열림 ±h/2, 늘 열림, 안쪽 절점 T1을 거치는 직렬 우회 유로). T1 압력은 부품 안에서 Newton과 이분법으로 풀고 기울기는 음함수 정리로 구한다 | h_4way_A~K 1.0 → 2e-8 |
| 5 | `SixWayDirectionalValveAH` | 우회 유로를 처음 열림이 같고 방향이 반대인 직렬 오리피스 둘로 | h_6way 0.13 → 2e-8 |
| 6 | 새 `IdealFourWayValveH`, `FourWayIdealValveH` | q = s C_d S √(\|p_s − s p_L\|/ρ), 층류 구간 없음. 층류 키워드는 없어졌다 | h_4way_ideal 0.81 → 2e-11 |
| 7 | `shuttle_valve`, `ShuttleValveH` | 전환 구간에서 두 경로의 면적을 서로 옮긴다 (합 일정). `transition_leak_fraction` 키워드는 없앴다. 유압 기본 구간은 −1e4~0 Pa | il_shuttle, h_shuttle 1e-14 |
| 8 | `overlapping_orifice_area` | 동심 위치 h = r₁ + r₂를 지나면 다시 닫힌다 (겹침을 접어서 씀) | il_overlap 0.92 → 2e-15 |
| 9 | 새 `round_holes_area`, `VariableOrificeBetweenRoundHolesH` | h = d에 대칭, 겹침 0, d/2, d의 세 점을 잇는 직선 | h_between_holes 0.91 → 1e-15 |
| 10 | `PressureControlledValve`의 `lag_limit_Pa` (175b에서 `ConicalSeatOpening`으로 바뀜), `cartridge_valve_insert` | 원뿔 자리는 면적이 아니라 열림 h (압력 단위)에 지연을 건다. IL은 h를 자리 면적이 최대가 되는 열림에서, H는 행정 끝에서 자른다. 원뿔 자리 표에 h_max 점을 넣었다 | h_cartridge_conical 0.21 → 8.5e-6, il_cartridge 2.5e-2 → 2.4e-3 |
| 11 | `PressurePathValve`의 `lagged_paths`, `CounterbalanceValveH` | 기본 열림 지연 0.06 s를 릴리프 경로에만 건다 | h_counterbalance 0.52 → 9.4e-6 |
| 12 | `cartridge_valve_actuator` | 4포트에서도 B의 힘 면적은 A_X − A_A (A_Y를 더하지 않음). IL 4포트는 대기압 몫을 기준 힘으로 뺀다 | h_cartridge_actuator4 0.93 → 4.9e-10 |
| 13 | `PressureOpeningArea`의 `logistic`, `PressureReducingThreeWayValveH` | 면적이 로지스틱 곡선 1/(1 + exp(∓(p_c − p₀)/(Δp/4)))로 바뀐다 (p₀는 범위 가운데) | h_reducing3 0.10 → 5e-15 |
| 14 | `PressureCompensatedFlowControlValveH` | 보상기 최대 면적 기본값 = 1.5 × 오리피스 최대 면적 | h_flow_control 0.11 → 1.3e-5 |
| 176 | `spool_force_opening` | 분류 각에 쓰는 열림도 면적과 같은 식으로 매끈하게 자른다 | FF1 1.1e-20, FF2 1.6e-18. `comparison_coverage.jl`의 STILL_DIFFERENT에서 뺐다 |

## 바꾼 기준식 (사용자 결정)

`docs/problems/175-reference-changes.diff`를 그대로 적용했다.

| 시험 | 예전 기준 | 새 기준 |
|---|---|---|
| 402 D2 (4방향 K) | 가운데에서 P→A, B→T가 열림 (x₀ = h/2) | P→A 둘 (−h/2, ±), P→B (−h/2, −), B→T (−h/2, +), A→T 없음 |
| 404 F1, F2 | 회전 볼 중심 거리 (R+r)cos φ, 각 매끈하게 하기, 유압 게이트 = 활꼴 면적, 매끈하게 하기 0.01 | (R+r)(1 − 2φ/π), 각은 바로 자름, 두 원의 겹친 면적, 매끈하게 하기 0 |
| 405 P2 | 매끈하게 하기 0.01 | 0 (바로 자름) |
| 406 C2 | 셔틀 p̂₀ = 1 − 1/1.9, p̂₁ = 1/1.9, 매끈하게 하기 0.01 | 셔틀이 −1e4~0 Pa에서 면적을 옮김, 매끈하게 하기 0 |

시험 모델 쪽 변경: 406 C2의 카운터밸런스는 `opening_dynamics=false`를 준다 (기준식이 정적 열림이고, 새 기본값은 0.06 s 지연이다).
단위 시험: 406 셔틀 시험을 새 면적 식으로, 402 이상 4방향 시험을 새 식으로 바꿨다. 허용 오차는 모두 그대로다.

## 남은 차이 (2차 뒤)

| 사례 | 차이 | 원인 (추정 포함) | 상태 |
|---|---|---|---|
| h_flow_control | 1.3e-5 → 2.3e-6 | 175 문서 14번. 보상 밸브가 오리피스 앞에 있다 | 끝 (보고서 175b) |
| il_cartridge | 2.4e-3 → 7.0e-10 | 19번. 열림을 두 번 매끈하게 자른다 | 끝 (보고서 175b) |
| il_flow_control | 1.1e-4 → 1.1e-11 | 20번. 보상 밸브가 오리피스 앞에 있다 | 끝 (보고서 175b) |
| il_solenoid | 0.25 → 3.7e-10 | 18번, 열림이 1차 지연보다 늦게 시작한다. 식은 문서에 있다 | 끝 (보고서 175b) |
| tl_pilot_check | 1.0 → 5.5e-7 | 17번. 파일럿 압력이 밸브를 열기만 한다 | 끝 (보고서 175b) |
| g_ball | 1.5e-2 → 3.2e-6 | 16번, 포트의 유속과 막히는 자리 | 끝 (보고서 175b) |
| g_gate, g_poppet | 1.7e-3 → 6e-6 | 면적을 매끈하게 자른다 | 끝 (보고서 175b) |
| 습공기 13개 | 2.2e-4 → 7e-6 아래 | 비교에 쓴 습공기 표가 달랐다. 볼 밸브는 비열비의 온도도 달랐다 | 끝 (보고서 175b) |

## 바꾼 벤치마크 한계 (사용자 결정, 2026-12-24)

- 402 D2 DOPRI5 rtol 1e-8: 3e-8 → 2e-7. 4방향 K형 유로를 Simscape대로 바꾼 뒤 측정값 4.3e-8 (최대 걸음 t_end/100000, 꺾인 점 감시로도 4e-8~5e-8). BDF·NDF는 같은 허용오차에서 1e-8 안이다. 다른 한계는 그대로다.
