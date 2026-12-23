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
| 습공기 11개 (볼 빼고) | 1.6e-4~2.2e-4 | 막힘 흐름 (r < 0.53)에서만 커진다. γ가 약 1e-3 다른 것과 크기가 맞다. Simscape 기본 습공기 물성표와 Nuri 표의 차이로 본다 | Simscape에 Nuri 습공기 표를 넣어 다시 기록해야 확인된다 (PC) |
| g_ball, ma_ball | 0.23 | 175 문서 2번 (회전 볼 중심 거리)과 16번 (입구 속도 보정) | 다음 PR |
| g_gate, ma_gate | 1.6e-3 | 게이트 면적 (175 문서 3번과 같은 계열로 봄) | 다음 PR |
| g_poppet, ma_poppet | 1.3e-4, 4.5e-4 | 찾지 못함 | 다음 PR |
| 2상 6개 | 6e-3 | 확인하지 않음 (175 문서: 압력 회복 없는 오리피스 식과 3e-5 안) | 다음 PR |
| ma_reducing의 옛 풀이 실패 | 해결 | 3번 식으로 풀린다 | 끝 |

## 겪은 문제

| 문제 | 원인 | 해결 | 상태 |
|---|---|---|---|
| 습공기 밸브 "singular network equations" | 특이 행렬이 아니라 Newton 발산 (z가 1e35까지 커져 야코비안이 NaN). NaN이면 ArgumentError라 적분기가 걸음을 줄이지도 못한다 | 1번, 2번 | 해결 |
| 조임 압력 위쪽 걸음 제한을 넣으니 13개 중 10개가 다시 실패 | 전체 걸음 비율이 줄어 절점 압력도 느려졌다 | 넣지 않았다 | 버림 |
| 노즐 식의 x = 0에서 야코비안 NaN | √x 꼴의 기울기가 무한대 | (1 − r^e)/x를 따로 (작은 x는 급수) 계산해 매끈한 꼴로 씀 | 해결 |
| 노즐 식으로 바꾼 뒤 t = 0 Newton 실패 (g_3way 등 4개) | 압력 회복 식이 큰 유량에서 해가 없음 | 노즐 모드에서 p_R = p_in | 해결 |
| 습공기 γ를 건공기로 두면 | 차이가 2배로 커짐 | 블록 습도로 γ를 구한다 | 확인 |
