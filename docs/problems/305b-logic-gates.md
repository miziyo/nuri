# 305b 문제 기록

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 사건 뒤 첫 걸음이 너무 작아 DOPRI5·BDF가 "step size too small"로 멈춤 | NuriODE 첫 걸음 추정 (`dopri5_starting_step!`, HINIT)이 상태가 0이 아닌 아주 작은 값 (1e-13)이고 기울기가 클 때 h = 0.01 √(dny/dnf) ≈ 1e-21 s를 냄 | 벤치마크는 V_OL 0.1 V로 피함. 공통 코드 (NuriODE) 수정 필요 | 결정 대기 |

재현: `CMOSLogicGate(; input_capacitance_F=0, propagation_delay_s=1e-6)` (V_OL 0)을 사인 입력으로 구동, DOPRI5
rtol 1e-10, atol 1e-12. 출력이 V_OL = 0으로 수렴한 뒤 (상태 ≈ 5e-13 V) HIGH로 바뀌는 사건 (t ≈ 0.58 ms)에서 멈춘다.

계산: scale = atol + rtol |y| ≈ 1e-12, dny = (y/scale)² ≈ 0.25, dnf = (f/scale)² ≈ (5e6/1e-12)². dny > 1e-10이라
h₀ = 0.01 √(dny/dnf) = 1e-21 s, 첫 걸음 min(100 h₀, …) = 1e-19 s < 최소 걸음.

제안: 사건 뒤 다시 시작할 때 이전 걸음 길이를 위 한도로 쓰거나, h₀에 하한 (예: 16 eps max(|t|, 1) × 100)을 둔다.
