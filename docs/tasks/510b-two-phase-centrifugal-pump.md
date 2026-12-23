# 510b 원심 펌프 (2P)

작업 폴더 lib_fluid_systems. 대상: Centrifugal Pump (2P). 원본은 .sscp라서 MathWorks 문서 식과 Simscape 기록으로 맞춘다.
파일: `packages/NuriNetwork/src/lib_fluid_systems/two_phase_centrifugal_pump.jl`.

- 곡선 식 (해석, 1-D 표, 2-D 표, 상사 법칙, 지름 비, 방향)은 원심 펌프 (IL, TL) (503e)와 같다 (`centrifugal_pump_pressure_torque`).
- p_B − p_A = Δp(q, ω, ρ_A), q = ṁ/ρ_A. ρ_A는 포트 A 절점의 밀도 (ũ ≤ 0으로 잘라 읽는다, 510a와 같다). PC Simscape 기록으로 확인했다 (Q3 1.2e-6).
- 에너지: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0. 포트 대류는 2상 공통 식.
- 시작값: ṁ = 1000 kg/m³ × 공칭 유량. Newton이 양의 ṁ을 음으로 보내는 걸음은 ṁ을 반으로 줄이는 걸음으로 바꾼다 (곡선이 q ≤ 0에서 평평).
- 없음: 운전 범위 검사, 액체 검사.

## 합격 기준

1. 단위 시험 (two_phase_pumps.jl 5번): 곡선 식 잔차 rtol 1e-12, 에너지 행, 야코비안, 시험 모델 Q3 기록으로 다시 계산한 Δp (1e-9)와 τ (1e-10).
2. 벤치마크 Q3 (two_phase_pumps_fixtures.jl): 기준해 BDF rtol 1e-12, BDF와 NDF만 (DOPRI5는 시험 단계 상태에서 행렬이 특이).
   Simscape 기록 benchmarks/data/simscape_lib_fluid_systems_two_phase_pumps_Q3.csv, 한계 5e-6 (측정 1.2e-6).
3. 케이스 파일 type: centrifugal_pump_2p.

## 알려진 한계

b에 체적실이 없는 회로 (저장조 → 펌프 → 조임 → 저장조)는 t = 0 Newton이 수렴하지 않는다. 2상 절점 시작값 (u 1.5 MJ/kg)에서
조임 밀도가 작아 ṁ이 0 쪽으로 가고, 곡선이 평평한 곳에서 멈춘다. 포트 u 상한 (포화 액체)을 걸어도 풀리지 않았다.
시험 회로는 b에 체적실을 둔다. 공통 해법 (절점 시작값을 부품이 정하는 훅)은 공통 코드 변경이라 미룬다.
회로에서 우회하려면 NetworkBlock을 만든 뒤 `block.initial_algebraic[network.nodes["b#U"]] = 5e5`처럼 액체 쪽 시작값을 준다
(관·탱크 스레드가 504d Receiver Accumulator (2P) 시험에서 같은 원인을 찾아 이 방법을 썼다).
