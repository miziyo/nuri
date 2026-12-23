# 510 2상 유체 기계 (Two-Phase Fluid / Fluid Machines)

작업 폴더 lib_fluid_systems. 대상 6종: Fixed-Displacement Pump (2P), Variable-Displacement Pump (2P),
Centrifugal Pump (2P), Compressor (2P), Positive-Displacement Compressor (2P), Turbine (2P).
원본은 모두 .sscp라서 MathWorks 문서 식과 Simscape 기록으로 맞춘다. 이 문서는 510a (용량 펌프 2종)의 명세다.
나머지 4종은 510b 이후에 이 파일 대신 새 작업 문서로 쓴다.

## 510a 고정·가변 용량 펌프 (2P)

파일: `packages/NuriNetwork/src/lib_fluid_systems/two_phase_displacement_pumps.jl`.
포트 (A 질량, A 에너지, B 질량, B 에너지, R, C). Δp = p_B − p_A, ω = ω_R − ω_C.

- 질량 유량과 토크는 등온 액체 펌프 (503, 503b)와 같다. ρ는 두 포트 밀도의 평균 ρ̄다.
- 해석 누설: ṁ_leak = K_HP ρ̄ Δp/μ̄, K_HP = D ω_nom μ_nom (1 − η_v)/Δp_nom (가변 용량은 D_nom).
  μ̄ = ρ̄ (ν_A + ν_B)/2 (열액체 기계 503c에서 확인한 꼴을 따른다).
- 에너지: Φ_A + Φ_B + Δp ṁ/ρ̄ = 0. 포트 대류는 2상 공통 식 (나가는 흐름은 부품 안 전엔탈피 ht_I).
- 블록은 입구가 액체라고 가정한다. 포트 밀도와 점성은 ũ를 0 (포화 액체) 이하로 잘라 표에서 읽는다.
  정상 운전에서는 차이가 없고, 2상 시작값 (절점 기본 u 1.5 MJ/kg)에서 Newton이 수렴하게 한다.
- 손실 방식: 해석, 표 효율, 표 손실, 입력 효율, 입력 손실 (IL 펌프와 같은 키워드).
- 없음: 고장, 운전 범위 경고, 액체 검사.

## 합격 기준

1. 단위 시험 (packages/NuriNetwork/test/lib_fluid_systems/two_phase_pumps.jl): 매개변수 검사, 문서 식 ṁ과 τ (rtol 1e-12),
   에너지 행, 차분 야코비안, 시험 모델 기록의 포트 상태로 다시 계산한 ṁ, τ (1e-10).
2. 벤치마크 Q1 (고정 용량), Q2 (가변 용량): benchmarks/lib_fluid_systems/two_phase_pumps_fixtures.jl의 회로.
   기준해는 같은 회로 BDF rtol 1e-12다. Simscape 기록은 PC 큐 (simscape_lib_fluid_systems_two_phase_pumps()).
3. 케이스 파일 type: fixed_displacement_pump_2p, variable_displacement_pump_2p.
