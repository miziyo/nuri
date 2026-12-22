# 310u Programmable Voltage Source, Programmable Voltage Source (Three-Phase)

| Simscape 블록 | Nuri | 포트 |
|---|---|---|
| Programmable Voltage Source | `ProgrammableVoltageSource` (`WaveformVoltageSource` + `ProgrammableWaveform`) | +, − |
| Programmable Voltage Source (Three-Phase) | `ProgrammableVoltageSourceThreePhase` (`ThreePhaseVoltageSource` 틀) | a, b, c, n |

## 식 출처

MathWorks 문서 (programmablevoltagesource, programmablevoltagesourcethreephase). 문서는 변화 방식과 매개변수만 쓰고
함수 꼴은 Voltage Source 블록 쪽으로 미룬다. 함수 꼴은 가정이다 (보고서).

## 식

- 변화 x(t): 창 [t₁, t₂) 안에서 경사 x₀ + r (t − t₁), 계단 x₀ + Δ, 변조 x₀ + m sin(2π f_m (t − t₁)), 창 밖 x₀.
- θ = 2π ∫₀ᵗ F dτ + Φ(t). 단상 v = D + M [sin θ + Σ r_h sin(h θ + φ_h)] (M 첨두값).
- 3상 v_k = (√2/√3) M [sin(θ + θ_k) + Σ r_h sin(h θ + φ_h + σ_h θ_k)] (M 선간 실효값, σ_h 상순).
- 3상 원천 임피던스는 Voltage Source (Three-Phase)와 같다.

## 시험 모델 (`benchmarks/lib_electrical/programmable_source_fixtures.jl`)

RL 부하. S1·S2 단상 (경사, 계단, 변조, 고조파 창, 직류 변화), T1·T2 3상 (주파수 경사, 크기 변조, X/R 임피던스,
위상 계단, 상순 고조파).

## 합격 기준

- DOPRI5와 BDF (rtol 1e-10)가 따로 쓴 기준해와 상대 오차 8e-9 안.
- 케이스 파일 type `programmable_voltage_source`, `programmable_voltage_source_three_phase`.
