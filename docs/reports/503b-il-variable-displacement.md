# 503b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/il_variable_displacement_machines.jl`: `VariableDisplacementPumpIL`,
  `VariableDisplacementMotorIL`, 손실 5방식, 3차원 표 (Δp, ω, D).
- `packages/NuriNetwork/test/lib_fluid_systems/il_variable_machines.jl`: 매개변수, D = D_nom에서 고정 용량과 같음, 표, 야코비안.
- `benchmarks/lib_fluid_systems/il_variable_machines_fixtures.jl`, `bench_il_variable_machines.jl`: V1 (펌프 5), V2 (모터 5).
- `benchmarks/matlab/simscape_lib_fluid_systems_il_variable_machines.m`: Simscape 기록 (PC).

## 테스트 결과

기준해와의 상대 오차: V1 9.6e-14 (모든 풀이기), V2 BDF rtol 1e-10에서 3.4e-10.
Simscape 기록과의 상대 오차 (rtol 1e-10): V1 1.7e-11, V2 5.0e-7. 한계는 2e-6이다.
V2의 5.0e-7은 용량 D가 0을 지나는 t ≈ 0.95 s의 각속도에서 생긴다. Nuri와 독립 기준해는 3e-10으로 맞으므로
Simscape 쪽 적분 오차로 본다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| 손실 표 방식 토크가 Simscape와 5e-2 다름 | 고정 용량 기계처럼 tanh(4ω/ω_th)를 곱함 | 문서대로 곱하지 않음 | 해결 |
| Simscape 용량 입력이 0에 가까움 | PS Sine Wave에 단위가 없어 cm³/rev로 읽힘 | amplitude_unit, bias_unit = m^3/rad | 해결 |
| 가변 용량 모터 열거 값 | 고정 용량 모터와 달리 pump_motor_loss_spec을 씀 | 스크립트 고침 | 해결 |

## 질문

없음.
