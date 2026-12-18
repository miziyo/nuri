# 305d 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_electrical/signal_ics.jl`: `OTA`, `VoltageControlledOscillator`, `ControlledPWMVoltage`,
  `vco_frequency_deviation_Hz`, `pwm_duty_cycle`.
- `case_registry_305d.jl`: 케이스 파일 type `ota`, `voltage_controlled_oscillator`, `controlled_pwm_voltage`.
- `benchmarks/lib_electrical/signal_ics_fixtures.jl`, `bench_signal_ics.jl`: 시험 모델 O1~O2, V1~V3, P1~P3.
- `packages/NuriNetwork/test/lib_electrical/signal_ics.jl`.

## 테스트 결과

단위 시험 30개 통과. 기준해 상대 오차 (DOPRI5 / BDF): O1 2.4e-16 / 2.4e-16, O2 1.8e-11 / 1.4e-9,
V1 3.4e-12 / 1.5e-10, V2 8.7e-9 / 1.2e-9, V3 5.4e-12 / 1.9e-10, P1~P3 0 / 0.

## 명세와 다른 점

- 가정 목록은 docs/tasks/305d-signal-ics.md. 특히 VCO 위상식 (편차만 적분)은 Simscape 비교로 확인해야 한다.
- PWM의 Discrete-time 사건 방식이 없다.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| O2 BDF 오차 2e-8 | 상태가 전류 (약 4e-4 A)라 절대 허용 오차 1e-12가 상대 오차 수준 | O2만 절대 허용 오차 1e-15 | 해결 |
| P3에서 지연 전에 펄스가 켜짐 | 주기 경계 감시 함수가 지연 전에도 0을 지남 | 지연 전 주기 경계 사건은 LOW 유지 | 해결 |
| 처음 PWM 시험이 1.6 주기뿐 | 1 kHz PWM, 1.63 ms | 10 kHz로 바꿈 (P1 펄스 전환 32번) | 해결 |
| V2 DOPRI5 오차 8.7e-9 (한계 1e-8에 가까움) | 표 꺾임점에서 Δf 기울기가 바뀌는데 사건이 없음 | 그대로 둠 (한계 안) | 관찰 |

## 질문

없음
