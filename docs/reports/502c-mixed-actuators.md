# 502c 보고서

## 구현한 것

- `fluid_actuators.jl`: `DoubleActingActuatorGIL`, `DoubleActingActuatorTLG`. `FluidActuator`의 방 튜플 형을
  매개변수 C (튜플 형)로 바꿔 방마다 다른 변환기를 담는다. `add_component!`는 열 포트가 있는 방만 열 마디를 받는다.
- 단위 시험 "502c" 15개 (`packages/NuriNetwork/test/lib_fluid_systems/il_actuators.jl`).
- 벤치마크 `bench_fluid_actuators.jl`에 X1, X2 (각 9개). MATLAB 스크립트에 X1, X2 (`mixed_blocks`).

## 테스트 결과

Foundation 직접 연결 (BDF rtol 1e-10)과의 차이 (rtol 1e-6, 1e-8, 1e-10):
X1 DOPRI5 7.5e-6, 5.6e-9, 5.2e-10. BDF 1.8e-6, 2.0e-8, 0. NDF 1.9e-6, 3.5e-8, 4.7e-11.
X2 DOPRI5 1.0e-5, 3.9e-8, 7.2e-9. BDF 1.4e-4, 2.0e-6, 0. NDF 1.5e-4, 1.4e-6, 2.2e-9.
Simscape 기록 (R2026a, ode15s rtol 1e-10)과의 차이 (rtol 1e-10): X1 8.6e-10, X2 1.2e-8. 한계 X1 4e-9, X2 5e-8.
X2는 위 행정 끝에 닿는다. X1은 0.058 m까지만 가므로 G-IL의 행정 끝은 이 기록으로 확인되지 않는다.

Simscape에서 확인한 것 (PC): G-IL 블록 경로는 Isothermal Liquid/Actuators, 포트 LConn [C p H], RConn [R A B].
TL-G 포트는 TL 복동과 같다 (LConn [HA C A], RConn [p HB R B]). 대화 상자 기본값은 TL-G 방 B 피스톤 면적 0.01 m²,
행정 0.1 m로 문서 값 (1e-3 m², 0.2 m)과 달라 Nuri 기본값을 대화 상자에 맞췄다.

## 명세와 다른 점

없음.

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| X1이 유입 0.15 kg/s에서 DOPRI5 rtol 1e-6로 t = 0.31 s에 특이 행렬 | 액체 방이 강성 멈춤 (1e7 N/m)에 세게 부딪힘 | 유입 0.05 kg/s | 해결 |

## 질문

없음.
