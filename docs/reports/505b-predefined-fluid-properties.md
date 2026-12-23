# 505b 보고서

## 구현한 것

- `packages/NuriNetwork/src/lib_fluid_systems/predefined_fluid_properties.jl`: TwoPhaseFluidPredefinedProperties2P, ThermalLiquidPropertiesTL,
  IsothermalLiquidPredefinedPropertiesIL, two_phase_predefined_fluid, water_thermal_liquid_predefined, water_isothermal_liquid.
- `packages/NuriNetwork/src/lib_fluid_systems/predefined_fluids/`: 냉매 12종 표 (CSV)와 생성 스크립트 (Python, CoolProp).
- `packages/NuriNetwork/test/lib_fluid_systems/predefined_fluid_properties.jl`: 표 검사와 회로 전파 시험.

## 테스트 결과

- 단위 시험 50개 통과. 포화 T 보간 오차 최대 0.094 K (압력 로그 60열).

## 명세와 다른 점

- 유체 범위를 줄였다 (작업 문서 "아직 없는 것").

## 겪은 문제

| 문제 | 원인 | 해결 방법 | 상태 |
|---|---|---|---|
| Simscape 자료를 쓸 수 없음 | 블록과 자료가 MathWorks 보호 파일, 저장소는 공개 | CoolProp (MIT)과 IAPWS로 다시 만듦 | 우회 |
| R1234yf 표 생성 실패 (u_sat,l < u_min) | CoolProp과 REFPROP의 기준 상태 차이로 Simscape u_min 140 kJ/kg이 포화선 위 | 포화선과 가까우면 40 kJ/kg 여유 | 해결 |
| R22, R32 일부 점 수송 물성 실패 | CoolProp 대응 상태 풀이 실패 | 같은 압력 열의 이웃 값으로 채움 | 받아들임 |

## 질문

없음.
