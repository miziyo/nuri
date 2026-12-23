# 505b 미리 정한 유체 물성 블록 (IL, TL, 2P)

## 목표

Isothermal Liquid Predefined Properties (IL), Thermal Liquid Properties (TL), Two-Phase Fluid Predefined Properties (2P)를 만든다.
파일은 `packages/NuriNetwork/src/lib_fluid_systems/predefined_fluid_properties.jl`과 자료 폴더 `predefined_fluids/`다.

## 원본 조사 (PC, 2026-12-23)

- 세 블록 모두 암호화 `.sscp`다. 포트는 물성 포트 하나 (RConn 1)다.
- 자료: IL·TL은 유체별 보호 함수 (`+fluids_functions/<이름>Properties.p`), 2P는 유체별 `.mat` 표 (REFPROP 10 출처, 액체·증기 25행 × 압력 100열).
  MathWorks 자료는 공개 저장소에 넣을 수 없어 독립 출처로 다시 만든다.
- 유체 목록: IL 29종 (물, 해수, 글리콜, 글리세롤, 연료, 기름, 유압유, 브레이크액 등), TL 8종 (물, 해수, EG, PG, 글리세롤, Jet-A, 디젤, SAE 5W-30),
  2P 14종 (Ammonia, CarbonDioxide, Isobutane, Propane, Water, R1233zdE, R1234yf, R134a, R22, R32, R404A, R407C, R410A, R454B).
- 매개변수 (Simscape): IL fluid_list, T (293.15 K), p_atm, 섞인 공기 (air_fraction 0.005, polytropic_index, rho_g_atm, air_dissolution_model, p_crit), 농도와 β, p_min.
  TL fluid_list, T_atm, p_atm, 섞인 공기 (air_fraction, R_air, air_dissolution_model, p_crit), 농도. 2P fluid, p_atm, q_rev (0.01 Pa).

## 이번에 만든 것

- 2P: 물은 Nuri IAPWS-IF97 표 (기본 2상 물성과 같음). 냉매 12종은 CoolProp 8.1.0 (MIT 허가, HEOS)으로 만든 표
  (`predefined_fluids/two_phase_<유체>.csv`, 생성 스크립트 `generate_two_phase_tables.py`).
  격자: 액체·증기 25행, 압력 로그 60열, p ≤ 0.9 p_crit (Nuri는 아임계 표만 다룬다). u 범위는 Simscape 범위를 따르되 상태식 범위 안으로 좁힌다.
  R22, R32는 높은 온도의 일부 점 (186, 89개)에서 CoolProp 수송 물성이 풀리지 않아 같은 압력의 이웃 값으로 채웠다.
- TL: 물 (IAPWS-IF97, 기본 열액체 물성과 같은 격자). 대기 상태와 섞인 공기 매개변수를 받는다.
- IL: 물, 온도 T에서 ρ, β = 1/κ_T, ν (IAPWS). 체적 탄성 계수는 상수 모델.
- 블록은 기존 물성 부품 (`TwoPhaseFluidProperties2P`, `ThermalLiquidSettingsTL`, `IsothermalLiquidPropertiesIL`)을 돌려주는 함수다.

## 아직 없는 것

- R454B (혼합 냉매, CoolProp 순물질 목록에 없음).
- 해수, 글리콜 수용액, 글리세롤 (CoolProp 비압축 유체 MITSW, MEG/AEG, MPG/APG, MGL로 만들 수 있다. 압력 의존 ρ·β 꼴은 Simscape 확인이 필요).
- 연료, 기름, 유압유, 브레이크액, 휘발유 (Simscape 문서가 "근사"라고만 해서 독립 출처가 없다).
- Simscape 범위 검사 (properties_range_check).

## Simscape와의 차이 (예상)

- 2P: REFPROP과 CoolProp 차이, 압력 격자 (Simscape 100열, Nuri 60열), Simscape는 초임계 행까지 있음.
  물 T_sat(0.1 MPa): Simscape 표 372.729 K, IAPWS 372.756 K.
- TL·IL 물: Simscape 표가 거칠어 (28 × 27) IAPWS와 ν가 약 2% 다르다 (293.15 K 1.0224e-6 대 1.0034e-6).

## 합격 기준

- 냉매 12종의 포화 T, u_sat,l, u_sat,v가 격자 사이 압력 (≈ 0.3 p_crit)에서 CoolProp 값과 맞는다 (T 0.2 K, u 상대 2e-3).
- IL 물 293.15 K의 ρ, μ가 IAPWS-95 값과 맞는다.
- 회로에 물성이 전파된다 (R134a 저장조 → 저항 → 저장조).
