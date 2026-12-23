# 505 유체 망 인터페이스 (Fluid Network Interfaces)

## 목표

서로 다른 유체 분야의 두 망을 잇는 Simscape Fluids 인터페이스 블록 5종을 만든다:
Interface (TL-IL), Interface (2P-TL), Interface (2P-G), Interface (G-MA), Interface (2P-MA).
파일은 `packages/NuriNetwork/src/lib_fluid_systems/fluid_interfaces.jl`이다.

## 원본

Simscape Fluids R2026a의 평문 원본 (+fluids/+interfaces)을 PC에서 읽고 요약했다 (2026-12-23). 원본은 커밋하지 않는다.
대화 상자 이름도 PC MATLAB에서 확인했다. 라이브러리 경로는 `SimscapeFluids_lib/Fluid Network Interfaces/Interface (…)`다.

## 식

### 압축성 인터페이스 (2P-TL, 2P-G, G-MA, 2P-MA)

왼쪽 포트 L, 오른쪽 포트 R. 절점 상태만 쓴다 (풍상 처리 없음).

- 질량: ṁ_L + ṁ_R = 0 (ṁ = ṁ_L, 왼쪽 망에서 들어가는 방향이 양).
- 압력: p_L = p_R (절대압). 온도: T_L = T_R (절점 온도).
- 에너지: Φ_L + Φ_R = ṁ (ht_L − ht_R), ht = h + v|v| (ṁ/S)²/2.
  - TL: h = u(T, p) + p/ρ, v = 1/ρ. G: h = h(T), v = 1/ρ(T, p). MA: h = h(T, x_w), v = R(x_w) T/p (절점 x_w).
  - 2P: T = T(ũ, p) (표), h = u + p v, v = v(ũ, p). 2P-MA는 증기 표 행만 쓴다: T는 ũ_v = (u − u_max)/(u_max − u_sat,v) + 2,
    v는 절점의 ũ로 읽는다 (원본 그대로. 과열 증기에서는 두 값이 같다).
- 습공기 수증기 (G-MA, 2P-MA): ṁ_MA = −ṁ (습공기 망에서 들어가는 방향),
  ṁ_w − (M_w + ṁ_MA)/2 · x_w + (M_w − ṁ_MA)/2 · x_w,I = 0, M_w = √(ṁ_MA² + 4G_w²), G_w = D_w ρ_a,atm S/L, L = √(4S/π).
  계면 습도 x_w,I는 습공기 저장조와 같은 함수 (`moist_air_specific_humidity`)로 (p, T)에서 계산한다 (지정 5가지, 입력 선택, RH_ws).
- 내부 미지수 시작값은 0이다.

### Interface (TL-IL)

- 오른쪽은 IL (기본) 또는 H (`interface_domain=:H`). IL: ṁ_TL + ṁ_IL = 0, p_TL = p_IL. H: ṁ_TL + ρ_H q_H = 0, p_TL = p_H + p_atm.
- 계면 온도 T_I: 상수 (열액체 물성 범위 안이어야 함) 또는 입력 (범위로 자름).
- TL 에너지는 열액체 포트 대류 (부품 안 u_I = u(T_I, p_TL), 단면적 area_m2)가 정한다. IL, H 쪽에는 에너지 식이 없다.

## 매개변수 이름 (Simscape → Nuri)

| Simscape | Nuri |
|---|---|
| interface_domain_spec (TL_IL 1, TL_H 2) | interface_domain (:IL, :H) |
| temperature_spec (constant, controlled) | temperature_spec (:constant, :controlled) |
| T_interface (293.15 K) | interface_temperature_K |
| area_TL, area (0.01 m²) | area_m2 |
| humidity_spec (1 RH, 2 x_w, 3 y_w, 4 HR, 5 Tw), RH 0.5, x_w 0.01, y_w 0.01, HR 0.01, Tw 287 K | humidity_spec, humidity_value (지정별 기본값) |
| humidity_input (W/Tw 입력) | humidity_input |
| RH_ws (1) | saturation_humidity |

## 구현하지 않은 것

- 2P 쪽 상태 검사 (2P-TL은 과냉 액체, 2P-G·2P-MA는 과열 증기인지 오류 또는 경고): Newton 반복 중 잠시 벗어날 수 있어 넣지 않았다.
- 미량 기체 (trace gas)와 물방울 (droplets) 입력과 매개변수: Nuri 습공기 분야에 없다.
- 미리 정한 물성 블록 (Isothermal Liquid Predefined Properties, Thermal Liquid Properties, Two-Phase Fluid Predefined Properties)은 다음 묶음 505b다.

## 합격 기준

- 해석 야코비안 = 중심 차분 (5종, 정방향·역방향·작은 유량, 입력 변형 포함).
- 독립 기준해 I1–I5 (`benchmarks/lib_fluid_systems/bench_fluid_interfaces.jl`)와 한계 안에서 맞는다.
- Simscape 기록 스크립트 `simscape_lib_fluid_systems_fluid_interfaces.m`를 PC 큐에 올린다.
