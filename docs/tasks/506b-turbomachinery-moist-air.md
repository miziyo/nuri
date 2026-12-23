# 506b 습공기 터보 기계 (MA)

## 목표

Compressor (MA), Turbine (MA), Fan (MA), Positive-Displacement Compressor (MA), Ejector (MA)를 만든다.
G 블록 (506, `turbomachinery_gas.jl`, `turbomachinery_ejector.jl`)의 식을 습공기 혼합 물성으로 돌려 쓴다.

## 원본

블록 원본은 암호화 `.sscp`라 읽을 수 없다. 습도 보정 식은 PC Simscape 탐침으로 찾았다 (2026-12-23).
비교 자료: `benchmarks/data/simscape_lib_fluid_systems_ma_*.csv` (Nuri 기본 습공기 표를 Simscape에 넣고 돌린 값, 저장조 RH 0.5).
단위: p MPa (팬 p_diff Pa), Phi·일률 kW (팬 일률 W). `case_args`는 공백 구분 (압축기·팬 "N ṁ", 터빈 "N p_A T_A",
용적형 "N p_A T_A p_B", 이젝터 "p_A p_S p_B").

## 구조

- `MoistAirTurbomachine{M}`: G 기계 (CompressorG 등)와 습공기 물성을 감싼다. 별칭 CompressorMA, TurbineMA, FanMA,
  PositiveDisplacementCompressorMA (키워드는 G와 같다).
- 포트 (A, B 습공기 셋씩, R, C 축). 내부 미지수 7개 (ṁ, Φ_A, Φ_B, ṁ_w, ht_in, x_w,I, T_2).
  수증기 유량 ṁ_w와 안쪽 습도 x_w,I는 습공기 포트 대류 (`moist_air_port_convection`)가 정한다.
- `EjectorMA`: 포트 A (1차), B (출구), S (2차). 내부 10개 (ṁ_A, ṁ_S, p_m, Φ_A, Φ_B, Φ_S, ht_I, ṁ_w,A, ṁ_w,S, x_w,I).

## 식 (PC 탐침으로 확인)

- 보정 온도비: θ = (T_A / 288.15)(R_m / R_a)(γ_a(288.15) / γ_m(T_A)). T_A, p_A는 포트 A 절점 값 (G는 정압 T_in).
  보정 속도 N_c = N / √θ, 보정 유량 ṁ_c = ṁ √θ / (p_A / p_ref).
- c_p,m: 표 마디의 중앙 차분 c_p를 선형 보간하고 질량 분율로 섞는다.
- 등엔트로피 일: 혼합 엔트로피 적분 φ_m(T_2s) = φ_m(T_A) + R_m ln(p_B / p_A)를 T_2s로 거꾸로 푼다 (구간마다 선형).
  Δh_t,s = h_m(T_2s) − h_m(T_A) + 운동 에너지 차이.
- 팬·용적형 밀도: p_A / (R_m T_A) (절점).
- 용적형 폴리트로픽 일 = h_m(T_A pr^((n−1)/n)) − h_m(T_A) + 운동. 등엔트로피 방식의 C는 공칭 입구 (RH 0.5, 293.15 K,
  101325 Pa)에서 정한다 (기본값 C = 0.030210).
- 이젝터: γ 하나를 두 입구 흐름을 섞은 상태로 정한다. T_mix = (ṁ_A⁺ T_A + ṁ_S⁺ T_S) / (ṁ_A⁺ + ṁ_S⁺),
  x_mix = x_w,I, γ = c_p,m(T_mix, x_mix) / (c_p,m − R_m(x_mix)). 노즐 밀도와 속도는 흐름마다 자기 R_m(x_w)을 쓴다.
  흐름마다 다른 γ를 쓰면 ṁ_A가 +1e-4 어긋난다.

## 결과 (bench_turbomachinery_moist_air, 상대 오차 최대)

| 블록 | 결과 |
|---|---|
| Compressor (MA) | p_B 9.3e-12, T_B 2.2e-12, τ 7.4e-12 (정확한 지도·효율 꼴, 예전 κ 꼴은 1.6e-4) |
| Turbine (MA) | ṁ 7.5e-15, τ 7.0e-15 |
| Fan (MA) | p_B 2.7e-13, T_B 1.2e-12, τ 8.7e-12 |
| PD Compressor (MA) | 폴리트로픽 ṁ 4.5e-9, 등엔트로피 ṁ 8.0e-9, τ 3.0e-10 |
| Ejector (MA) | ṁ_A 3.0e-7, ṁ_S 1.5e-5 (r → 1 근처 g(1 − r) 꼴 차이, PC 탐침도 1e-5) |

## 알려진 차이와 남은 일

- Turbine (MA) 응결 모델 (`ma_turbine_condensation.csv` 자료 있음)은 만들지 않았다. 지금은 응결 없는 터빈뿐이다.
- 이젝터 전환 구간은 506 G와 같은 차이다 (docs/tasks/506-turbomachinery-gas.md).
- 이젝터 2차 역류 (ṁ_S < 0) 점은 MA로 탐침하지 않았다. 혼합 상태 가중에는 ṁ_S⁺를 쓴다.
