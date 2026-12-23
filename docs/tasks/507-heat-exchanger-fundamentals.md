# 507 열교환기 기본 부품 6종

## 목표

Simscape Fluids "Heat Exchangers/Fundamental Components"의 6개 블록을 만든다.

- E-NTU Heat Transfer, Specific Dissipation Heat Transfer (열 포트 두 개 사이 열유량, 신호 입력 4개)
- Heat Exchanger Interface (G), (TL), Specific Dissipation Heat Exchanger Interface (G), (TL)
  (유체 한 줄기와 열 포트 H. 출력 신호 2개를 열전달 블록 입력으로 넘긴다)

조립 예: 인터페이스 (TL) 두 개의 출력 (C, HC) → E-NTU 입력 (C1, HC1, C2, HC2), 두 H를 E-NTU의 H1, H2에 잇는다.

## 원본

블록 원본은 모두 보호된 `.sscp`다. 식은 문서와 PC Simscape 블랙박스 탐침 (R2026a, 2026-12-23)으로 찾았다.
보호 블록 내부를 여는 길 (`simscape.modelInfo` 등)은 쓰지 않는다 (2026-12-23 결정).
비교 자료: `benchmarks/data/simscape_lib_fluid_systems_{hx_entu, hx_sd, hxi_g, sdhxi_g, hxi_tl, sdhxi_tl}.csv`.

## 식: 열전달 블록 (`heat_exchanger_heat_transfer.jl`)

둘 다 Q = k (T_H1 − T_H2)이고 k [W/K]는 입력 신호만으로 정한다.

- E-NTU: h_i = max(HC_i, h_min,i), 1/UA = Σ (1/(h_i A_i) + F_i/A_i) + R_w.
  c₀ = 1/Σ 1/(0.1 h_min,i A_i), s_i = tanh(3 C_i/c₀), C̃_i = C_i s_i.
  NTU = UA/(C̃_min + c₀), C_r = (C̃_min + c₀)/(C̃_max + c₀). ε는 배열마다 표준 식 (평행·대향 무게 w = (1 + s₁s₂)/2,
  셸 n개, 직교류 4종, 일반 표 쌍선형 + 가장자리 고정). k = ε C̃_min.
- 비소산: k = 1000 min(SD(|ṁ₁|, |ṁ₂|), min_i c_p,i √(ṁ_i² + ṁ_th²)) (SD 표 kW/K, c_p 입력 kJ/(kg·K)).

## 식: 인터페이스 (`heat_exchanger_interface_gas.jl`, `heat_exchanger_interface_tl.jl`)

노드 I (부피 V, 상태 p_I, T_I) 하나와 포트 A, B, H.

- 질량·에너지: dM/dt = ṁ_A + ṁ_B, dU/dt = Φ_A + Φ_B + Q_H (압축성 있음).
- 압력 손실은 반씩 자기 포트 유량에: p_X − p_I = Δp(ṁ_X)/2.
  - 열교환기: 손실 계수, Haaland, Darcy 표, Euler 표. 층류·난류 이음 w = 3x² − 2x³ (Re_lam 2000, Re_tur 4000).
    밀도 ρ_I, 점성 μ_I = μ(T_I, p_I). Pipe (G)의 속도 변화 항은 없다.
  - 비소산: Δp = sign(ṁ) Δp_tab(|ṁ|) ρ_ref/ρ_in, ρ_in = s ρ(T_A, p_A) + (1 − s) ρ(T_B, p_B) (끝 구간 선형 연장).
- 포트 대류: G는 `gas_port_convection` (Mach_rev 0.001, 안쪽 ht_I = h_I + (ṁ/(S ρ_I))²/2),
  TL은 `evaluate_port_convection!` (G = k_cv S/L, L = √(4S/π)). Simscape 탐침으로 같은 꼴을 확인했다.
- 열 포트 온도: T_H = s T_A + (1 − s) T_B, s = (1 + tanh(3 ṁ_A/ṁ_th))/2.
  ṁ_th: HX (G) 1e-4, SD (G) 1e-6, SD (TL) 1e-3 (매개변수), HX (TL) 2 μ_I S/D_h (Re = 2, 숨은 값).
- 출력 물성은 x̄ = (x(T_H, p_I) + x(T_I, p_I))/2.
  - 열교환기: C = ṁ_A c̄_p [W/K], HC [W/(m²·K)]. 상수, Gnielinski (숨은 거칠기 ε/D = 1e-4),
    Colburn 표 Nu = j(Re) Re* Pr^(1/3), Nusselt 표 Nu(Re, Pr) (표 밖은 끝값), Re* = √(Re² + 100), D_ht = 4 S L/S_H.
  - 비소산: CP = c̄_p/1000 [kJ/(kg·K)], M = ṁ_A [kg/s].

## 비교 회로 (중요)

Simscape 탐침 회로의 저장조 (G, TL)와 유량원 면적은 100 m²다. 기본 0.01 m²로 두면 저장조 쪽 역류 문턱이 커서
포트 마디 온도가 인터페이스 안쪽 온도로 끌려가 T_H가 수십 K 틀린다. 열액체 비교는 Nuri 물 표 (IF97, 공기 0)를
Simscape Thermal Liquid Settings에 넣고 돌렸다 (Simscape 기본 물 표는 c_p가 5e-4 다르다).
Nuri 벤치마크는 노드 상태를 기록값에 두고 시작 시각의 대수 해를 비교한다 (정상 상태를 다시 적분하지 않는다).

## 결과

(bench_heat_exchanger_heat_transfer, bench_heat_exchanger_interfaces, 상대 오차 최대)

| 블록 | 결과 |
|---|---|
| E-NTU Heat Transfer | Q 2.8e-14 |
| Specific Dissipation Heat Transfer | Q 5.0e-15 |
| Heat Exchanger Interface (G) | C·HC·ṁ 3.2e-6, T_H 4.8e-9 K (작은 유량 행 1.1e-4, 3.1e-4 K); 낮은 Re 표 HC 4.6e-15 |
| Specific Dissipation HX Interface (G) | M·ṁ 4.7e-10, T_H 4.5e-13 K (작은 유량 행 1.3e-6, 3.7e-6 K) |
| Heat Exchanger Interface (TL) | C·HC·ṁ 9.1e-6, T_H 7.9e-11 K (작은 유량 행 3.0e-3, 8.8e-3 K) |
| Specific Dissipation HX Interface (TL) | M·ṁ 1.0e-10, CP 1.1e-6, T_H 2.0e-11 K (작은 유량 행 3.0e-4, 1.0e-3 K) |

## 알려진 차이와 남은 일

- 아주 작은 유량 행 (|ṁ| ≤ 1e-4 kg/s G, ≤ 3e-4 kg/s TL): 압력 차가 1e-5 Pa 꼴이라 기록 자릿수와 Simscape 정상 상태
  오차가 유량 오차를 정한다. 벤치는 이 행에 따로 넓은 한계를 둔다.
- E-NTU 벽 열용량, 압축성 없음 (TL `dynamic_compressibility = false`), 비소산 인터페이스의 ṁ ≈ 0 근처 s 정의는 탐침하지 않았다.
- HX (TL)의 숨은 문턱 2 μ_I S/D_h는 ṁ = ±1e-5 두 행으로 0.3%까지 확인했다.
