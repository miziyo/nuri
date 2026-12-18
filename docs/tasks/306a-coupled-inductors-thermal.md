# 306a Electrical 결합 인덕터와 열 모델

| Simscape 블록 | Nuri | 식 |
|---|---|---|
| Mutual Inductor (Passive/Transformers) | `EEMutualInductor` (합성: 직렬 `Resistor`, Foundation `MutualInductor`, 병렬 `Resistor`) | v₁ = L₁ di_L1/dt + M di_L2/dt + R₁ i_L1, i_L1 = i₁ − G₁ v₁, M = k√(L₁L₂) |
| Three-Winding Mutual Inductor | `ThreeWindingMutualInductor` | V = 𝐋 dI/dt, M_ij = K_ij √(L_i L_j), 𝐋 양의 정부호 |
| Thermal Resistor (Passive/Thermal) | `EEThermalResistor` (= `ThermalResistance`) | Q = ΔT / R |
| Cauer Thermal Model | `CauerThermalModel` (합성: `ThermalMass`, `ThermalResistance` 사다리) | C_k dT_k/dt = Q_{k−1} − Q_k, Q_k = (T_k − T_{k+1})/R_k, C_k = τ_k/R_k |
| Foster Thermal Model | `FosterThermalModel` | T_A − T_B = Σ ΔT_k, C_k dΔT_k/dt = Q − ΔT_k/R_k |
| Heatsink | `Heatsink` | m c dT_C/dt = Q_C − Q_diss, Q_diss = h A Eff/100 ΔT (사각 핀: 자연·강제 대류 상관식, 핀 효율 tanh(mH)/(mH)), 데이터시트 Q(ΔT[, v]), 표 h(ΔT[, v])·Eff(h) |

## 식의 출처와 가정

MathWorks 문서 (ee_lib 원본은 암호화 .sscp). 가정:
- Cauer: 열용량은 각 원소의 A 쪽 마디에 있다 (마디 1 = 포트 A). 처음 온도 기본값은 298.15 K.
- Foster: 정상 상태에서 시작 (Simscape 기본값)은 지원하지 않는다. 처음 온도차 기본값은 0이다.
- Heatsink 표: Q_TLU는 (0, 0) 점을 더하고 ΔT 방향 범위 밖은 직선 연장, ΔT < 0은 −Q(|ΔT|). h_TLU, eff_TLU와 v 방향은 끝 값으로 자른다.
  방열판 온도는 C 마디 온도와 같다. 사각 핀 기본값은 50 K에서 44.53 W로 데이터시트 표 44.5 W와 맞는다 (강제 2 m/s: 127.5 W, 표 125.9 W).
- Three-Winding Mutual Inductor에는 문서대로 직렬 저항과 병렬 컨덕턴스가 없다. "Perfect coupling" 선택지는 없다.
- 공차, 동작 한계, 고장 선택지는 없다.

## 시험 모델 (`benchmarks/lib_electrical/coupled_thermal_fixtures.jl`)

H1 Mutual Inductor 기본값 + 10 Ω 부하, H2 Three-Winding 세 부하, H3 Cauer 기본값 (100 W), H4 Foster 기본값 (100 W),
H5 Heatsink 사각 핀 (30 W), H6 데이터시트 강제 대류 (v 사인), H7 표 자연 대류.

## 합격 기준

- DOPRI5와 BDF의 결과가 기준해 (DOPRI5 rtol 1e-12)와 상대 오차 1e-8 안에 든다. 열 모델은 온도 상승으로 재고 rtol 1e-12로 푼다.
