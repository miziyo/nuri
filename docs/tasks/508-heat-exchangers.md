# 508 열교환기 (Heat Exchangers)

Simscape Fluids의 Heat Exchangers 라이브러리 26개 블록 가운데 507 기본 부품으로 조립되는 블록을 만든다.
원본은 모두 보호된 .sscp다. 식과 구조는 PC Simscape 블랙박스 탐침 (2026-12-23)으로 맞췄다.
보호 블록 내부를 여는 길 (simscape.modelInfo 등)은 쓰지 않는다 (2026-12-23 결정).

## 508a: 열교환기·비소산 열교환기 10종

| 블록 | Nuri | 쪽 1 | 쪽 2 | 열전달 |
|---|---|---|---|---|
| Heat Exchanger (G-G) | `HeatExchangerGG` | 기체 인터페이스 | 기체 인터페이스 | E-NTU |
| Heat Exchanger (TL-TL) | `HeatExchangerTLTL` | 열액체 인터페이스 | 열액체 인터페이스 | E-NTU |
| Heat Exchanger (G-TL) | `HeatExchangerGTL` | 기체 인터페이스 | 열액체 인터페이스 | E-NTU |
| Heat Exchanger (G) | `HeatExchangerG` | 기체 인터페이스 | 열 포트 H2 + 입력 (C2, HC2) | E-NTU |
| Heat Exchanger (TL) | `HeatExchangerTL` | 열액체 인터페이스 | 열 포트 H2 + 입력 (C2, HC2) | E-NTU |
| Specific Dissipation Heat Exchanger (G-G) | `SpecificDissipationHeatExchangerGG` | 비소산 기체 인터페이스 | 비소산 기체 인터페이스 | 비소산 |
| Specific Dissipation Heat Exchanger (TL-TL) | `SpecificDissipationHeatExchangerTLTL` | 비소산 열액체 인터페이스 | 비소산 열액체 인터페이스 | 비소산 |
| Specific Dissipation Heat Exchanger (G-TL) | `SpecificDissipationHeatExchangerGTL` | 비소산 기체 인터페이스 | 비소산 열액체 인터페이스 | 비소산 |
| Specific Dissipation Heat Exchanger (G) | `SpecificDissipationHeatExchangerG` | 비소산 기체 인터페이스 | 열 포트 H2 + 입력 (CP2, M2) | 비소산 |
| Specific Dissipation Heat Exchanger (TL) | `SpecificDissipationHeatExchangerTL` | 비소산 열액체 인터페이스 | 열 포트 H2 + 입력 (CP2, M2) | 비소산 |

### 구조 (PC 탐침)

- 두 유체 블록 = 507 인터페이스 두 개 + 열전달 하나. 인터페이스 i의 출력 (C_i, HC_i) 또는 (CP_i, M_i)가 열전달 입력이고,
  인터페이스 열 포트 H_i가 열전달 포트 H_i에 이어진다. PC가 G-G 블록과 507 부품 조립이 10자리까지 같음을 확인했다.
- 한 유체 블록은 쪽 2가 열 포트 H2 (온도)와 신호 입력이다.
- Simscape 포트: 두 유체 LConn [A1, B1, Q1, Q2], RConn [A2, B2]. 한 유체 LConn [A1, B1, Q1], RConn [H2, C2, HC2] (비소산 [H2, CP2, M2]).
  G-TL은 쪽 1이 기체다. Q_i [W]는 유체 i로 들어가는 열이다.
- 열교환기의 E-NTU 전열 면적 기본값은 쪽마다 0.4 m² (507 E-NTU 블록 기본 0.01 m²와 다름), 오염 계수 1e-4 m²·K/W,
  최소 열전달 계수 1 W/(m²·K), 벽 열저항 0. 비소산 표는 507 기본 8×8 표와 같고 표 행은 쪽 1 (G-TL은 기체) 유량이다.
  (문서의 "G-TL은 표 방향이 반대"는 탐침에서 보이지 않았다: (0.6, 1.7)과 (1.7, 0.6)이 세 블록 모두 같은 표 칸.)
- 평행·대향은 C1·C2의 부호로 정한다 (같은 부호 평행, 다른 부호 대향). 507 E-NTU의 s₁ s₂ 섞기와 같다.
- 비소산 열전달 문턱 ṁ_th (SD_max = min_i c_p,i √(ṁ_i² + ṁ_th²))는 대화 상자에 없고 쪽 1 인터페이스 문턱과 같다
  (G-G·G-TL·G 1e-6, TL-TL·TL 1e-3 kg/s). 쪽 2 (G-TL의 열액체 쪽 포함)에도 같은 값을 쓴다.
- 한 유체: HC2는 h_min = 1 아래로 내려가지 않는다 (HC2 = 0과 0.5가 같은 Q). C2 < 0이면 대향 식. M2 < 0은 |M2|.

### Nuri 구현

한 부품 (`TwoFluidHeatExchanger`, `SingleFluidHeatExchanger`) 안에서 507 인터페이스 부품의 식을 그대로 부른다.
회로망은 신호 연결이 없어서 조립을 한 부품으로 묶었다.

1. 인터페이스 i는 부모 내부 미지수의 연속 구간 (7개)을 쓴다. 열 포트 H_i의 절점 대신 부모 내부 미지수 T_H,i를 둔다.
2. 인터페이스가 H_i 보존식에 더하는 Q_i (유체로 들어가는 열)와 열전달 흐름이 그 행에서 만난다:
   Q_1 + k (T_H,1 − T_H,2) = 0, Q_2 − k (T_H,1 − T_H,2) = 0. 한 유체는 둘째 식이 H2 절점 보존식이다.
3. k [W/K]: 열교환기는 k = ε C̃_min (`entu_conductance`), 비소산은 k = 1000 min(SD, C_max) (`specific_dissipation_conductance`).
   신호는 인터페이스 출력 식 (`component_outputs!`)으로 구한다. ∂k/∂(ṁ_A,i, T_H,i)는 중앙 차분이다.
4. 두 유체는 같은 분야라도 물성이 따로다. 공통 훅 `port_parameter_group(component, port)` (기본 1)를 더해
   쪽 1 포트 (1–4)와 쪽 2 포트 (5–8)를 다른 물성 묶음으로 본다 (예: TL-TL에서 두 액체가 다른 물성 블록을 쓴다).

키워드: 쪽은 `side_1 = (; area_m2=…)` 또는 `side_1_area_m2=…` 꼴 (인터페이스 생성 함수의 키워드), 나머지는 열전달 키워드.
케이스 파일 이름: heat_exchanger_g_g, heat_exchanger_tl_tl, heat_exchanger_g_tl, heat_exchanger_g, heat_exchanger_tl,
specific_dissipation_heat_exchanger_{g_g, tl_tl, g_tl, g, tl}.

### 검증

- 단위 시험 (packages/NuriNetwork/test/lib_fluid_systems/heat_exchangers.jl): 조립 블록 야코비안 차분 비교,
  두 유체 6종·한 유체 4종이 507 부품 (인터페이스 + 열전달 블록, 신호는 고정점 되풀이) 회로와 1e-9 안에서 같은 Q.
- Simscape 비교 (benchmarks/lib_fluid_systems/bench_heat_exchangers.jl): 아래 "결과".

### 결과 (Simscape R2026a 탐침, 정상 상태, Q 상대 오차 최대)

| 블록 | 행 | 최대 | 행 이름 |
|---|---|---|---|
| HX (G-G) | 21 | 6.2e-14 | ṁ₂ 2e-4 |
| HX (TL-TL) | 22 | 3.1e-7 | ṁ₁ 1e-4 |
| HX (G-TL) | 21 | 7.0e-9 | ṁ₂ 2e-4 |
| SD (G-G) | 17 | 8.4e-15 | ṁ₂ 0 |
| SD (TL-TL) | 12 | 2.0e-15 | ṁ₂ 1e-2 |
| SD (G-TL) | 17 | 6.9e-6 | 열액체 ṁ₂ 1e-3 (정상 상태 오차) |
| HX (G) | 14 | 7.9e-15 | HC2 1e4 |
| HX (TL) | 15 | 2.9e-8 | ṁ₁ 1.2e-4 |
| SD (G) | 14 | 9.7e-15 | |
| SD (TL) | 11 | 2.3e-15 | |

행 구성: 평행·대향, 셸 2·3, 직교류 4종, 일반 표, 손실·열전달 방식 (Haaland, Gnielinski, Colburn 표, Darcy·Euler 표),
R_wall 0.01, 오염 0, 역류, 작은 유량. 비소산은 표 안·밖, SD_max 상한, 역류, ṁ 0·1e-4·1e-3·1e-2.
한 유체는 쪽 2 신호 (C2 0·1·1e4·−50, HC2 0·0.5·1e4, CP2 0.2·4.18, M2 0·0.6·1.7·5·−1).

### 알려진 차이·미룸

- 벽 열용량 (wall_thermal_mass = true, 벽 두 마디, mass_wall 1 kg, cp_wall 490 J/(kg·K))은 아직 없다.
- Simscape가 끝내지 못한 행 (비교 자료에 없음): Nusselt 표 기체 쪽 1 (G-G, G-TL), HX (G) 셸 2 (두 번 모두 3000 s 제한에서 Simscape 적분이 멈춤),
  SD TL의 ṁ ≤ 1e-3 (√(ṁ² + ṁ_th²) 상한 때문에 흐르지 않는 쪽에서도 열이 빠져 물 표 범위 273.16 K 아래로 식어 Simscape가 멈춤),
  SD CP2 = 0 (Simscape가 받지 않음). Nuri는 이 경우도 식대로 푼다.
