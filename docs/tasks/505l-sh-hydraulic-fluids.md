# 505l SH Hydraulic Fluid 공개 물성 표

작업 폴더: lib_fluid_systems. 코드: `packages/NuriNetwork/src/lib_fluid_systems/sh_fluid_properties.jl`.

## 목적

Simscape Hydraulic Fluid 블록은 유체 24가지의 온도 표에서 ρ(T), ν(T), β(T)를 읽는다. 그 표는 MathWorks 자료라
공개 저장소에 넣을 수 없다. 사용자 결정 (2026-12-24): 공개 자료로 표를 새로 만든다.
그래서 값은 Simscape와 다르다. 차이는 PC의 비교 스크립트가 유체마다 상대 차이로만 알려 준다.

## 사용

- `sh_fluid_names()`: 유체 이름 24개 (순서는 Simscape `SelFluid` 번호).
- `sh_fluid_properties(fluid; temperature_C=60)`: `(density_kg_m3, kinematic_viscosity_m2_s, bulk_modulus_Pa)`.
- `HydraulicFluidSH(; fluid=1, temperature_C=60, ...)`: 표의 값으로 `CustomHydraulicFluid`를 만든다.
  `density_kg_m3`, `kinematic_viscosity_m2_s`, `bulk_modulus_Pa`를 주면 그 값이 표 값을 대신한다.
- 케이스 파일: `type = "hydraulic_fluid_sh"`, 키 `fluid`, `temperature_C` (나머지 키는 그대로).

## 식

1. 밀도: 한 온도의 측정 밀도에서 60 °F 밀도 ρ60을 찾고, API MPMS 11.1 (ASTM D1250, 1980)의 팽창 식을 쓴다.
   ρ(T) = ρ60 exp(−α ΔT (1 + 0.8 α ΔT)), α = K0/ρ60² + K1/ρ60, ΔT는 60 °F에서 잰 °F.
   제품 묶음의 (K0, K1): 윤활유 (0, 0.34878), 휘발유 (192.4571, 0.2438), 경유 (103.8720, 0.2701), 제트 연료 (330.3010, 0).
2. 점성: 측정점 사이를 ASTM D341 Walther 식 (log log Z와 log T의 직선)으로 잇는다.
   Z = ν + 0.7 + exp(−1.47 − 1.84ν − 0.51ν²) (ν는 cSt). 측정점 밖은 끝 구간의 직선을 늘인다.
   D341의 역함수는 근사 (차이 ~3e-4)라 Newton 3번으로 앞 식에 맞춘다. 측정점은 1e-15 안에서 그대로 돌려준다.
3. 체적 탄성 계수: β(T) = β_ref exp(−0.0055 (T − T_ref)). 0.0055 1/K는 추정이다.
4. 물 (24): IAPWS-95 (CoolProp 8.1.0)의 5 K 표, 0.01–250 °C. 100 °C 위는 포화 압력 + 1 kPa의 액체. β는 등온 값이다.
   점성은 log ν, 밀도와 β는 값을 직선으로 잇는다.
5. 물-글리콜 (23): CoolProp `INCOMP::MEG-40%` (질량 40 % 에틸렌 글리콜)의 5 K 표, −20–100 °C.
   β는 물 (IAPWS-95)과 글리콜 (2.8 GPa, 추정)을 부피 비율 0.374로 섞는다: 1/β = 0.626/β_w + 0.374/β_g.
6. 표는 `benchmarks/lib_fluid_systems/sh_fluid_coolprop_tables.py`가 만든다.

## 출처 (유체마다)

"추정"은 그 유체의 공개 값을 찾지 못해 비슷한 유체의 값을 쓴 것이다. Simscape와 가장 다를 곳이다.

| 번호 | 유체 | 밀도 | 점성 측정점 (°C: cSt) | β | 자료 |
|---|---|---|---|---|---|
| 1 | Skydrol LD-4 | 1008.0 kg/m³ (25 °C) | −54: 1164, 38: 11.10, 99: 3.91 | 231000 psi (BMS3-11, 38 °C로 둠) | [Eastman Skydrol 자료](https://www.eastman.com/Literature_Center/E/EASAF7870.pdf) |
| 2 | Skydrol 500B-4 | 1053.2 (25 °C) | −54: 2678, 38: 11.67, 99: 3.84 | 242000 psi | 같은 자료 |
| 3 | Skydrol-5 | 973.7 (25 °C) | −54: 2085, 38: 9.23, 99: 3.13 | 210000 psi | 같은 자료 |
| 4 | HyJet-4A | SG 0.996 (25/25 °C) → 993.1 | −53.9: 1320, −26.1: 130, 37.8: 10.6, 98.9: 3.6, 127.6: 2.6 | 210000 psi (등온 할선, 37.8 °C, 3000 psi) | [HyJet IV-A plus 자료](https://exxonmobil.com/en-CA/Aviation/pds/gl-xx-HyJet-IV-A-Plus) |
| 5 | MIL-F-83282 | RD 0.850 (15.6 °C) | −40: 2098, 40: 14.33, 100: 3.53, 205: 1.07 | 1.5 GPa (40 °C, 추정) | [AeroShell Fluid 31](https://www.aircraftspruce.com/catalog/pdf/aeroshell-book-6hydraulics.pdf) |
| 6 | MIL-F-5606 | RD 0.874 | −54: 1450, −40: 384, 40: 15.68, 100: 6.13 | 1.5 GPa (추정) | AeroShell Fluid 41 (미국 생산), 같은 자료 |
| 7 | MIL-F-87257 | RD 0.838 | −54: 1945, −40: 440, 40: 6.80, 100: 2.12 | 1.5 GPa (추정) | AeroShell Fluid 51, 같은 자료 |
| 8 | Oil-10W | SG 0.882 (60 °F) | 40: 44.0, 100: 7.2 | 1.5 GPa (추정) | [SPX 단일 등급 엔진유 SAE 10W](https://global-uploads.webflow.com/5e20e3f684fda680fd838ac4/5edaa9877f70cb55654cc563_SPX%20HEAVY%20DUTY%20MONOGRADE%20ENGINE%20OIL_PDS_06.05.20.pdf) |
| 9 | Oil-30W | SG 0.884 | 40: 98.0, 100: 11.0 | 1.5 GPa (추정) | 같은 자료, SAE 30 |
| 10 | Oil-50W | SG 0.888 | 40: 190, 100: 17.0 | 1.5 GPa (추정) | 같은 자료, SAE 50 |
| 11 | Oil SAE-30 | SG 0.873 | 40: 88.4, 100: 11.1 | 1.5 GPa (추정) | [Lucas Motor Oil 30 wt](https://www.lucasoil.com/pdf/07_MotorOil_30wtPlus_PDS.pdf) |
| 12 | Oil SAE-50 | 901 (15 °C) | 40: 214, 100: 19.6 | 1.5 GPa (추정) | [Mobil Monogrado 50](https://www.mobil.com/en-bm/passenger-vehicle-lube/pds/as-xx-mobil-monogrado-series) |
| 13 | ATF (Dexron III) | 846 (20 °C) | 40: 33.4, 100: 7.2 | 1.5 GPa (추정) | [Motul Dexron III](https://azupim01.motul.com/media/motulData/DO/base/dexron_iii_en.pdf) |
| 14 | ISO VG 22 | 866 (15 °C) | 0: 180, 40: 22, 100: 4.3 | 1.5 GPa (추정) | [Shell Tellus S2 M](https://www.yumpu.com/en/document/view/24927613/shell-tellus-s2-m) |
| 15 | ISO VG 32 | 875 | 0: 338, 40: 32, 100: 5.4 | 1.5 GPa (추정) | 같은 자료 |
| 16 | ISO VG 46 | 879 | 0: 580, 40: 46, 100: 6.7 | 1.5 GPa (추정) | 같은 자료 |
| 17 | DOT 3 | 1035 (20 °C, 자료 범위 1010–1060의 가운데) | −40: 1270, 100: 2.23 | 1.9 GPa (추정) | [Penrite DOT 3](https://www.penriteoil.com.au/assets/pis_pdfs/DOT%203%20BRAKE%20FLUID.pdf) |
| 18 | DOT 4 | 1070 (20 °C) | −40: 1288, 100: 2.1 | 1.9 GPa (추정) | 밀도 [Castrol DOT 4](https://cdn.shopify.com/s/files/1/0623/1326/7245/files/Castrol_Brake_Fluid_DOT_4_PDS_Data_Sheet.pdf), 점성 [Motul DOT 4](https://azupim01.motul.com/media/motulData/DO/base/27300_en.pdf) |
| 19 | DOT 5 (실리콘) | 955 (20 °C) | −40: 266, 100: 14.2 | 1.0 GPa (추정) | 밀도 [Penrite Silicone](https://www.penriteoil.com.au/assets/pis_pdfs/SILICONE%20BRAKE%20FLUID.pdf), 점성 [Bel-Ray DOT 5](https://www.belray.com/wp-content/uploads/2019/02/BR-DOT-5-Silicone-Brake-Fluid-PDS-23Nov2021.pdf) |
| 20 | Gasoline | 751 (20 °C) | 20: 0.704, 50: 0.513, 100: 0.330, 150: 0.248, 200: 0.195 | 1.0 GPa (추정) | [Engineering ToolBox](https://www.engineeringtoolbox.com/gasoline-density-specific-heat-dynamic-kinematic-viscosity-thermal-conductivity-vs-temperature-d_2224.html) |
| 21 | Diesel fuel | 834.6 (25 °C) | 25: 3.493, 40: 2.544, 50: 2.112, 60: 1.790, 70: 1.540 (η/ρ) | 1.4 GPa (추정) | ULSD, ["Effect of Composition, Temperature, and Pressure on the Viscosities and Densities of Three Diesel Fuels"](https://openaccess.city.ac.uk/id/eprint/23057/) 표 3 |
| 22 | Jet fuel | 785.7 (−20 °C) | −20: 3.45, −30: 4.49, −40: 6.21, −50: 9.46, −56: 12.93 | 1.25 GPa (추정) | Jet A-1 JF1411, [Anton Paar Wiki](https://wiki.anton-paar.com/en/aviation-fuels/) |
| 23 | Water-Glycol 60/40 | CoolProp MEG-40% | 같은 표 | 물과 글리콜 섞기 (글리콜 추정) | [CoolProp](http://www.coolprop.org/) |
| 24 | Water | IAPWS-95 (CoolProp) | 같은 표 | 등온 (IAPWS-95) | 같은 자료 |

SG, RD는 같은 온도 물에 대한 비다. 물 밀도 999.01 (15.56 °C), 997.05 (25 °C) kg/m³를 곱했다.

## 확인

- 측정점은 그대로 돌려준다 (Walther 잇기 1e-15, 밀도 고정점 반복 0).
- API 경유 묶음 식과 따로 잰 ULSD 밀도 (40–70 °C 4점)의 차이는 0.17 % 안이다.
- Simscape와의 차이: PC 큐 `simscape_lib_fluid_systems_sh_fluids_505l()`가
  `benchmarks/data/simscape_lib_fluid_systems_sh_fluids_505l.csv`에 유체마다 최대·중앙 상대 차이만 쓴다.
  Nuri 값은 `benchmarks/lib_fluid_systems/sh_fluid_table_505l.jl`이 `benchmarks/data/nuri_sh_fluid_properties_505l.csv`로 쓴다.

## 한계

- 온도 범위: 아래 한계는 Simscape 블록의 범위, 위 한계는 250 °C. 물-글리콜은 CoolProp 범위 (−20–100 °C)다.
- 측정점 밖 (특히 연료의 높은 온도, 엔진유의 낮은 온도)은 Walther 직선을 늘인 값이다.
- 석유 제품이 아닌 유체 (인산 에스터, 글리콜 브레이크 액, 실리콘)의 팽창도 윤활유 묶음 식으로 추정했다.
- 체적 탄성 계수는 Skydrol, HyJet, 물만 자료가 있다. 나머지는 추정이다.
- 같은 이름의 유체도 제품마다 다르다. 위 제품은 공개 자료가 있는 대표 제품이다.
