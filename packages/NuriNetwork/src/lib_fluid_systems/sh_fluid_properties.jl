# SH Hydraulic Fluid 유체 24가지의 공개 물성 (505l).
# 출처와 추정은 docs/tasks/505l-sh-hydraulic-fluids.md에 있다. MathWorks 물성 표는 쓰지 않았다.

# psi를 Pa로 바꾸는 값
const SH_FLUID_PSI_PA = 6894.757293168

# 자료가 없는 유체의 체적 탄성 계수 온도 계수 (1/K, 추정)
const SH_FLUID_BULK_TEMPERATURE_COEFFICIENT = 0.0055

# Simscape와 같은 온도 위 한계 (°C)
const SH_FLUID_MAXIMUM_TEMPERATURE_C = 250.0

"""
    sh_fluid_names()

SH Hydraulic Fluid의 유체 이름 24개다. 순서는 Simscape `SelFluid` 번호 (1–24)와 같다.
"""
function sh_fluid_names()
    return ("Skydrol LD-4", "Skydrol 500B-4", "Skydrol-5", "HyJet-4A", "MIL-F-83282", "MIL-F-5606", "MIL-F-87257",
        "Oil-10W", "Oil-30W", "Oil-50W", "Oil SAE-30", "Oil SAE-50", "Transmission fluid ATF (Dexron III)",
        "ISO VG 22", "ISO VG 32", "ISO VG 46", "Brake fluid DOT 3", "Brake fluid DOT 4", "Brake fluid DOT 5",
        "Gasoline", "Diesel fuel", "Jet fuel", "Water-Glycol 60/40", "Water")
end

# 유체마다 밀도 (kg/m³, 그 온도 °C), 점성 측정점 ((°C, cSt), ...), 체적 탄성 계수 (Pa, 그 온도 °C), 밀도 식 묶음.
# 밀도 식 묶음은 API MPMS 11.1 (ASTM D1250, 1980)의 제품 묶음이다. 석유 제품이 아닌 유체는 윤활유 묶음으로 추정한다.
function sh_fluid_records()
    return (
        (minimum_C=-62.0, density=(1008.0, 25.0), group=:lubricant, bulk=(231000 * SH_FLUID_PSI_PA, 37.8),
            viscosity=((-54.0, 1164.0), (38.0, 11.10), (99.0, 3.91))),
        (minimum_C=-62.0, density=(1053.2, 25.0), group=:lubricant, bulk=(242000 * SH_FLUID_PSI_PA, 37.8),
            viscosity=((-54.0, 2678.0), (38.0, 11.67), (99.0, 3.84))),
        (minimum_C=-62.0, density=(973.7, 25.0), group=:lubricant, bulk=(210000 * SH_FLUID_PSI_PA, 37.8),
            viscosity=((-54.0, 2085.0), (38.0, 9.23), (99.0, 3.13))),
        (minimum_C=-62.0, density=(993.1, 25.0), group=:lubricant, bulk=(210000 * SH_FLUID_PSI_PA, 37.8),
            viscosity=((-53.9, 1320.0), (-26.1, 130.0), (37.8, 10.6), (98.9, 3.6), (127.6, 2.6))),
        (minimum_C=-52.0, density=(849.2, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((-40.0, 2098.0), (40.0, 14.33), (100.0, 3.53), (205.0, 1.07))),
        (minimum_C=-52.0, density=(873.1, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((-54.0, 1450.0), (-40.0, 384.0), (40.0, 15.68), (100.0, 6.13))),
        (minimum_C=-62.0, density=(837.2, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((-54.0, 1945.0), (-40.0, 440.0), (40.0, 6.80), (100.0, 2.12))),
        (minimum_C=-54.0, density=(881.1, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((40.0, 44.0), (100.0, 7.2))),
        (minimum_C=-43.0, density=(883.1, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((40.0, 98.0), (100.0, 11.0))),
        (minimum_C=-36.0, density=(887.1, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((40.0, 190.0), (100.0, 17.0))),
        (minimum_C=-38.0, density=(872.1, 15.56), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((40.0, 88.4), (100.0, 11.1))),
        (minimum_C=-36.0, density=(901.0, 15.0), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((40.0, 214.0), (100.0, 19.6))),
        (minimum_C=-46.0, density=(846.0, 20.0), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((40.0, 33.4), (100.0, 7.2))),
        (minimum_C=-48.0, density=(866.0, 15.0), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((0.0, 180.0), (40.0, 22.0), (100.0, 4.3))),
        (minimum_C=-42.0, density=(875.0, 15.0), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((0.0, 338.0), (40.0, 32.0), (100.0, 5.4))),
        (minimum_C=-39.0, density=(879.0, 15.0), group=:lubricant, bulk=(1.5e9, 40.0),
            viscosity=((0.0, 580.0), (40.0, 46.0), (100.0, 6.7))),
        (minimum_C=-50.0, density=(1035.0, 20.0), group=:lubricant, bulk=(1.9e9, 40.0),
            viscosity=((-40.0, 1270.0), (100.0, 2.23))),
        (minimum_C=-50.0, density=(1070.0, 20.0), group=:lubricant, bulk=(1.9e9, 40.0),
            viscosity=((-40.0, 1288.0), (100.0, 2.1))),
        (minimum_C=-50.0, density=(955.0, 20.0), group=:lubricant, bulk=(1.0e9, 40.0),
            viscosity=((-40.0, 266.0), (100.0, 14.2))),
        (minimum_C=-52.0, density=(751.0, 20.0), group=:gasoline, bulk=(1.0e9, 40.0),
            viscosity=((20.0, 0.704), (50.0, 0.513), (100.0, 0.330), (150.0, 0.248), (200.0, 0.195))),
        (minimum_C=-35.0, density=(834.6, 25.0), group=:fuel_oil, bulk=(1.4e9, 40.0),
            viscosity=((25.0, 3.4927), (40.0, 2.5435), (50.0, 2.1121), (60.0, 1.7900), (70.0, 1.5400))),
        (minimum_C=-60.0, density=(785.7, -20.0), group=:jet, bulk=(1.25e9, 40.0),
            viscosity=((-20.0, 3.45), (-30.0, 4.49), (-40.0, 6.21), (-50.0, 9.46), (-56.0, 12.93))),
    )
end

# API MPMS 11.1 (1980)의 K0, K1: α60 = K0/ρ60² + K1/ρ60 (1/°F, ρ60은 60 °F의 kg/m³)
function sh_api_constants(group::Symbol)
    if group === :lubricant
        return (0.0, 0.34878)
    end
    if group === :gasoline
        return (192.4571, 0.2438)
    end
    if group === :fuel_oil
        return (103.8720, 0.2701)
    end
    if group === :jet
        return (330.3010, 0.0)
    end
    throw(ArgumentError("알 수 없는 API 제품 묶음: $group"))
end

# 60 °F 밀도 ρ60에서 온도 T (°C)의 밀도: ρ = ρ60 exp(−α ΔT (1 + 0.8 α ΔT)), ΔT는 °F
function sh_api_density(density60, group::Symbol, temperature_C)
    K0, K1 = sh_api_constants(group)
    α = K0 / density60^2 + K1 / density60
    ΔT = 1.8 * temperature_C + 32 - 60
    return density60 * exp(-α * ΔT * (1 + 0.8 * α * ΔT))
end

# 측정 온도의 밀도에서 ρ60을 고정점 반복으로 찾는다.
function sh_api_reference_density(density, temperature_C, group::Symbol)
    density60 = density
    for _ in 1:50
        density60 = density60 * density / sh_api_density(density60, group, temperature_C)
    end
    return density60
end

# ASTM D341 (2017)의 Walther 식: Z = ν + 0.7 + exp(−1.47 − 1.84ν − 0.51ν²), log log Z = A − B log T
function sh_walther_value(viscosity_cSt)
    Z = viscosity_cSt + 0.7 + exp(-1.47 - 1.84 * viscosity_cSt - 0.51 * viscosity_cSt^2)
    return log10(log10(Z))
end

function sh_walther_viscosity(value)
    Z = 10^(10^value)
    w = Z - 0.7
    viscosity = w - exp(-0.7487 - 3.295 * w + 0.6119 * w^2 - 0.3193 * w^3)
    # D341의 역함수는 근사라 (차이 ~3e-4) 앞 식에 Newton 3번으로 맞춘다.
    for _ in 1:3
        correction = exp(-1.47 - 1.84 * viscosity - 0.51 * viscosity^2)
        residual = viscosity + 0.7 + correction - Z
        viscosity -= residual / (1 + correction * (-1.84 - 1.02 * viscosity))
    end
    return viscosity
end

# 측정점 사이를 Walther 식 (log log Z와 log T의 직선)으로 잇는다. 양 끝 밖은 끝 구간의 직선을 늘인다.
function sh_walther_interpolate(points, temperature_C)
    ordered = sort(collect(points); by=first)
    segment = 1
    while segment < length(ordered) - 1 && ordered[segment + 1][1] <= temperature_C
        segment += 1
    end
    low = ordered[segment]
    high = ordered[segment + 1]
    x_low = log10(low[1] + 273.15)
    x_high = log10(high[1] + 273.15)
    s = (log10(temperature_C + 273.15) - x_low) / (x_high - x_low)
    value = sh_walther_value(low[2]) + s * (sh_walther_value(high[2]) - sh_walther_value(low[2]))
    return sh_walther_viscosity(value)
end

# 물 (IAPWS-95, CoolProp): (°C, kg/m³, m²/s, 등온 체적 탄성 계수 Pa)
# benchmarks/lib_fluid_systems/sh_fluid_coolprop_tables.py가 만든다.
function sh_water_table()
    return (
        (0.01, 999.84376, 1.7914119e-06, 1.9653681e+09),
        (5.00, 999.96663, 1.5182235e-06, 2.0338209e+09),
        (10.00, 999.70247, 1.3062883e-06, 2.0916872e+09),
        (15.00, 999.10262, 1.1385893e-06, 2.1398227e+09),
        (20.00, 998.20715, 1.0033951e-06, 2.1790627e+09),
        (25.00, 997.04764, 8.9265794e-07, 2.2101317e+09),
        (30.00, 995.64945, 8.0070531e-07, 2.2336777e+09),
        (35.00, 994.03331, 7.2344217e-07, 2.2502925e+09),
        (40.00, 992.21635, 6.5784919e-07, 2.2605229e+09),
        (45.00, 990.2129, 6.0165779e-07, 2.2648777e+09),
        (50.00, 988.03505, 5.5313449e-07, 2.2638308e+09),
        (55.00, 985.69309, 5.109345e-07, 2.2578247e+09),
        (60.00, 983.19582, 4.7400026e-07, 2.2472713e+09),
        (65.00, 980.55083, 4.4148979e-07, 2.2325543e+09),
        (70.00, 977.76463, 4.1272528e-07, 2.2140303e+09),
        (75.00, 974.84286, 3.8715553e-07, 2.1920306e+09),
        (80.00, 971.7904, 3.6432821e-07, 2.1668622e+09),
        (85.00, 968.61144, 3.4386901e-07, 2.1388097e+09),
        (90.00, 965.30959, 3.2546582e-07, 2.1081368e+09),
        (95.00, 961.88792, 3.0885659e-07, 2.0750874e+09),
        (100.00, 958.34952, 2.9382002e-07, 2.0398951e+09),
        (105.00, 954.70482, 2.8017036e-07, 2.0028915e+09),
        (110.00, 950.94849, 2.6774467e-07, 1.9641648e+09),
        (115.00, 947.08216, 2.5640479e-07, 1.9238977e+09),
        (120.00, 943.10712, 2.4603151e-07, 1.8822599e+09),
        (125.00, 939.02434, 2.3652152e-07, 1.8394094e+09),
        (130.00, 934.83451, 2.2778488e-07, 1.7954935e+09),
        (135.00, 930.53801, 2.1974304e-07, 1.7506495e+09),
        (140.00, 926.13496, 2.1232715e-07, 1.7050059e+09),
        (145.00, 921.6252, 2.0547659e-07, 1.6586828e+09),
        (150.00, 917.00831, 1.9913792e-07, 1.611793e+09),
        (155.00, 912.2836, 1.9326378e-07, 1.5644421e+09),
        (160.00, 907.4501, 1.8781214e-07, 1.5167297e+09),
        (165.00, 902.50661, 1.8274561e-07, 1.4687495e+09),
        (170.00, 897.4516, 1.7803077e-07, 1.42059e+09),
        (175.00, 892.2833, 1.7363775e-07, 1.3723349e+09),
        (180.00, 886.99963, 1.6953974e-07, 1.3240632e+09),
        (185.00, 881.59822, 1.6571266e-07, 1.2758502e+09),
        (190.00, 876.07637, 1.621348e-07, 1.227767e+09),
        (195.00, 870.43105, 1.5878658e-07, 1.1798816e+09),
        (200.00, 864.65887, 1.5565027e-07, 1.1322584e+09),
        (205.00, 858.75606, 1.5270983e-07, 1.084959e+09),
        (210.00, 852.71846, 1.4995069e-07, 1.0380421e+09),
        (215.00, 846.54144, 1.4735962e-07, 9.9156366e+08),
        (220.00, 840.2199, 1.4492456e-07, 9.4557726e+08),
        (225.00, 833.7482, 1.4263455e-07, 9.0013405e+08),
        (230.00, 827.12013, 1.4047956e-07, 8.5528293e+08),
        (235.00, 820.32883, 1.3845046e-07, 8.110707e+08),
        (240.00, 813.3667, 1.3653889e-07, 7.675421e+08),
        (245.00, 806.22533, 1.3473722e-07, 7.2474001e+08),
        (250.00, 798.89539, 1.3303847e-07, 6.8270547e+08),
    )
end

# 물-글리콜 (CoolProp INCOMP::MEG-40%): (°C, kg/m³, m²/s)
function sh_water_glycol_table()
    return (
        (-20.00, 1066.6731, 1.406306e-05),
        (-15.00, 1065.3252, 1.084887e-05),
        (-10.00, 1063.8255, 8.5076838e-06),
        (-5.00, 1062.1779, 6.7770836e-06),
        (0.00, 1060.3864, 5.4797591e-06),
        (5.00, 1058.4549, 4.4941721e-06),
        (10.00, 1056.3875, 3.7358552e-06),
        (15.00, 1054.1881, 3.1453211e-06),
        (20.00, 1051.8607, 2.6801376e-06),
        (25.00, 1049.4093, 2.3096642e-06),
        (30.00, 1046.8378, 2.0115129e-06),
        (35.00, 1044.1501, 1.7691372e-06),
        (40.00, 1041.3504, 1.5701731e-06),
        (45.00, 1038.4425, 1.4052816e-06),
        (50.00, 1035.4304, 1.2673354e-06),
        (55.00, 1032.3182, 1.1508393e-06),
        (60.00, 1029.1096, 1.0515145e-06),
        (65.00, 1025.8089, 9.6599713e-07),
        (70.00, 1022.4198, 8.9161824e-07),
        (75.00, 1018.9465, 8.2624169e-07),
        (80.00, 1015.3927, 7.6814433e-07),
        (85.00, 1011.7627, 7.1592681e-07),
        (90.00, 1008.0602, 6.6844701e-07),
        (95.00, 1004.2893, 6.2477032e-07),
        (100.00, 1000.4539, 5.8413241e-07),
    )
end

# 에틸렌 글리콜의 등온 체적 탄성 계수 (Pa, 추정)와 40 % 질량 혼합물의 글리콜 부피 비율 (순수 밀도 1113, 998 kg/m³)
const SH_GLYCOL_BULK_MODULUS_PA = 2.8e9
const SH_GLYCOL_VOLUME_FRACTION = 0.374

# 표에서 온도 사이를 잇는다. 점성은 log ν를 직선으로 잇는다.
function sh_table_properties(table, temperature_C)
    last_row = length(table)
    row = 1
    while row < last_row - 1 && table[row + 1][1] <= temperature_C
        row += 1
    end
    low = table[row]
    high = table[row + 1]
    s = (temperature_C - low[1]) / (high[1] - low[1])
    density = low[2] + s * (high[2] - low[2])
    viscosity = exp(log(low[3]) + s * (log(high[3]) - log(low[3])))
    return (low, high, s, density, viscosity)
end

"""
    sh_fluid_properties(fluid; temperature_C=60)

SH Hydraulic Fluid 유체 `fluid` (번호 1–24, 순서는 `sh_fluid_names()`)의 온도 `temperature_C` (°C) 물성이다.
`(density_kg_m3, kinematic_viscosity_m2_s, bulk_modulus_Pa)`를 돌려준다.
공개 자료로 만든 값이라 Simscape 표와 다르다. 출처와 추정은 docs/tasks/505l-sh-hydraulic-fluids.md에 있다.

- 물 (24): IAPWS-95 (CoolProp)의 5 K 표, 0–250 °C.
- 물-글리콜 (23): CoolProp 에틸렌 글리콜 40 % 표, −20–100 °C. 체적 탄성 계수는 물과 글리콜의 부피 비율로 섞는다 (추정).
- 나머지: 밀도는 한 온도의 측정값과 API MPMS 11.1 팽창 식, 점성은 측정점 사이를 잇는 ASTM D341 Walther 식,
  체적 탄성 계수는 β_ref exp(−0.0055 (T − T_ref)).
"""
function sh_fluid_properties(fluid::Integer; temperature_C=60)
    if fluid < 1 || fluid > 24
        throw(ArgumentError("fluid는 1–24 (sh_fluid_names())이어야 한다: $fluid"))
    end
    temperature_C = Float64(temperature_C)
    if fluid == 24
        return sh_water_properties(temperature_C)
    end
    if fluid == 23
        return sh_water_glycol_properties(temperature_C)
    end
    record = sh_fluid_records()[fluid]
    sh_check_fluid_temperature(fluid, temperature_C, record.minimum_C, SH_FLUID_MAXIMUM_TEMPERATURE_C)
    density60 = sh_api_reference_density(record.density[1], record.density[2], record.group)
    density = sh_api_density(density60, record.group, temperature_C)
    viscosity_cSt = sh_walther_interpolate(record.viscosity, temperature_C)
    bulk = record.bulk[1] * exp(-SH_FLUID_BULK_TEMPERATURE_COEFFICIENT * (temperature_C - record.bulk[2]))
    return (density_kg_m3=density, kinematic_viscosity_m2_s=viscosity_cSt * 1e-6, bulk_modulus_Pa=bulk)
end

function sh_check_fluid_temperature(fluid, temperature_C, minimum_C, maximum_C)
    if temperature_C < minimum_C || temperature_C > maximum_C
        name = sh_fluid_names()[fluid]
        throw(ArgumentError("$(name)의 온도 범위는 $(minimum_C)–$(maximum_C) °C다: $temperature_C"))
    end
    return nothing
end

function sh_water_properties(temperature_C)
    sh_check_fluid_temperature(24, temperature_C, 0.0, SH_FLUID_MAXIMUM_TEMPERATURE_C)
    table = sh_water_table()
    low, high, s, density, viscosity = sh_table_properties(table, temperature_C)
    bulk = low[4] + s * (high[4] - low[4])
    return (density_kg_m3=density, kinematic_viscosity_m2_s=viscosity, bulk_modulus_Pa=bulk)
end

function sh_water_glycol_properties(temperature_C)
    sh_check_fluid_temperature(23, temperature_C, -20.0, 100.0)
    _, _, _, density, viscosity = sh_table_properties(sh_water_glycol_table(), temperature_C)
    water = sh_water_properties(max(temperature_C, 0.0))
    compliance = (1 - SH_GLYCOL_VOLUME_FRACTION) / water.bulk_modulus_Pa +
        SH_GLYCOL_VOLUME_FRACTION / SH_GLYCOL_BULK_MODULUS_PA
    return (density_kg_m3=density, kinematic_viscosity_m2_s=viscosity, bulk_modulus_Pa=1 / compliance)
end
