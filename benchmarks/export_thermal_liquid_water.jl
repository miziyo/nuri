# 기본 물 물성표 (IAPWS-IF97 영역 1, IAPWS 점도·열전도도식)를 MATLAB 시험 모델용 CSV로 쓴다.
# 사용: julia --project=. benchmarks/export_thermal_liquid_water.jl
# 출력: benchmarks/data/thermal_liquid_water_iapws.csv (행 하나가 격자점 (T, p) 하나다. 공기 없는 액체 값).

using NuriNetwork: if97_region1, water_viscosity, water_conductivity
using Printf

temperatures_K = collect(273.16:10:373.16)
pressures_Pa = [0.01e6; 0.1e6; collect(5e6:5e6:50e6)]
open(joinpath(@__DIR__, "data", "thermal_liquid_water_iapws.csv"), "w") do io
    println(io, "T_K,p_Pa,rho_kg_m3,beta_Pa,alpha_1_K,u_J_kg,cp_J_kgK,nu_m2_s,k_W_mK")
    for temperature_K in temperatures_K
        for pressure_Pa in pressures_Pa
            state = if97_region1(temperature_K, pressure_Pa)
            density = state.density_kg_m3
            viscosity = water_viscosity(temperature_K, density) / density
            conductivity = water_conductivity(temperature_K, pressure_Pa)
            values = (temperature_K, pressure_Pa, density, 1 / state.compressibility_1_Pa, state.expansion_1_K,
                state.internal_energy_J_kg, state.specific_heat_J_kgK, viscosity, conductivity)
            println(io, join([@sprintf("%.17e", value) for value in values], ","))
        end
    end
end
