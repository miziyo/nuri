# 기본 2상 유체 물 물성표 (IAPWS-IF97 영역 1, 2, 4, IAPWS 점도·열전도도식)를 MATLAB 시험 모델용 CSV로 쓴다.
# 사용: julia --project=. benchmarks/export_two_phase_water.jl
# 출력: benchmarks/data/two_phase_water_tables.csv. 행 하나가 격자점 (영역, i, j) 하나다.
# 영역 1은 액체 표 (ũ = −1…0), 2는 증기 표 (ũ = 1…2)다. 열: 영역, 행 i, 열 j, ũ, p [Pa],
# v [m³/kg], s [J/(kg·K)], T [K], ν [m²/s], k [W/(m·K)], Pr, u_sat,l(p) [J/kg], u_sat,v(p) [J/kg].

using NuriNetwork: water_two_phase_raw_tables
using Printf

tables = water_two_phase_raw_tables()
open(joinpath(@__DIR__, "data", "two_phase_water_tables.csv"), "w") do io
    println(io, "region,i,j,unorm,p_Pa,v_m3_kg,s_J_kgK,T_K,nu_m2_s,k_W_mK,Pr,u_sat_liq_J_kg,u_sat_vap_J_kg")
    regions = (
        (1, tables.unorm_liquid, tables.specific_volume_liquid_m3_kg, tables.entropy_liquid_J_kgK,
            tables.temperature_liquid_K, tables.kinematic_viscosity_liquid_m2_s, tables.conductivity_liquid_W_mK,
            tables.prandtl_liquid),
        (2, tables.unorm_vapor, tables.specific_volume_vapor_m3_kg, tables.entropy_vapor_J_kgK,
            tables.temperature_vapor_K, tables.kinematic_viscosity_vapor_m2_s, tables.conductivity_vapor_W_mK,
            tables.prandtl_vapor),
    )
    for (region, unorm, volume, entropy, temperature, viscosity, conductivity, prandtl) in regions
        for j in eachindex(tables.pressures_Pa)
            for i in eachindex(unorm)
                values = (unorm[i], tables.pressures_Pa[j], volume[i, j], entropy[i, j], temperature[i, j],
                    viscosity[i, j], conductivity[i, j], prandtl[i, j], tables.saturated_liquid_energy_J_kg[j],
                    tables.saturated_vapor_energy_J_kg[j])
                println(io, region, ",", i, ",", j, ",", join([@sprintf("%.17e", value) for value in values], ","))
            end
        end
    end
end
