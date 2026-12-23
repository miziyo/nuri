# 507·508 열교환기 벤치마크가 함께 쓰는 물 표.

# Simscape 기록에 쓴 물 표: water_thermal_liquid()의 액체 표와 같고 공기 비율만 0이다.
function air_free_water()
    temperatures_K = collect(273.16:10:373.16)
    pressures_Pa = [0.01e6; 0.1e6; collect(5e6:5e6:50e6)]
    shape = (length(temperatures_K), length(pressures_Pa))
    density = zeros(shape)
    bulk_modulus = zeros(shape)
    expansion = zeros(shape)
    internal_energy = zeros(shape)
    specific_heat = zeros(shape)
    kinematic_viscosity = zeros(shape)
    conductivity = zeros(shape)
    for j in eachindex(pressures_Pa)
        for i in eachindex(temperatures_K)
            state = NuriNetwork.if97_region1(temperatures_K[i], pressures_Pa[j])
            density[i, j] = state.density_kg_m3
            bulk_modulus[i, j] = 1 / state.compressibility_1_Pa
            expansion[i, j] = state.expansion_1_K
            internal_energy[i, j] = state.internal_energy_J_kg
            specific_heat[i, j] = state.specific_heat_J_kgK
            kinematic_viscosity[i, j] = NuriNetwork.water_viscosity(temperatures_K[i], state.density_kg_m3) / state.density_kg_m3
            conductivity[i, j] = NuriNetwork.water_conductivity(temperatures_K[i], pressures_Pa[j])
        end
    end
    return ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3=density, bulk_modulus_Pa=bulk_modulus,
        expansion_1_K=expansion, internal_energy_J_kg=internal_energy, specific_heat_J_kgK=specific_heat,
        kinematic_viscosity_m2_s=kinematic_viscosity, conductivity_W_mK=conductivity, air_fraction=0)
end
