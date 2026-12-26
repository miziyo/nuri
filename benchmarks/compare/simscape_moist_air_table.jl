# Simscape 내장 습공기 표로 돌린 기록과 비교할 때 쓰는 물성이다. Nuri의 기본 표는 이상기체 값이라 건공기 비열이 약 0.17% 작다.
# 부르는 모듈이 NuriNetwork를 먼저 불러온다 (`using NuriNetwork`).

"""
    simscape_default_moist_air(path)

PC가 받아 적은 Simscape Moist Air Properties (MA) 대화 상자 기본값 (`이름 = [수] 단위`)으로 습공기 물성을 만든다.
단위: T °C, h kJ/kg, μ μPa·s, k mW/(m·K), p_ws MPa. h_w_vap은 증발 잠열, h_w는 수증기 엔탈피다.
"""
function simscape_default_moist_air(path=joinpath(@__DIR__, "..", "data",
        "simscape_lib_fluid_systems_simscape_default_moist_air.txt"))
    tables = Dict{String, Vector{Float64}}()
    for line in readlines(path)
        found = match(r"^(\w+) = \[([^\]]*)\]", line)
        if found === nothing
            continue
        end
        tables[found[1]] = parse.(Float64, split(strip(found[2])))
    end
    temperatures_K = tables["T_TLU"] .+ 273.15
    return MoistAirProperties(; temperatures_K=temperatures_K,
        saturation_pressure_Pa=tables["p_ws_TLU"] .* 1e6,
        phase_change_enthalpy_J_kg=tables["h_w_vap_TLU"] .* 1e3,
        air_enthalpy_J_kg=tables["h_a_TLU"] .* 1e3,
        vapor_enthalpy_J_kg=tables["h_w_TLU"] .* 1e3,
        air_viscosity_Pa_s=tables["mu_a_TLU"] .* 1e-6,
        vapor_viscosity_Pa_s=tables["mu_w_TLU"] .* 1e-6,
        air_conductivity_W_mK=tables["k_a_TLU"] .* 1e-3,
        vapor_conductivity_W_mK=tables["k_w_TLU"] .* 1e-3,
        dry_air_gas_constant_J_kgK=tables["R_a"][1],
        vapor_gas_constant_J_kgK=tables["R_w"][1],
        minimum_temperature_K=temperatures_K[1],
        maximum_temperature_K=temperatures_K[end])
end
