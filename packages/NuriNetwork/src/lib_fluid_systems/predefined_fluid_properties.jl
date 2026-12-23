# 작업 505b: 미리 정한 유체 물성 블록 (Isothermal Liquid Predefined Properties (IL), Thermal Liquid Properties (TL),
# Two-Phase Fluid Predefined Properties (2P)). Simscape 블록은 암호화되어 있고 자료 출처가 공개되지 않았다.
# 그래서 물은 Nuri의 IAPWS-IF97 식으로, 냉매는 CoolProp (MIT 허가)으로 만든 표 (predefined_fluids/)로 다시 만든다.

const PREDEFINED_FLUID_FOLDER = joinpath(@__DIR__, "predefined_fluids")

# Two-Phase Fluid Predefined Properties (2P)의 유체 (Simscape 열거형 이름 → 표 파일 이름). 물은 IF97 표를 쓴다.
const TWO_PHASE_PREDEFINED_FLUIDS = (water="", ammonia="ammonia", carbon_dioxide="carbon_dioxide", isobutane="isobutane",
    propane="propane", r1233zde="r1233zde", r1234yf="r1234yf", r134a="r134a", r22="r22", r32="r32", r404a="r404a",
    r407c="r407c", r410a="r410a")

for name in TWO_PHASE_PREDEFINED_FLUIDS
    if !isempty(name)
        include_dependency(joinpath(PREDEFINED_FLUID_FOLDER, "two_phase_$name.csv"))
    end
end

"""
    read_two_phase_table_file(path) -> NamedTuple

`generate_two_phase_tables.py`가 쓴 표 파일을 읽는다. 줄마다 "이름,값,…"이다. 같은 이름의 줄이 여럿이면
행렬의 행 (액체 25행, 증기 25행 순서)이다.
"""
function read_two_phase_table_file(path)
    rows = Dict{String, Vector{Vector{Float64}}}()
    for line in eachline(path)
        if isempty(line) || startswith(line, "#")
            continue
        end
        fields = split(line, ',')
        values = parse.(Float64, fields[2:end])
        push!(get!(rows, String(fields[1]), Vector{Vector{Float64}}()), values)
    end
    scalar(key) = rows[key][1][1]
    vector(key) = rows[key][1]
    matrix(key) = permutedims(reduce(hcat, rows[key]))
    pressures = vector("pressures_Pa")
    liquid_count = 25
    split_rows(key) = (matrix(key)[1:liquid_count, :], matrix(key)[(liquid_count + 1):end, :])
    vapor_count = size(matrix("T"), 1) - liquid_count
    temperature = split_rows("T")
    volume = split_rows("v")
    entropy = split_rows("s")
    viscosity = split_rows("nu")
    conductivity = split_rows("k")
    prandtl = split_rows("Pr")
    return (unorm_liquid=collect(range(-1.0, 0.0; length=liquid_count)),
        unorm_vapor=collect(range(1.0, 2.0; length=vapor_count)), pressures_Pa=pressures,
        specific_volume_liquid_m3_kg=volume[1], specific_volume_vapor_m3_kg=volume[2],
        entropy_liquid_J_kgK=entropy[1], entropy_vapor_J_kgK=entropy[2],
        temperature_liquid_K=temperature[1], temperature_vapor_K=temperature[2],
        kinematic_viscosity_liquid_m2_s=viscosity[1], kinematic_viscosity_vapor_m2_s=viscosity[2],
        conductivity_liquid_W_mK=conductivity[1], conductivity_vapor_W_mK=conductivity[2],
        prandtl_liquid=prandtl[1], prandtl_vapor=prandtl[2],
        saturated_liquid_energy_J_kg=vector("saturated_liquid_energy_J_kg"),
        saturated_vapor_energy_J_kg=vector("saturated_vapor_energy_J_kg"),
        minimum_internal_energy_J_kg=scalar("minimum_internal_energy_J_kg"),
        maximum_internal_energy_J_kg=scalar("maximum_internal_energy_J_kg"),
        critical_pressure_Pa=scalar("critical_pressure_Pa"))
end

"""
    two_phase_predefined_fluid(fluid=:water; atmospheric_pressure_Pa=101325, reversal_pressure_Pa=0.01) -> TwoPhaseFluid

미리 정한 2상 유체의 물성표다. 물은 IAPWS-IF97 표 (`water_two_phase_raw_tables`)이고, 냉매 12종은
CoolProp으로 만든 표 (`predefined_fluids/two_phase_<유체>.csv`, 액체·증기 25행 × 압력 60열, p ≤ 0.9 p_crit)다.
대기압이 표의 압력 범위 밖이면 (이산화 탄소, p_min 0.55 MPa) 범위 끝으로 옮긴다.
유체: `TWO_PHASE_PREDEFINED_FLUIDS`의 이름. Simscape 목록의 R454B (혼합 냉매)는 아직 없다.
"""
function two_phase_predefined_fluid(fluid=:water; atmospheric_pressure_Pa=101325, reversal_pressure_Pa=0.01)
    fluid = liquid_choice(fluid, :fluid, keys(TWO_PHASE_PREDEFINED_FLUIDS))
    if fluid === :water
        return TwoPhaseFluid(; atmospheric_pressure_Pa, reversal_pressure_Pa)
    end
    tables = read_two_phase_table_file(joinpath(PREDEFINED_FLUID_FOLDER,
        "two_phase_$(getfield(TWO_PHASE_PREDEFINED_FLUIDS, fluid)).csv"))
    pressures = tables.pressures_Pa
    atmospheric = clamp(Float64(atmospheric_pressure_Pa), first(pressures), last(pressures))
    raw = Base.structdiff(tables, (critical_pressure_Pa=0.0,))
    return TwoPhaseFluid(; raw..., critical_pressure_Pa=tables.critical_pressure_Pa,
        atmospheric_pressure_Pa=atmospheric, reversal_pressure_Pa)
end

"""
    TwoPhaseFluidPredefinedProperties2P(; fluid=:water, atmospheric_pressure_Pa=101325, reversal_pressure_Pa=0.01)

포트 A의 2상 유체 연결 묶음에 미리 정한 유체의 물성 (`two_phase_predefined_fluid`)을 제공한다.
`TwoPhaseFluidProperties2P` 부품을 돌려준다. Simscape의 범위 검사 (properties_range_check)는 없다.
"""
TwoPhaseFluidPredefinedProperties2P(; fluid=:water, atmospheric_pressure_Pa=101325, reversal_pressure_Pa=0.01) =
    TwoPhaseFluidProperties2P(two_phase_predefined_fluid(fluid; atmospheric_pressure_Pa, reversal_pressure_Pa))

# Thermal Liquid Properties (TL)와 Isothermal Liquid Predefined Properties (IL)가 지금 다루는 유체.
# Simscape의 해수, 글리콜 수용액, 글리세롤, 연료, 기름 등은 독립 자료를 아직 정하지 않았다.
const LIQUID_PREDEFINED_FLUIDS = (:water,)

"""
    water_thermal_liquid_predefined(; atmospheric_temperature_K=293.15, atmospheric_pressure_Pa=101325,
        air_fraction=0.005, air_gas_constant_J_kgK=287, air_dissolution=false, critical_pressure_Pa=3e6)

물의 열액체 물성 (IAPWS-IF97 영역 1, 점성 IAPWS 2008, 열전도 IAPWS 2011)이다. 표 격자는 기본 열액체 물성
(`water_thermal_liquid`)과 같다: T 273.16–373.16 K (10 K), p 0.01, 0.1, 5–50 MPa (5 MPa).
대기 상태와 섞인 공기 매개변수만 바꿀 수 있다.
"""
function water_thermal_liquid_predefined(; atmospheric_temperature_K=293.15, atmospheric_pressure_Pa=101325,
        air_fraction=0.005, air_gas_constant_J_kgK=287, air_dissolution=false, critical_pressure_Pa=3e6)
    temperatures_K = collect(273.16:10:373.16)
    pressures_Pa = [0.01e6; 0.1e6; collect(5e6:5e6:50e6)]
    rows = length(temperatures_K)
    columns = length(pressures_Pa)
    density = zeros(rows, columns)
    bulk_modulus = zeros(rows, columns)
    expansion = zeros(rows, columns)
    internal_energy = zeros(rows, columns)
    specific_heat = zeros(rows, columns)
    kinematic_viscosity = zeros(rows, columns)
    conductivity = zeros(rows, columns)
    for j in 1:columns
        for i in 1:rows
            state = if97_region1(temperatures_K[i], pressures_Pa[j])
            density[i, j] = state.density_kg_m3
            bulk_modulus[i, j] = 1 / state.compressibility_1_Pa
            expansion[i, j] = state.expansion_1_K
            internal_energy[i, j] = state.internal_energy_J_kg
            specific_heat[i, j] = state.specific_heat_J_kgK
            kinematic_viscosity[i, j] = water_viscosity(temperatures_K[i], state.density_kg_m3) / state.density_kg_m3
            conductivity[i, j] = water_conductivity(temperatures_K[i], pressures_Pa[j])
        end
    end
    return ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3=density, bulk_modulus_Pa=bulk_modulus,
        expansion_1_K=expansion, internal_energy_J_kg=internal_energy, specific_heat_J_kgK=specific_heat,
        kinematic_viscosity_m2_s=kinematic_viscosity, conductivity_W_mK=conductivity, atmospheric_temperature_K,
        atmospheric_pressure_Pa, air_fraction, air_gas_constant_J_kgK, air_dissolution, critical_pressure_Pa)
end

"""
    ThermalLiquidPropertiesTL(; fluid=:water, atmospheric_temperature_K=293.15, atmospheric_pressure_Pa=101325,
        air_fraction=0.005, air_gas_constant_J_kgK=287, air_dissolution=false, critical_pressure_Pa=3e6)

포트 A의 열액체 연결 묶음에 미리 정한 액체의 물성을 제공한다 (`ThermalLiquidSettingsTL` 부품을 돌려준다).
유체는 지금 물 (`water_thermal_liquid_predefined`)만 있다.
"""
function ThermalLiquidPropertiesTL(; fluid=:water, keywords...)
    liquid_choice(fluid, :fluid, LIQUID_PREDEFINED_FLUIDS)
    return ThermalLiquidSettingsTL(water_thermal_liquid_predefined(; keywords...))
end

"""
    water_isothermal_liquid(temperature_K=293.15; atmospheric_pressure_Pa=101325, keywords...) -> IsothermalLiquidFluid

온도 T의 물을 등온 액체로 쓴다: 대기압의 ρ_L = ρ(T, p_atm), β_L = 1/κ_T(T, p_atm) (IF97 영역 1),
ν = μ(T, ρ)/ρ (IAPWS 2008). 체적 탄성 계수는 상수 모델이다. 남은 키워드 (air_fraction 등)는 `IsothermalLiquidFluid`로 간다.
검사: 273.16 K ≤ T ≤ 373.16 K.
"""
function water_isothermal_liquid(temperature_K=293.15; atmospheric_pressure_Pa=101325, keywords...)
    if temperature_K < 273.16 || temperature_K > 373.16
        throw(ArgumentError("temperature_K must be within 273.16 K and 373.16 K"))
    end
    state = if97_region1(temperature_K, atmospheric_pressure_Pa)
    viscosity = water_viscosity(temperature_K, state.density_kg_m3) / state.density_kg_m3
    return IsothermalLiquidFluid(; density_kg_m3=state.density_kg_m3, bulk_modulus_Pa=1 / state.compressibility_1_Pa,
        kinematic_viscosity_m2_s=viscosity, atmospheric_pressure_Pa, keywords...)
end

"""
    IsothermalLiquidPredefinedPropertiesIL(; fluid=:water, temperature_K=293.15, atmospheric_pressure_Pa=101325,
        air_fraction=0.005, polytropic_index=1, air_density_kg_m3=1.225, air_dissolution=false, critical_pressure_Pa=3e6)

포트 A의 등온 액체 연결 묶음에 미리 정한 액체의 온도 T 물성을 제공한다 (`IsothermalLiquidPropertiesIL` 부품을 돌려준다).
유체는 지금 물 (`water_isothermal_liquid`)만 있다.
"""
function IsothermalLiquidPredefinedPropertiesIL(; fluid=:water, temperature_K=293.15, keywords...)
    liquid_choice(fluid, :fluid, LIQUID_PREDEFINED_FLUIDS)
    return IsothermalLiquidPropertiesIL(water_isothermal_liquid(temperature_K; keywords...))
end
