# 509a 물을 선택하는 물성 블록. 공개 IF97, IAPWS 점도·열전도도 식으로 표를 만든다.
# 표준식의 적용 범위를 벗어난 임계점 근처까지 계산하지 않는다.
const PRESET_WATER_TRIPLE_K = 273.16
const PRESET_WATER_LIMIT_K = 473.15
const PRESET_WATER_TRIPLE_PA = 611.657

function preset_water_minimum(temperature_K)
    if temperature_K < PRESET_WATER_TRIPLE_K || temperature_K > PRESET_WATER_LIMIT_K || !isfinite(temperature_K)
        throw(ArgumentError("물의 온도는 273.16 K 이상 473.15 K 이하여야 한다"))
    end
    return max(PRESET_WATER_TRIPLE_PA, if97_saturation_pressure(temperature_K))
end

function preset_pressure(pressure_Pa, low_Pa, high_Pa)
    if pressure_Pa < low_Pa || pressure_Pa > high_Pa || !isfinite(pressure_Pa)
        throw(ArgumentError("물성 절점 압력 $pressure_Pa Pa이 범위 [$low_Pa, $high_Pa] Pa 밖이다"))
    end
    return nothing
end

# 삼중점에서 임계점까지 30등분한 온도 간격. 최고 사용 온도가 들어 있는 칸까지 생성한다.
function preset_water_temperatures()
    step_K = (WATER_CRITICAL_TEMPERATURE_K - PRESET_WATER_TRIPLE_K) / 30
    intervals = ceil(Int, (PRESET_WATER_LIMIT_K - PRESET_WATER_TRIPLE_K) / step_K)
    return [PRESET_WATER_TRIPLE_K + i * step_K for i in 0:intervals]
end

function preset_water_point(temperature_K, pressure_Pa)
    state = if97_region1(temperature_K, pressure_Pa)
    rho = state.density_kg_m3
    bulk = inv(state.compressibility_1_Pa)
    viscosity = water_viscosity(temperature_K, rho) / rho
    return (; rho, bulk, viscosity, expansion=state.expansion_1_K, u=state.internal_energy_J_kg,
        cp=state.specific_heat_J_kgK, k=water_conductivity_from_state(temperature_K, state))
end

"""
    IsothermalLiquidPredefinedPropertiesIL(; fluid=:water, temperature_K=293.15, ...)

물과 혼입 공기에 대한 등온 물성 원천이다. 기준 압력 [Pa]에서 ρ [kg/m³], β [Pa], ν [m²/s]를 보간한다.
β(p)의 기울기는 같은 온도에서 기준 압력과 10 MPa 높은 압력 사이의 할선으로 구한다.
액체 밀도는 dρ/dp = ρ/β와 혼입 공기 부피식으로 계산한다. 입력 온도는 273.16~473.15 K다.
"""
struct IsothermalLiquidPredefinedPropertiesIL <: Component
    fluid::IsothermalLiquidFluid
end

function IsothermalLiquidPredefinedPropertiesIL(; fluid=:water, temperature_K=293.15,
        atmospheric_pressure_Pa=101325, viscosity_factor=1, air_fraction=0.005, polytropic_index=1,
        air_density_kg_m3=1.225, air_dissolution=false, critical_pressure_Pa=3e6)
    liquid_choice(fluid, :fluid, (:water,))
    temperature = positive_liquid_parameter(temperature_K, :temperature_K)
    pressure = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    factor = positive_liquid_parameter(viscosity_factor, :viscosity_factor)
    minimum_pressure_Pa = preset_water_minimum(temperature)
    preset_pressure(pressure, minimum_pressure_Pa, WATER_CRITICAL_PRESSURE_PA)
    grid = preset_water_temperatures()
    i = table_cell(grid, temperature)
    fraction = (temperature - grid[i]) / (grid[i+1] - grid[i])
    mix(a, b) = a + fraction * (b - a)
    low = preset_water_point(grid[i], pressure)
    high = preset_water_point(grid[i+1], pressure)
    step_Pa = 1e7
    low_bulk = preset_water_point(grid[i], pressure + step_Pa).bulk
    high_bulk = preset_water_point(grid[i+1], pressure + step_Pa).bulk
    bulk = mix(low.bulk, high.bulk)
    gain = (mix(low_bulk, high_bulk) - bulk) / step_Pa
    liquid = IsothermalLiquidFluid(; density_kg_m3=mix(low.rho, high.rho),
        kinematic_viscosity_m2_s=factor * mix(low.viscosity, high.viscosity), bulk_modulus_Pa=bulk,
        bulk_modulus_model=:linear, bulk_modulus_gain=gain, air_fraction, polytropic_index,
        air_density_kg_m3, air_dissolution, critical_pressure_Pa, atmospheric_pressure_Pa=pressure,
        minimum_pressure_Pa)
    return IsothermalLiquidPredefinedPropertiesIL(liquid)
end

port_domains(::IsothermalLiquidPredefinedPropertiesIL) = (IsothermalLiquid,)

"""
    ThermalLiquidPropertiesTL(; fluid=:water, atmospheric_temperature_K=293.15, ...)

물의 온도 [K]와 압력 [Pa]에 따라 표에서 물성을 구하는 열액체 물성 원천이다.
열역학·수송량은 액체 표의 매 절점에서 구하고 혼입 공기를 더한 뒤 쌍선형 보간한다.
사용 범위는 273.16~473.15 K와 해당 포화압 이상 22.064 MPa 이하다.
"""
struct ThermalLiquidPropertiesTL <: Component
    fluid::ThermalLiquidFluid
end

function ThermalLiquidPropertiesTL(; fluid=:water, atmospheric_temperature_K=293.15,
        atmospheric_pressure_Pa=101325, air_fraction=0.005, air_gas_constant_J_kgK=287,
        air_dissolution=false, critical_pressure_Pa=3e6)
    liquid_choice(fluid, :fluid, (:water,))
    temperature = positive_liquid_parameter(atmospheric_temperature_K, :atmospheric_temperature_K)
    pressure = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    preset_pressure(pressure, preset_water_minimum(temperature), WATER_CRITICAL_PRESSURE_PA)
    temperatures_K = preset_water_temperatures()
    pressure_grid = range(log(PRESET_WATER_TRIPLE_PA), log(WATER_CRITICAL_PRESSURE_PA); length=51)
    pressures_Pa = exp.(pressure_grid)
    pressures_Pa[1] = PRESET_WATER_TRIPLE_PA
    pressures_Pa[end] = WATER_CRITICAL_PRESSURE_PA
    # 포화선에 걸친 칸은 액체 쪽 식을 칸 끝까지 연장한다. 유효성은 실제 절점에서 검사한다.
    table = [preset_water_point(T, p) for T in temperatures_K, p in pressures_Pa]
    liquid = ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3=getproperty.(table, :rho),
        bulk_modulus_Pa=getproperty.(table, :bulk), expansion_1_K=getproperty.(table, :expansion),
        internal_energy_J_kg=getproperty.(table, :u), specific_heat_J_kgK=getproperty.(table, :cp),
        kinematic_viscosity_m2_s=getproperty.(table, :viscosity), conductivity_W_mK=getproperty.(table, :k),
        atmospheric_temperature_K=temperature, atmospheric_pressure_Pa=pressure, air_fraction,
        air_gas_constant_J_kgK, air_dissolution, critical_pressure_Pa, maximum_temperature_K=PRESET_WATER_LIMIT_K)
    return ThermalLiquidPropertiesTL(liquid)
end

port_domains(::ThermalLiquidPropertiesTL) = TL_PORT
port_node_suffixes(::ThermalLiquidPropertiesTL) = TL_PORT_SUFFIXES

"""
    TwoPhaseFluidPredefinedProperties2P(; fluid=:water, atmospheric_pressure_Pa=101325, reversal_pressure_Pa=0.01)

2상 물(R-718)의 압력 [Pa]과 비내부에너지 [J/kg]에 따른 물성 원천이다. IF97 영역 1, 2, 4를 쓴다.
압력 1 kPa~15 MPa를 로그 간격으로 나누고 액체·증기 영역을 각각 64등분한다.
액체와 증기가 섞일 때는 정규화 에너지(건도)로 두 포화값을 보간한다.
"""
struct TwoPhaseFluidPredefinedProperties2P <: Component
    fluid::TwoPhaseFluid
end

function TwoPhaseFluidPredefinedProperties2P(; fluid=:water, atmospheric_pressure_Pa=101325,
        reversal_pressure_Pa=0.01)
    liquid_choice(fluid, :fluid, (:water,))
    pressure = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    reversal = positive_liquid_parameter(reversal_pressure_Pa, :reversal_pressure_Pa)
    preset_pressure(pressure, 1000.0, 15e6)
    pressures_Pa = exp.(range(log(1e3), log(15e6); length=121))
    pressures_Pa[1] = 1000.0
    pressures_Pa[end] = 15e6
    tables = water_two_phase_raw_tables(; pressures_Pa, liquid_points=65, vapor_points=65)
    phase = TwoPhaseFluid(; tables..., atmospheric_pressure_Pa=pressure, reversal_pressure_Pa=reversal)
    return TwoPhaseFluidPredefinedProperties2P(phase)
end

port_domains(::TwoPhaseFluidPredefinedProperties2P) = TWO_PHASE_PORT
port_node_suffixes(::TwoPhaseFluidPredefinedProperties2P) = TWO_PHASE_PORT_SUFFIXES

const PresetWaterBlock = Union{IsothermalLiquidPredefinedPropertiesIL, ThermalLiquidPropertiesTL,
    TwoPhaseFluidPredefinedProperties2P}

domain_parameter_source(component::PresetWaterBlock) = component.fluid
evaluate!(residual, jacobian, ::PresetWaterBlock, view, point, mode) = nothing

# 뉴턴 반복 중 잠정값으로 판단하지 않고 출력 단계의 물성 포트에서 검사한다.
function component_outputs!(y, block::IsothermalLiquidPredefinedPropertiesIL, view, point, mode)
    preset_pressure(across(point, view, 1), block.fluid.minimum_pressure_Pa, WATER_CRITICAL_PRESSURE_PA)
    return nothing
end

function component_outputs!(y, block::ThermalLiquidPropertiesTL, view, point, mode)
    temperature = across(point, view, 2)
    preset_pressure(across(point, view, 1), preset_water_minimum(temperature), block.fluid.maximum_pressure_Pa)
    return nothing
end

function component_outputs!(y, block::TwoPhaseFluidPredefinedProperties2P, view, point, mode)
    fluid = block.fluid
    preset_pressure(across(point, view, 1), fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    energy = across(point, view, 2)
    if energy < fluid.minimum_internal_energy_J_kg || energy > fluid.maximum_internal_energy_J_kg || !isfinite(energy)
        throw(ArgumentError("2상 물성 절점의 비내부에너지 $energy J/kg이 표 범위 밖이다"))
    end
    return nothing
end

register_network_component!("isothermal_liquid_predefined_properties_il", IsothermalLiquidPredefinedPropertiesIL,
    (fluid=:fluid, T=:temperature_K, p_atm=:atmospheric_pressure_Pa, derate_coeff=:viscosity_factor,
        air_fraction=:air_fraction, polytropic_index=:polytropic_index, rho_g_atm=:air_density_kg_m3,
        air_dissolution_model=:air_dissolution, p_crit=:critical_pressure_Pa); symbol_keywords=(:fluid,))
register_network_component!("thermal_liquid_properties_tl", ThermalLiquidPropertiesTL,
    (fluid=:fluid, T_atm=:atmospheric_temperature_K, p_atm=:atmospheric_pressure_Pa,
        air_fraction=:air_fraction, R_air=:air_gas_constant_J_kgK, air_dissolution_model=:air_dissolution,
        p_crit=:critical_pressure_Pa); symbol_keywords=(:fluid,))
register_network_component!("two_phase_fluid_predefined_properties_2p", TwoPhaseFluidPredefinedProperties2P,
    (fluid=:fluid, p_atm=:atmospheric_pressure_Pa, q_rev=:reversal_pressure_Pa); symbol_keywords=(:fluid,))
