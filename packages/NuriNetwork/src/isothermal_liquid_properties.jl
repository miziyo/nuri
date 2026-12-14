# 등온 액체 분야의 물성 (밀도와 그 압력 미분)과 물성 블록을 정의한다.

function liquid_parameter(value, name)
    if !isa(value, Real)
        throw(ArgumentError("$name must be a real number"))
    end
    parameter = Float64(value)
    if !isfinite(parameter)
        throw(ArgumentError("$name must be finite"))
    end
    return parameter
end

function positive_liquid_parameter(value, name)
    parameter = liquid_parameter(value, name)
    if parameter <= 0
        throw(ArgumentError("$name must be positive"))
    end
    return parameter
end

function liquid_flag(value, name)
    if !isa(value, Bool)
        throw(ArgumentError("$name must be a boolean"))
    end
    return value
end

function liquid_choice(value, name, choices)
    if !isa(value, Symbol) || value ∉ choices
        throw(ArgumentError("$name must be one of $(join(choices, ", "))"))
    end
    return value
end

"""
    IsothermalLiquidFluid(; density_kg_m3=998.21, bulk_modulus_model=:constant, bulk_modulus_Pa=2.1791e9,
        bulk_modulus_gain=6, kinematic_viscosity_m2_s=1.0034e-6, air_fraction=0.005, polytropic_index=1,
        air_density_kg_m3=1.225, air_dissolution=false, critical_pressure_Pa=3e6,
        atmospheric_pressure_Pa=101325, minimum_pressure_Pa=1)

등온 액체와 섞인 공기의 물성이다. 기본값은 Simscape Isothermal Liquid Properties (IL)와 같다.
기호: ρ_L 대기압 액체 밀도, β_L 대기압 체적 탄성 계수, K 탄성 계수 증가율, α 섞인 공기의 부피 비 (대기압),
n 공기 폴리트로프 지수, ρ_g 대기압 공기 밀도, p_atm 대기압, p_c 공기가 모두 녹는 압력, p_min 최소 유효 압력.
`bulk_modulus_model`은 `:constant` (β = β_L) 또는 `:linear` (β = β_L + K (p − p_atm))다.
검사: ρ_L, β_L, ν, ρ_g, p_min > 0, 0 ≤ α < 1, n ≥ 1, p_atm ≥ p_min.
선형 모델은 K > 0, p_min > p_atm − β_L/K. 공기 용해가 있으면 p_c > p_atm.
"""
struct IsothermalLiquidFluid
    density_kg_m3::Float64
    linear_bulk_modulus::Bool
    bulk_modulus_Pa::Float64
    bulk_modulus_gain::Float64
    kinematic_viscosity_m2_s::Float64
    air_fraction::Float64
    polytropic_index::Float64
    air_density_kg_m3::Float64
    air_dissolution::Bool
    critical_pressure_Pa::Float64
    atmospheric_pressure_Pa::Float64
    minimum_pressure_Pa::Float64
end

function IsothermalLiquidFluid(; density_kg_m3=998.21, bulk_modulus_model=:constant, bulk_modulus_Pa=2.1791e9,
        bulk_modulus_gain=6, kinematic_viscosity_m2_s=1.0034e-6, air_fraction=0.005, polytropic_index=1,
        air_density_kg_m3=1.225, air_dissolution=false, critical_pressure_Pa=3e6,
        atmospheric_pressure_Pa=101325, minimum_pressure_Pa=1)
    density_kg_m3 = positive_liquid_parameter(density_kg_m3, :density_kg_m3)
    bulk_modulus_model = liquid_choice(bulk_modulus_model, :bulk_modulus_model, (:constant, :linear))
    bulk_modulus_Pa = positive_liquid_parameter(bulk_modulus_Pa, :bulk_modulus_Pa)
    bulk_modulus_gain = liquid_parameter(bulk_modulus_gain, :bulk_modulus_gain)
    kinematic_viscosity_m2_s = positive_liquid_parameter(kinematic_viscosity_m2_s, :kinematic_viscosity_m2_s)
    air_fraction = liquid_parameter(air_fraction, :air_fraction)
    polytropic_index = liquid_parameter(polytropic_index, :polytropic_index)
    air_density_kg_m3 = positive_liquid_parameter(air_density_kg_m3, :air_density_kg_m3)
    air_dissolution = liquid_flag(air_dissolution, :air_dissolution)
    critical_pressure_Pa = liquid_parameter(critical_pressure_Pa, :critical_pressure_Pa)
    atmospheric_pressure_Pa = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    minimum_pressure_Pa = positive_liquid_parameter(minimum_pressure_Pa, :minimum_pressure_Pa)
    if air_fraction < 0 || air_fraction >= 1
        throw(ArgumentError("air_fraction must be in [0, 1)"))
    end
    if polytropic_index < 1
        throw(ArgumentError("polytropic_index must be at least 1"))
    end
    if atmospheric_pressure_Pa < minimum_pressure_Pa
        throw(ArgumentError("atmospheric_pressure_Pa must be at least minimum_pressure_Pa"))
    end
    linear_bulk_modulus = bulk_modulus_model === :linear
    if linear_bulk_modulus
        if bulk_modulus_gain <= 0
            throw(ArgumentError("bulk_modulus_gain must be positive"))
        end
        # 선형 모델의 β가 0이 되는 압력보다 p_min이 커야 한다.
        if minimum_pressure_Pa <= atmospheric_pressure_Pa - bulk_modulus_Pa / bulk_modulus_gain
            throw(ArgumentError("minimum_pressure_Pa must exceed p_atm - bulk_modulus_Pa/bulk_modulus_gain"))
        end
    end
    if air_dissolution && critical_pressure_Pa <= atmospheric_pressure_Pa
        throw(ArgumentError("critical_pressure_Pa must exceed atmospheric_pressure_Pa"))
    end
    return IsothermalLiquidFluid(density_kg_m3, linear_bulk_modulus, bulk_modulus_Pa, bulk_modulus_gain,
        kinematic_viscosity_m2_s, air_fraction, polytropic_index, air_density_kg_m3, air_dissolution,
        critical_pressure_Pa, atmospheric_pressure_Pa, minimum_pressure_Pa)
end

const DEFAULT_ISOTHERMAL_LIQUID = IsothermalLiquidFluid()

has_domain_parameters(::Type{IsothermalLiquid}) = true
default_domain_parameters(::Type{IsothermalLiquid}) = DEFAULT_ISOTHERMAL_LIQUID

# 압력이 p_min 아래이면 p_min에서 물성을 계산한다.
@inline used_pressure(fluid::IsothermalLiquidFluid, pressure_Pa) = max(pressure_Pa, fluid.minimum_pressure_Pa)

# 녹지 않고 남은 공기의 비 θ(p)와 dθ/dp [1/Pa]. 용해가 없으면 θ = 1이다.
# 용해가 있으면 p_atm에서 1, p_c에서 0인 3차 이음 θ = 1 − (3u² − 2u³), u = (p − p_atm)/(p_c − p_atm)이다.
function entrained_air_ratio(fluid::IsothermalLiquidFluid, pressure_Pa)
    if !fluid.air_dissolution
        return 1.0, 0.0
    end
    low_Pa = fluid.atmospheric_pressure_Pa
    high_Pa = fluid.critical_pressure_Pa
    if pressure_Pa <= low_Pa
        return 1.0, 0.0
    end
    if pressure_Pa >= high_Pa
        return 0.0, 0.0
    end
    span_Pa = high_Pa - low_Pa
    u = (pressure_Pa - low_Pa) / span_Pa
    ratio = 1 - (3 * u^2 - 2 * u^3)
    ratio_slope = -6 * u * (1 - u) / span_Pa
    return ratio, ratio_slope
end

# 액체만의 압축 항 E(p) = ρ_L(p)/ρ_L와 그 미분 dE/dp [1/Pa].
# 상수 모델: E = exp((p − p_atm)/β_L). 선형 모델: E = (1 + K (p − p_atm)/β_L)^(1/K).
function liquid_compression(fluid::IsothermalLiquidFluid, pressure_Pa)
    relative_Pa = pressure_Pa - fluid.atmospheric_pressure_Pa
    if fluid.linear_bulk_modulus
        gain = fluid.bulk_modulus_gain
        base = 1 + gain * relative_Pa / fluid.bulk_modulus_Pa
        compression = base^(1 / gain)
        return compression, base^(1 / gain - 1) / fluid.bulk_modulus_Pa
    end
    argument = relative_Pa / fluid.bulk_modulus_Pa
    return exp(argument), exp(argument) / fluid.bulk_modulus_Pa
end

"""
    liquid_density(fluid, pressure_Pa)

혼합물 밀도 ρ(p) [kg/m³]. p는 max(p, p_min)으로 쓴다.
공기가 없으면 ρ = ρ_L E(p)다. 상수 모델의 E 인수가 100을 넘으면 e¹⁰⁰(1 + 인수 − 100)으로 잇는다.
공기가 있으면 ρ = (ρ_L + r ρ_g) / (r (p_atm/p)^(1/n) θ(p) + 1/E(p)), r = α/(1 − α)다.
"""
function liquid_density(fluid::IsothermalLiquidFluid, pressure_Pa)
    pressure_Pa = used_pressure(fluid, pressure_Pa)
    if fluid.linear_bulk_modulus
        compression = first(liquid_compression(fluid, pressure_Pa))
    else
        argument = (pressure_Pa - fluid.atmospheric_pressure_Pa) / fluid.bulk_modulus_Pa
        if argument > 100
            compression = exp(100.0) * (argument - 100 + 1)
        else
            compression = exp(argument)
        end
    end
    if fluid.air_fraction == 0
        return fluid.density_kg_m3 * compression
    end
    air_ratio = fluid.air_fraction / (1 - fluid.air_fraction)
    ratio, _ = entrained_air_ratio(fluid, pressure_Pa)
    air_volume = air_ratio * (fluid.atmospheric_pressure_Pa / pressure_Pa)^(1 / fluid.polytropic_index) * ratio
    mixture_mass = fluid.density_kg_m3 + air_ratio * fluid.air_density_kg_m3
    return mixture_mass / (air_volume + 1 / compression)
end

"""
    liquid_density_derivative(fluid, pressure_Pa)

dρ/dp [kg/(m³·Pa)]를 p_used = max(p, p_min)에서 계산한다 (체적실의 압력 식에 쓴다).
공기가 있으면 분모 S = r (p_atm/p)^(1/n) θ + 1/E에 대해 dρ/dp = −(ρ_L + r ρ_g) S′/S²다.
"""
function liquid_density_derivative(fluid::IsothermalLiquidFluid, pressure_Pa)
    pressure_Pa = used_pressure(fluid, pressure_Pa)
    compression, compression_slope = liquid_compression(fluid, pressure_Pa)
    if fluid.air_fraction == 0
        return fluid.density_kg_m3 * compression_slope
    end
    air_ratio = fluid.air_fraction / (1 - fluid.air_fraction)
    ratio, ratio_slope = entrained_air_ratio(fluid, pressure_Pa)
    expansion = air_ratio * (fluid.atmospheric_pressure_Pa / pressure_Pa)^(1 / fluid.polytropic_index)
    denominator = expansion * ratio + 1 / compression
    # S′ = r (p_atm/p)^(1/n) (θ′ − θ/(n p)) − E′/E².
    denominator_slope = expansion * (ratio_slope - ratio / (fluid.polytropic_index * pressure_Pa)) -
        compression_slope / compression^2
    mixture_mass = fluid.density_kg_m3 + air_ratio * fluid.air_density_kg_m3
    return -mixture_mass * denominator_slope / denominator^2
end

"""
    liquid_bulk_modulus(fluid, pressure_Pa)

혼합물의 등온 체적 탄성 계수 β = ρ/(dρ/dp) [Pa]를 반환한다. p는 max(p, p_min)으로 쓴다.
공기가 없으면 상수 모델은 β_L, 선형 모델은 β_L + K (p − p_atm)이다.
공기가 있으면 ρ = M/S에서 β = −S/S′다. E는 지수 연장 없이 계산한다.
"""
function liquid_bulk_modulus(fluid::IsothermalLiquidFluid, pressure_Pa)
    pressure_Pa = used_pressure(fluid, pressure_Pa)
    compression, compression_slope = liquid_compression(fluid, pressure_Pa)
    if fluid.air_fraction == 0
        return compression / compression_slope
    end
    air_ratio = fluid.air_fraction / (1 - fluid.air_fraction)
    ratio, ratio_slope = entrained_air_ratio(fluid, pressure_Pa)
    expansion = air_ratio * (fluid.atmospheric_pressure_Pa / pressure_Pa)^(1 / fluid.polytropic_index)
    denominator = expansion * ratio + 1 / compression
    denominator_slope = expansion * (ratio_slope - ratio / (fluid.polytropic_index * pressure_Pa)) -
        compression_slope / compression^2
    return -denominator / denominator_slope
end

# 뉴턴 반복에 쓰는 dρ/dp. p < p_min에서는 ρ가 일정하므로 0이다.
function liquid_density_slope(fluid::IsothermalLiquidFluid, pressure_Pa)
    if pressure_Pa < fluid.minimum_pressure_Pa
        return 0.0
    end
    return liquid_density_derivative(fluid, pressure_Pa)
end

"""
    IsothermalLiquidPropertiesIL(; keywords...)

포트 A의 연결 묶음에 액체 물성 `IsothermalLiquidFluid(; keywords...)`를 제공한다. 질량 유량은 0 kg/s다.
같은 등온 액체 절점과 부품을 따라 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct IsothermalLiquidPropertiesIL <: Component
    fluid::IsothermalLiquidFluid
end

IsothermalLiquidPropertiesIL(; keywords...) = IsothermalLiquidPropertiesIL(IsothermalLiquidFluid(; keywords...))

port_domains(::IsothermalLiquidPropertiesIL) = (IsothermalLiquid,)
evaluate!(residual, jacobian, ::IsothermalLiquidPropertiesIL, view, point, mode) = nothing
domain_parameter_source(component::IsothermalLiquidPropertiesIL) = component.fluid
