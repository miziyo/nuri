# 미량 기체와 물방울이 있는 습공기 (혼합 습공기)의 분야, 물성, 조성 계산을 정의한다.
#
# 조성은 (x_w, x_g, r_d) 묶음이다: 수증기 질량 분율, 미량 기체 질량 분율, 물방울 질량 비 (습공기 1 kg마다, 습공기 질량에는
# 물방울을 넣지 않는다). 습공기 물성 함수에 비습도 대신 이 묶음을 넣으면 여기의 방법이 불린다.
# 그래서 유량 식과 관 식은 미량 기체가 없는 부품과 같은 함수를 쓴다. 식은 Simscape R2026a 습공기 블록과 같다.

"""
    MixtureAir

혼합 습공기 분야의 질량 쪽이다. 위치량은 절대 압력 p [Pa], 흐름량은 물방울을 뺀 질량 유량 ṁ [kg/s]다.
포트 하나는 절점 다섯을 쓴다: 압력, 온도 "#T", 비습도 "#W", 미량 기체 "#G", 물방울 "#D".
미량 기체가 없는 습공기 (`MoistAir`)와 다른 분야라서 두 부품을 한 절점에 이으면 오류가 난다.
"""
struct MixtureAir <: Domain end

"혼합 습공기의 에너지 쪽: 온도 T [K], 에너지 유량 Φ [W]."
struct MixtureAirEnergy <: Domain end

"혼합 습공기의 수증기 쪽: 비습도 x_w [-], 수증기 유량 ṁ_w [kg/s]."
struct MixtureAirWater <: Domain end

"혼합 습공기의 미량 기체 쪽: 질량 분율 x_g [-], 미량 기체 유량 ṁ_g [kg/s]."
struct MixtureAirTraceGas <: Domain end

"혼합 습공기의 물방울 쪽: 질량 비 r_d [-], 물방울 유량 ṁ_d [kg/s]."
struct MixtureAirDroplets <: Domain end

"혼합 습공기 원천 포트 (S)의 에너지 쪽: 온도 T [K], 에너지 유량 Φ [W]. 압력 절점은 없다."
struct MixtureSourceEnergy <: Domain end

"혼합 습공기 원천 포트 (S)의 수증기 쪽: 비습도 x_w [-], 수증기 유량 ṁ_w [kg/s]."
struct MixtureSourceWater <: Domain end

"혼합 습공기 원천 포트 (S)의 미량 기체 쪽: 질량 분율 x_g [-], 미량 기체 유량 ṁ_g [kg/s]."
struct MixtureSourceTraceGas <: Domain end

"혼합 습공기 원천 포트 (S)의 물방울 쪽: 질량 비 r_d [-], 물방울 유량 ṁ_d [kg/s]."
struct MixtureSourceDroplets <: Domain end

nominal_across(::Type{MixtureAir}) = 101325.0
nominal_across(::Type{MixtureAirEnergy}) = 293.15
nominal_across(::Type{MixtureAirWater}) = 0.005
nominal_across(::Type{MixtureSourceEnergy}) = 293.15
nominal_across(::Type{MixtureSourceWater}) = 0.005

const MIXTURE_PORT = (MixtureAir, MixtureAirEnergy, MixtureAirWater, MixtureAirTraceGas, MixtureAirDroplets)
const MIXTURE_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX, MOIST_AIR_WATER_SUFFIX,
    MOIST_AIR_TRACE_GAS_SUFFIX, MOIST_AIR_DROPLET_SUFFIX)
const MIXTURE_SOURCE_PORT = (MixtureSourceEnergy, MixtureSourceWater, MixtureSourceTraceGas, MixtureSourceDroplets)
const MIXTURE_SOURCE_PORT_SUFFIXES =
    ("", MOIST_AIR_WATER_SUFFIX, MOIST_AIR_TRACE_GAS_SUFFIX, MOIST_AIR_DROPLET_SUFFIX)

# 조성 (x_w, x_g, r_d) 묶음의 타입이다. 실수와 이중수가 섞일 수 있다.
const MixtureFractions = Tuple{Any, Any, Any}

"""
    MoistAirMixtureProperties

혼합 습공기 물성이다. `moist_air`는 건공기와 수증기의 물성 (`MoistAirProperties`)이고 그 칸은 이 구조체에서 바로 읽을 수 있다.
- `tracks_trace_gas`: 미량 기체를 따라간다. 거짓이면 미량 기체 원천과 시작값을 모두 0으로 본다.
- `tracks_droplets`: 물방울을 따라간다. 거짓이면 응결수는 모두 빠져나가고 물방울 원천과 시작값을 0으로 본다.
- 미량 기체: R_g [J/(kg·K)], 0 °C 기준 h_g [J/kg], μ_g [Pa·s], k_g [W/(m·K)], c_p,g [J/(kg·K)], Pr_g, ∫dh_g/T,
  확산 계수 D_g [m²/s], 원자료의 0 °C 엔탈피 h_g,ref [J/kg].
- 물방울 (h_d = h_w − h_w_vap): c_p,d [J/(kg·K)], ∫dh_d/T.
"""
struct MoistAirMixtureProperties
    moist_air::MoistAirProperties
    tracks_trace_gas::Bool
    tracks_droplets::Bool
    trace_gas_constant_J_kgK::Float64
    trace_gas_enthalpy_J_kg::Vector{Float64}
    trace_gas_viscosity_Pa_s::Vector{Float64}
    trace_gas_conductivity_W_mK::Vector{Float64}
    trace_gas_specific_heat_J_kgK::Vector{Float64}
    trace_gas_prandtl::Vector{Float64}
    trace_gas_entropy_integral_J_kgK::Vector{Float64}
    trace_gas_diffusivity_m2_s::Float64
    trace_gas_reference_enthalpy_J_kg::Float64
    droplet_specific_heat_J_kgK::Vector{Float64}
    droplet_entropy_integral_J_kgK::Vector{Float64}
end

@inline function Base.getproperty(air::MoistAirMixtureProperties, name::Symbol)
    if hasfield(MoistAirMixtureProperties, name)
        return getfield(air, name)
    end
    return getfield(getfield(air, :moist_air), name)
end

const TRACE_GAS_MODELS = (:none, :track_fraction, :track_properties)

"""
    MoistAirMixtureProperties(; trace_gas_model=:none, enable_droplets=false, trace_gas_constant_J_kgK=188.923,
        trace_gas_enthalpy_J_kg, trace_gas_viscosity_Pa_s, trace_gas_conductivity_W_mK,
        trace_gas_diffusivity_m2_s=16e-6, keywords...)

나머지 키워드는 `MoistAirProperties`와 같다. `:track_fraction`은 미량 기체의 h, μ, k 표로 건공기 표를 쓰고
`:track_properties`는 지정한 표를 쓴다 (꼭 적는다). `:none`이면 R_g = R_a다.
c_p,d와 ∫dh_d/T는 h_w − h_w_vap 표에서 계산한다. 검사: R_g, D_g > 0, 표의 길이, h_g 증가, μ_g, k_g > 0.
"""
function MoistAirMixtureProperties(; trace_gas_model=:none, enable_droplets=false, trace_gas_constant_J_kgK=188.923,
        trace_gas_enthalpy_J_kg=nothing, trace_gas_viscosity_Pa_s=nothing, trace_gas_conductivity_W_mK=nothing,
        trace_gas_diffusivity_m2_s=16e-6, keywords...)
    air = MoistAirProperties(; keywords...)
    trace_gas_model = liquid_choice(trace_gas_model, :trace_gas_model, TRACE_GAS_MODELS)
    enable_droplets = liquid_flag(enable_droplets, :enable_droplets)
    gas_constant = positive_liquid_parameter(trace_gas_constant_J_kgK, :trace_gas_constant_J_kgK)
    diffusivity = positive_liquid_parameter(trace_gas_diffusivity_m2_s, :trace_gas_diffusivity_m2_s)
    grid = air.temperatures_K
    count = length(grid)
    if trace_gas_model === :track_properties
        for (name, table) in ((:trace_gas_enthalpy_J_kg, trace_gas_enthalpy_J_kg),
                (:trace_gas_viscosity_Pa_s, trace_gas_viscosity_Pa_s),
                (:trace_gas_conductivity_W_mK, trace_gas_conductivity_W_mK))
            if table === nothing
                throw(ArgumentError("$name is required for trace_gas_model track_properties"))
            end
        end
        enthalpy = moist_air_increasing_table(trace_gas_enthalpy_J_kg, :trace_gas_enthalpy_J_kg, count)
        viscosity = moist_air_positive_table(trace_gas_viscosity_Pa_s, :trace_gas_viscosity_Pa_s, count)
        conductivity = moist_air_positive_table(trace_gas_conductivity_W_mK, :trace_gas_conductivity_W_mK, count)
        reference = moist_air_linear_lookup(grid, enthalpy, MOIST_AIR_ZERO_CELSIUS_K)
    else
        enthalpy = air.air_enthalpy_J_kg
        viscosity = air.air_viscosity_Pa_s
        conductivity = air.air_conductivity_W_mK
        reference = air.air_reference_enthalpy_J_kg
    end
    if trace_gas_model === :none
        gas_constant = air.dry_air_gas_constant_J_kgK
    end
    specific_heat = finite_difference_slope(enthalpy, grid)
    droplet_enthalpy = air.vapor_enthalpy_J_kg .- air.phase_change_enthalpy_J_kg
    return MoistAirMixtureProperties(air, trace_gas_model !== :none, enable_droplets, gas_constant,
        trace_gas_model === :track_properties ? enthalpy .- reference : enthalpy, viscosity, conductivity,
        specific_heat, specific_heat .* viscosity ./ conductivity, entropy_integral_table(enthalpy, grid), diffusivity,
        reference, finite_difference_slope(droplet_enthalpy, grid), entropy_integral_table(droplet_enthalpy, grid))
end

const DEFAULT_MOIST_AIR_MIXTURE = MoistAirMixtureProperties()

has_domain_parameters(::Type{MixtureAir}) = true
default_domain_parameters(::Type{MixtureAir}) = DEFAULT_MOIST_AIR_MIXTURE
has_domain_parameters(::Type{MixtureSourceEnergy}) = true
default_domain_parameters(::Type{MixtureSourceEnergy}) = DEFAULT_MOIST_AIR_MIXTURE
parameter_domain(::Type{MixtureSourceEnergy}) = MixtureAir

"""
    MoistAirMixturePropertiesMA(; keywords...)

포트 A의 혼합 습공기 연결 묶음에 물성 `MoistAirMixtureProperties(; keywords...)`를 제공한다. 유량은 0이다.
"""
struct MoistAirMixturePropertiesMA <: Component
    air::MoistAirMixtureProperties
end

MoistAirMixturePropertiesMA(; keywords...) = MoistAirMixturePropertiesMA(MoistAirMixtureProperties(; keywords...))

port_domains(::MoistAirMixturePropertiesMA) = MIXTURE_PORT
port_node_suffixes(::MoistAirMixturePropertiesMA) = MIXTURE_PORT_SUFFIXES
evaluate!(residual, jacobian, ::MoistAirMixturePropertiesMA, view, point, mode) = nothing
domain_parameter_source(component::MoistAirMixturePropertiesMA) = component.air

"""
    mixture_average(air_value, vapor_value, trace_value, x_w, x_g)

혼합 물성 C = (1 − x̂_w − x̂_g) C_a + x̂_w C_w + x̂_g C_g, x̂ = clamp(x, 0, 1)이다.
"""
@inline function mixture_average(air_value, vapor_value, trace_value, x_w, x_g)
    vapor = moist_air_fraction(x_w)
    trace = moist_air_fraction(x_g)
    return (1 - vapor - trace) * air_value + vapor * vapor_value + trace * trace_value
end

@inline moist_air_gas_constant(air::MoistAirMixtureProperties, x::MixtureFractions) =
    mixture_average(air.dry_air_gas_constant_J_kgK, air.vapor_gas_constant_J_kgK, air.trace_gas_constant_J_kgK,
        x[1], x[2])

@inline trace_gas_enthalpy(air::MoistAirMixtureProperties, T) =
    moist_air_linear_lookup(air.temperatures_K, air.trace_gas_enthalpy_J_kg, T)

# 습공기 1 kg의 엔탈피에 물방울의 r_d h_d를 더한다.
@inline moist_air_enthalpy(air::MoistAirMixtureProperties, T, x::MixtureFractions) =
    mixture_average(dry_air_enthalpy(air.moist_air, T), water_vapor_enthalpy(air.moist_air, T),
        trace_gas_enthalpy(air, T), x[1], x[2]) + x[3] * condensed_water_enthalpy(air.moist_air, T)

@inline function moist_air_specific_heat(air::MoistAirMixtureProperties, T, x::MixtureFractions)
    grid = air.temperatures_K
    return mixture_average(moist_air_nearest_lookup(grid, air.air_specific_heat_J_kgK, T),
        moist_air_nearest_lookup(grid, air.vapor_specific_heat_J_kgK, T),
        moist_air_nearest_lookup(grid, air.trace_gas_specific_heat_J_kgK, T), x[1], x[2]) +
        x[3] * moist_air_nearest_lookup(grid, air.droplet_specific_heat_J_kgK, T)
end

@inline function moist_air_entropy_integral(air::MoistAirMixtureProperties, T, x::MixtureFractions)
    grid = air.temperatures_K
    return mixture_average(moist_air_linear_lookup(grid, air.air_entropy_integral_J_kgK, T),
        moist_air_linear_lookup(grid, air.vapor_entropy_integral_J_kgK, T),
        moist_air_linear_lookup(grid, air.trace_gas_entropy_integral_J_kgK, T), x[1], x[2]) +
        x[3] * moist_air_linear_lookup(grid, air.droplet_entropy_integral_J_kgK, T)
end

moist_air_enthalpy_scale(air::MoistAirMixtureProperties) = air.atmospheric_air_specific_heat_J_kgK

# 몰분율 y_w = x_w R_w/R, y_g = x_g R_g/R.
@inline function mixture_mole_fractions(air::MoistAirMixtureProperties, x::MixtureFractions)
    gas_constant = moist_air_gas_constant(air, x)
    return x[1] * air.vapor_gas_constant_J_kgK / gas_constant, x[2] * air.trace_gas_constant_J_kgK / gas_constant
end

# 수송 물성의 몰분율 혼합 (끝값 외삽).
@inline function mixture_transport(air::MoistAirMixtureProperties, air_table, vapor_table, trace_table, T,
        x::MixtureFractions)
    grid = air.temperatures_K
    y_w, y_g = mixture_mole_fractions(air, x)
    return mixture_average(moist_air_nearest_lookup(grid, air_table, T), moist_air_nearest_lookup(grid, vapor_table, T),
        moist_air_nearest_lookup(grid, trace_table, T), y_w, y_g)
end

@inline moist_air_viscosity(air::MoistAirMixtureProperties, T, x::MixtureFractions) =
    mixture_transport(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, air.trace_gas_viscosity_Pa_s, T, x)

@inline function moist_air_pipe_properties(air::MoistAirMixtureProperties, T, x::MixtureFractions)
    conductivity = mixture_transport(air, air.air_conductivity_W_mK, air.vapor_conductivity_W_mK,
        air.trace_gas_conductivity_W_mK, T, x)
    prandtl = mixture_transport(air, air.air_prandtl, air.vapor_prandtl, air.trace_gas_prandtl, T, x)
    return moist_air_specific_heat(air, T, x), moist_air_viscosity(air, T, x), conductivity, prandtl
end

# 벽 응결 (관)의 습도비와 건조 기체 1 kg마다의 엔탈피. 건조 기체는 건공기와 미량 기체다.
moist_air_humidity_ratio(x::MixtureFractions) = moist_air_humidity_ratio(x[1])
dry_air_mass_fraction(x::MixtureFractions) = dry_air_mass_fraction(x[1])

@inline function moist_air_dry_basis_enthalpy(air::MoistAirMixtureProperties, T, humidity_ratio, x_in::MixtureFractions)
    dry_fraction = dry_air_mass_fraction(x_in)
    trace_ratio = x_in[2] / dry_fraction
    droplet_ratio = x_in[3] / dry_fraction
    dry_enthalpy = dry_air_enthalpy(air.moist_air, T)
    return dry_enthalpy + (trace_gas_enthalpy(air, T) - dry_enthalpy) * trace_ratio +
        humidity_ratio * (water_vapor_enthalpy(air.moist_air, T) + air.phase_change_reference_enthalpy_J_kg) +
        droplet_ratio * condensed_water_enthalpy(air.moist_air, T)
end

condensed_water_enthalpy(air::MoistAirMixtureProperties, T) = condensed_water_enthalpy(air.moist_air, T)

"""
    mixture_saturation_humidity(air, p, T, saturation_humidity, trace_ratio)

포화 비습도 x_ws다. 건조 기체의 기체 상수 R_ag = R_a + (x_g/x_ag)(R_g − R_a) (`trace_ratio` = x_g/x_ag)이고
p_ws_ratio = p/p_ws(T) ≥ RH_ws이면 R_ag/(R_ag + R_w (p_ws_ratio/RH_ws − 1)), 아니면 1이다.
"""
@inline function mixture_saturation_humidity(air::MoistAirMixtureProperties, p, T, saturation_humidity, trace_ratio)
    ratio = saturation_pressure_ratio(air.moist_air, p, T)
    R_a = air.dry_air_gas_constant_J_kgK
    dry_constant = R_a + trace_ratio * (air.trace_gas_constant_J_kgK - R_a)
    if ratio < saturation_humidity
        return one(ratio) + zero(dry_constant)
    end
    return dry_constant / (dry_constant + air.vapor_gas_constant_J_kgK * (ratio / saturation_humidity - 1))
end

moist_air_wall_saturation_ratio(air::MoistAirMixtureProperties, p, T_H, saturation_humidity, x_in::MixtureFractions) =
    moist_air_humidity_ratio(mixture_saturation_humidity(air, p, T_H, saturation_humidity,
        x_in[2] / dry_air_mass_fraction(x_in)))

const TRACE_GAS_SPECS = (:mass_fraction, :mole_fraction)

"""
    mixture_mass_fractions(air, p, T, humidity_spec, humidity_value, trace_gas_spec, trace_gas_value;
        saturation_humidity=1) -> (x_w, x_g)

습도 지정과 미량 기체 지정 (질량 분율 또는 몰분율)에서 질량 분율을 계산한다 (Simscape `mass_fractions`).
수증기를 먼저 정하고 미량 기체는 남은 몫을 넘지 않게 자른다. 습도 지정의 뜻은 `moist_air_specific_humidity`와 같다.
미량 기체를 따라가지 않으면 x_g = 0이다. p [Pa], T [K]는 실수다.
"""
function mixture_mass_fractions(air::MoistAirMixtureProperties, p, T, humidity_spec::Symbol, humidity_value,
        trace_gas_spec::Symbol, trace_gas_value; saturation_humidity=1.0)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    R_g = air.trace_gas_constant_J_kgK
    by_mass = trace_gas_spec === :mass_fraction
    trace = air.tracks_trace_gas ? max(trace_gas_value, 0.0) : 0.0
    ratio = saturation_pressure_ratio(air.moist_air, p, T)
    saturation_mole_fraction = min(saturation_humidity / ratio, 1.0)

    # 몰분율 y_w와 미량 기체 지정값 g에서 (x_w, x_g). 미량 기체는 1 − y_w까지다.
    function from_mole_fraction(y_w, g)
        largest_trace = (1 - y_w) * R_w / (R_w + y_w * (R_g - R_w))
        if by_mass
            if g < largest_trace
                return y_w * (R_a + g * (R_g - R_a)) / (R_w + y_w * (R_a - R_w)), g
            end
        elseif g < 1 - y_w
            total = (1 - y_w - g) / R_a + y_w / R_w + g / R_g
            return y_w / R_w / total, g / R_g / total
        end
        return 1 - largest_trace, largest_trace
    end

    if humidity_spec === :relative_humidity || humidity_spec === :mole_fraction
        mole_fraction = humidity_spec === :relative_humidity ? humidity_value / ratio : humidity_value
        return from_mole_fraction(clamp(mole_fraction, 0.0, saturation_mole_fraction), trace)
    end
    if humidity_spec === :specific_humidity || humidity_spec === :humidity_ratio
        # 포화를 자르지 않은 비습도: 포화는 미량 기체에 따라 다르므로 아래에서 자른다.
        specific = clamp(humidity_value, 0.0, 1.0)
        if humidity_spec === :humidity_ratio
            specific = humidity_ratio_to_specific_humidity(humidity_value)
        end
        x_w = min(specific, first(from_mole_fraction(saturation_mole_fraction, trace)))
        if by_mass
            return x_w, min(trace, 1 - x_w)
        end
        largest_mole_fraction = (1 - x_w) * R_g / (R_g + x_w * (R_w - R_g))
        if trace < largest_mole_fraction
            return x_w, trace * (R_a + x_w * (R_w - R_a)) / (R_g + trace * (R_a - R_g))
        end
        return x_w, 1 - x_w
    end

    # 습구 온도: 단열 포화 식. Δh = h(T) − h(T_w), y = y_ws(T_w), h_v = h_w_vap(T_w).
    dry = air.moist_air
    wet_bulb_K = clamp(humidity_value, 0.0, min(T, saturation_temperature(dry, p, saturation_humidity)))
    y = min(saturation_humidity / saturation_pressure_ratio(dry, p, wet_bulb_K), 1.0)
    latent = moist_air_linear_lookup(dry.temperatures_K, dry.phase_change_enthalpy_J_kg, wet_bulb_K)
    air_rise = dry_air_enthalpy(dry, T) - dry_air_enthalpy(dry, wet_bulb_K)
    vapor_rise = water_vapor_enthalpy(dry, T) - water_vapor_enthalpy(dry, wet_bulb_K)
    trace_rise = trace_gas_enthalpy(air, T) - trace_gas_enthalpy(air, wet_bulb_K)
    largest_trace = (1 - y) * R_w * (latent + vapor_rise) /
        ((R_w + y * (R_g - R_w)) * latent + (1 - y) * R_w * (vapor_rise - trace_rise))
    if by_mass
        if trace >= largest_trace
            return max(1 - largest_trace, 0.0), largest_trace
        end
        numerator = y * (R_a + trace * (R_g - R_a)) * latent -
            (1 - y) * R_w * (air_rise + trace * (trace_rise - air_rise))
        denominator = (R_w + y * (R_a - R_w)) * latent - (1 - y) * R_w * (air_rise - vapor_rise)
        return max(numerator / denominator, 0.0), trace
    end
    largest_mole_fraction = (1 - y) * (latent + vapor_rise) / R_w /
        (latent / R_w + (1 - y) * (vapor_rise / R_w - trace_rise / R_g))
    if trace >= largest_mole_fraction
        return 1 - largest_trace, largest_trace
    end
    numerator = y * latent / R_w - (1 - y) * (air_rise / R_a + trace * (trace_rise / R_g - air_rise / R_a))
    denominator = latent / R_w - (1 - y) * (air_rise / R_a - vapor_rise / R_w)
    y_w = max(numerator / denominator, 0.0)
    total = (1 - y_w - trace) / R_a + y_w / R_w + trace / R_g
    return y_w / R_w / total, trace / R_g / total
end
