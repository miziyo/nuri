# 습공기 분야의 물성 (온도 1차원 표)과 Moist Air Properties (MA) 블록을 정의한다.
# 미량 기체와 물방울이 없는 기본 사양이다 (명세 059e1). 물성 함수는 실수와 이중수 (`LocalDual`)를 모두 받는다.

"""
    MoistAirProperties

습공기 연결 묶음이 공유하는 물성이다. Moist Air Properties (MA) 블록의 원자료에서 블록 식으로 만든 표를 가진다.

- 온도 격자 T [K]와 표: ln p_ws [ln Pa], h_w_vap [J/kg], 0 °C 기준 h_a, h_w [J/kg], μ_a, μ_w [Pa·s],
  k_a, k_w [W/(m·K)], c_p,a, c_p,w [J/(kg·K)], Pr_a, Pr_w, ∫dh/T의 a, w [J/(kg·K)].
- 스칼라: R_a, R_w [J/(kg·K)], D_w [m²/s], p_min, p_max [Pa], T_min, T_max [K], p_atm [Pa], T_atm [K],
  ρ_a,atm [kg/m³], c_p,a,atm [J/(kg·K)], k_a,atm [W/(m·K)], 원자료의 0 °C 값 h_a_ref, h_w_ref, h_w_vap_ref [J/kg].
"""
struct MoistAirProperties
    dry_air_gas_constant_J_kgK::Float64
    vapor_gas_constant_J_kgK::Float64
    temperatures_K::Vector{Float64}
    log_saturation_pressure::Vector{Float64}
    phase_change_enthalpy_J_kg::Vector{Float64}
    air_enthalpy_J_kg::Vector{Float64}
    vapor_enthalpy_J_kg::Vector{Float64}
    air_viscosity_Pa_s::Vector{Float64}
    vapor_viscosity_Pa_s::Vector{Float64}
    air_conductivity_W_mK::Vector{Float64}
    vapor_conductivity_W_mK::Vector{Float64}
    air_specific_heat_J_kgK::Vector{Float64}
    vapor_specific_heat_J_kgK::Vector{Float64}
    air_prandtl::Vector{Float64}
    vapor_prandtl::Vector{Float64}
    air_entropy_integral_J_kgK::Vector{Float64}
    vapor_entropy_integral_J_kgK::Vector{Float64}
    vapor_diffusivity_m2_s::Float64
    minimum_pressure_Pa::Float64
    maximum_pressure_Pa::Float64
    minimum_temperature_K::Float64
    maximum_temperature_K::Float64
    atmospheric_pressure_Pa::Float64
    atmospheric_temperature_K::Float64
    atmospheric_air_density_kg_m3::Float64
    atmospheric_air_specific_heat_J_kgK::Float64
    atmospheric_air_conductivity_W_mK::Float64
    air_reference_enthalpy_J_kg::Float64
    vapor_reference_enthalpy_J_kg::Float64
    phase_change_reference_enthalpy_J_kg::Float64
end

"""
    moist_air_segment(grid, x)

표 조회의 칸 번호 i (격자 [T_i, T_{i+1}])를 반환한다. 격자 밖은 끝 칸이다 (선형 외삽). 비교는 값만 쓴다.
"""
@inline function moist_air_segment(grid, x)
    last_segment = length(grid) - 1
    index = searchsortedlast(grid, dual_value(x))
    return clamp(index, 1, last_segment)
end

"""
    moist_air_linear_lookup(grid, values, x)

선형 보간과 선형 외삽이다 (Simscape `tablelookup`, linear/linear). 칸 i에서 y = y_i + s (x − x_i),
s = (y_{i+1} − y_i)/(x_{i+1} − x_i)다. 이중수를 넣으면 편미분은 칸 기울기 s다.
"""
@inline function moist_air_linear_lookup(grid, values, x)
    i = moist_air_segment(grid, x)
    slope = (values[i + 1] - values[i]) / (grid[i + 1] - grid[i])
    return values[i] + slope * (x - grid[i])
end

"""
    moist_air_nearest_lookup(grid, values, x)

선형 보간과 끝값 외삽이다 (Simscape `tablelookup`, linear/nearest). 격자 밖에서 편미분은 0이다.
"""
@inline function moist_air_nearest_lookup(grid, values, x)
    if x <= grid[1]
        return values[1] + zero(x)
    end
    if x >= grid[end]
        return values[end] + zero(x)
    end
    return moist_air_linear_lookup(grid, values, x)
end

"""
    finite_difference_slope(values, grid)

Simscape Moist Air Properties 블록의 `finiteDifference`다. 양 끝은 한쪽 1차 차분이다.
안쪽 절점은 불균등 3점 중심 차분이다:
dF/dx = c₋ F_{i−1} + c₀ F_i + c₊ F_{i+1}, Δ₋ = x_i − x_{i−1}, Δ₊ = x_{i+1} − x_i,
c₋ = −Δ₊/(Δ₋ (Δ₋ + Δ₊)), c₀ = (Δ₊ − Δ₋)/(Δ₋ Δ₊), c₊ = Δ₋/(Δ₊ (Δ₋ + Δ₊)).
"""
function finite_difference_slope(values, grid)
    count = length(grid)
    slopes = zeros(count)
    if count == 2
        slope = (values[2] - values[1]) / (grid[2] - grid[1])
        slopes .= slope
        return slopes
    end
    slopes[1] = (values[2] - values[1]) / (grid[2] - grid[1])
    slopes[count] = (values[count] - values[count - 1]) / (grid[count] - grid[count - 1])
    for i in 2:(count - 1)
        delta_minus = grid[i] - grid[i - 1]
        delta_plus = grid[i + 1] - grid[i]
        weight_minus = -delta_plus / delta_minus / (delta_minus + delta_plus)
        weight_center = (delta_plus - delta_minus) / (delta_minus * delta_plus)
        weight_plus = delta_minus / delta_plus / (delta_minus + delta_plus)
        slopes[i] = weight_minus * values[i - 1] + weight_center * values[i] + weight_plus * values[i + 1]
    end
    return slopes
end

"""
    entropy_integral_table(enthalpy, grid)

∫dh/T 표다 (블록 식): 첫 값 0, 칸마다 Δh · ln(T_{i+1}/T_i)/ΔT를 누적한다.
"""
function entropy_integral_table(enthalpy, grid)
    integral = zeros(length(grid))
    for i in 1:(length(grid) - 1)
        segment_weight = log(grid[i + 1] / grid[i]) / (grid[i + 1] - grid[i])
        integral[i + 1] = integral[i] + (enthalpy[i + 1] - enthalpy[i]) * segment_weight
    end
    return integral
end

# 표 원자료 검사: 길이, 양수, 증가.
function moist_air_table(values, name, count)
    if !isa(values, AbstractVector) || !all(v -> isa(v, Real), values)
        throw(ArgumentError("$name must be a vector of real numbers"))
    end
    table = collect(Float64, values)
    if length(table) != count
        throw(ArgumentError("$name must have the same length as temperatures_K"))
    end
    if !all(isfinite, table)
        throw(ArgumentError("$name must be finite"))
    end
    return table
end

function moist_air_positive_table(values, name, count)
    table = moist_air_table(values, name, count)
    if any(v -> v <= 0, table)
        throw(ArgumentError("$name must be positive"))
    end
    return table
end

function moist_air_increasing_table(values, name, count)
    table = moist_air_table(values, name, count)
    if any(d -> d <= 0, diff(table))
        throw(ArgumentError("$name must be strictly increasing"))
    end
    return table
end

const DEFAULT_MOIST_AIR_RAW_TABLES = moist_air_raw_tables()

"""
    MoistAirProperties(; temperatures_K, saturation_pressure_Pa, phase_change_enthalpy_J_kg, air_enthalpy_J_kg,
        vapor_enthalpy_J_kg, air_viscosity_Pa_s, vapor_viscosity_Pa_s, air_conductivity_W_mK,
        vapor_conductivity_W_mK, dry_air_gas_constant_J_kgK=287.047, vapor_gas_constant_J_kgK=461.523,
        vapor_diffusivity_m2_s=25e-6, minimum_pressure_Pa=1000, maximum_pressure_Pa=Inf,
        minimum_temperature_K=216.6, maximum_temperature_K=623.15, atmospheric_pressure_Pa=101325,
        atmospheric_temperature_K=293.15)

Moist Air Properties (MA) 블록의 물성이다. 표 원자료의 기본값은 `moist_air_raw_tables()` (공개 물성식)다.
파생 표 (블록 식):
- h_a ← h_a − h_a(0 °C), h_w ← h_w − h_w(0 °C) (선형 보간 값을 뺀다), ln p_ws = ln(p_ws/1 Pa),
- c_p = finiteDifference(h, T) (원자료 h로 계산), Pr = c_p μ/k, ∫dh/T (원자료 h로 계산),
- ρ_a,atm = p_atm/(R_a T_atm), c_p,a,atm와 k_a,atm는 T_atm에서 선형 보간 (끝값 외삽).
검사: 격자 길이 ≥ 2와 증가, T, h_a, h_w, p_ws의 증가, p_ws, h_w_vap, μ, k > 0, R_a, R_w, D_w, p_min > 0,
p_max > p_min, p_min ≤ p_atm ≤ p_max, T_min ≥ 격자 첫 값, T_max ≤ 격자 끝 값, T_max > T_min, T_min ≤ T_atm ≤ T_max.
"""
function MoistAirProperties(; temperatures_K=DEFAULT_MOIST_AIR_RAW_TABLES.temperature_K,
        saturation_pressure_Pa=DEFAULT_MOIST_AIR_RAW_TABLES.saturation_pressure_Pa,
        phase_change_enthalpy_J_kg=DEFAULT_MOIST_AIR_RAW_TABLES.phase_change_enthalpy_J_kg,
        air_enthalpy_J_kg=DEFAULT_MOIST_AIR_RAW_TABLES.air_enthalpy_J_kg,
        vapor_enthalpy_J_kg=DEFAULT_MOIST_AIR_RAW_TABLES.vapor_enthalpy_J_kg,
        air_viscosity_Pa_s=DEFAULT_MOIST_AIR_RAW_TABLES.air_viscosity_Pa_s,
        vapor_viscosity_Pa_s=DEFAULT_MOIST_AIR_RAW_TABLES.vapor_viscosity_Pa_s,
        air_conductivity_W_mK=DEFAULT_MOIST_AIR_RAW_TABLES.air_conductivity_W_mK,
        vapor_conductivity_W_mK=DEFAULT_MOIST_AIR_RAW_TABLES.vapor_conductivity_W_mK,
        dry_air_gas_constant_J_kgK=287.047, vapor_gas_constant_J_kgK=461.523, vapor_diffusivity_m2_s=25e-6,
        minimum_pressure_Pa=1000, maximum_pressure_Pa=Inf, minimum_temperature_K=216.6,
        maximum_temperature_K=623.15, atmospheric_pressure_Pa=101325, atmospheric_temperature_K=293.15)
    if !isa(temperatures_K, AbstractVector) || length(temperatures_K) < 2
        throw(ArgumentError("temperatures_K must be a vector with at least 2 values"))
    end
    count = length(temperatures_K)
    grid = moist_air_increasing_table(temperatures_K, :temperatures_K, count)
    saturation_pressure = moist_air_increasing_table(saturation_pressure_Pa, :saturation_pressure_Pa, count)
    if saturation_pressure[1] <= 0
        throw(ArgumentError("saturation_pressure_Pa must be positive"))
    end
    phase_change = moist_air_positive_table(phase_change_enthalpy_J_kg, :phase_change_enthalpy_J_kg, count)
    air_enthalpy = moist_air_increasing_table(air_enthalpy_J_kg, :air_enthalpy_J_kg, count)
    vapor_enthalpy = moist_air_increasing_table(vapor_enthalpy_J_kg, :vapor_enthalpy_J_kg, count)
    air_viscosity = moist_air_positive_table(air_viscosity_Pa_s, :air_viscosity_Pa_s, count)
    vapor_viscosity = moist_air_positive_table(vapor_viscosity_Pa_s, :vapor_viscosity_Pa_s, count)
    air_conductivity = moist_air_positive_table(air_conductivity_W_mK, :air_conductivity_W_mK, count)
    vapor_conductivity = moist_air_positive_table(vapor_conductivity_W_mK, :vapor_conductivity_W_mK, count)

    air_gas_constant = positive_liquid_parameter(dry_air_gas_constant_J_kgK, :dry_air_gas_constant_J_kgK)
    vapor_gas_constant = positive_liquid_parameter(vapor_gas_constant_J_kgK, :vapor_gas_constant_J_kgK)
    diffusivity = positive_liquid_parameter(vapor_diffusivity_m2_s, :vapor_diffusivity_m2_s)
    minimum_pressure = positive_liquid_parameter(minimum_pressure_Pa, :minimum_pressure_Pa)
    maximum_pressure = upper_limit_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    minimum_temperature = positive_liquid_parameter(minimum_temperature_K, :minimum_temperature_K)
    maximum_temperature = positive_liquid_parameter(maximum_temperature_K, :maximum_temperature_K)
    atmospheric_pressure = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    atmospheric_temperature = positive_liquid_parameter(atmospheric_temperature_K, :atmospheric_temperature_K)
    if maximum_pressure <= minimum_pressure
        throw(ArgumentError("maximum_pressure_Pa must exceed minimum_pressure_Pa"))
    end
    if atmospheric_pressure < minimum_pressure || atmospheric_pressure > maximum_pressure
        throw(ArgumentError("atmospheric_pressure_Pa must lie between minimum and maximum pressure"))
    end
    if minimum_temperature < grid[1]
        throw(ArgumentError("minimum_temperature_K must not be below the first table temperature"))
    end
    if maximum_temperature > grid[end]
        throw(ArgumentError("maximum_temperature_K must not exceed the last table temperature"))
    end
    if maximum_temperature <= minimum_temperature
        throw(ArgumentError("maximum_temperature_K must exceed minimum_temperature_K"))
    end
    if atmospheric_temperature < minimum_temperature || atmospheric_temperature > maximum_temperature
        throw(ArgumentError("atmospheric_temperature_K must lie between minimum and maximum temperature"))
    end

    # 0 °C 기준 엔탈피 (블록의 T_ref = 0 °C 선형 조회).
    reference_temperature_K = MOIST_AIR_ZERO_CELSIUS_K
    air_reference = moist_air_linear_lookup(grid, air_enthalpy, reference_temperature_K)
    vapor_reference = moist_air_linear_lookup(grid, vapor_enthalpy, reference_temperature_K)
    phase_change_reference = moist_air_linear_lookup(grid, phase_change, reference_temperature_K)

    # 비열, 프란틀 수, 엔트로피 적분 (원자료 h에서).
    air_specific_heat = finite_difference_slope(air_enthalpy, grid)
    vapor_specific_heat = finite_difference_slope(vapor_enthalpy, grid)
    air_prandtl = air_specific_heat .* air_viscosity ./ air_conductivity
    vapor_prandtl = vapor_specific_heat .* vapor_viscosity ./ vapor_conductivity
    air_entropy_integral = entropy_integral_table(air_enthalpy, grid)
    vapor_entropy_integral = entropy_integral_table(vapor_enthalpy, grid)

    # 대기 상태의 건공기 값.
    atmospheric_density = atmospheric_pressure / air_gas_constant / atmospheric_temperature
    atmospheric_specific_heat = moist_air_nearest_lookup(grid, air_specific_heat, atmospheric_temperature)
    atmospheric_conductivity = moist_air_nearest_lookup(grid, air_conductivity, atmospheric_temperature)

    return MoistAirProperties(air_gas_constant, vapor_gas_constant, grid, log.(saturation_pressure), phase_change,
        air_enthalpy .- air_reference, vapor_enthalpy .- vapor_reference, air_viscosity, vapor_viscosity,
        air_conductivity, vapor_conductivity, air_specific_heat, vapor_specific_heat, air_prandtl, vapor_prandtl,
        air_entropy_integral, vapor_entropy_integral, diffusivity, minimum_pressure, maximum_pressure,
        minimum_temperature, maximum_temperature, atmospheric_pressure, atmospheric_temperature,
        atmospheric_density, atmospheric_specific_heat, atmospheric_conductivity, air_reference, vapor_reference,
        phase_change_reference)
end

"""
    DEFAULT_MOIST_AIR

Moist Air Properties (MA) 블록이 없는 습공기 연결 묶음의 물성이다. 표는 공개 물성식으로 만든 원자료
(`moist_air_raw_tables`)이고 스칼라는 Simscape 블록 기본값과 같다.
"""
const DEFAULT_MOIST_AIR = MoistAirProperties()

has_domain_parameters(::Type{MoistAir}) = true
default_domain_parameters(::Type{MoistAir}) = DEFAULT_MOIST_AIR
has_domain_parameters(::Type{MoistAirSourceEnergy}) = true
default_domain_parameters(::Type{MoistAirSourceEnergy}) = DEFAULT_MOIST_AIR
parameter_domain(::Type{MoistAirSourceEnergy}) = MoistAir

"""
    moist_air_fraction(x_w)

혼합 물성에 쓰는 비습도 x̂ = clamp(x_w, 0, 1)이다 (Simscape `limit(x, 0, 1, false)`).
"""
@inline function moist_air_fraction(x_w)
    if x_w <= 0
        return zero(x_w)
    end
    if x_w >= 1
        return one(x_w)
    end
    return x_w
end

"""
    moist_air_mixture(air_value, vapor_value, x_w)

혼합 물성 C = (1 − x̂) C_a + x̂ C_w, x̂ = clamp(x_w, 0, 1)이다.
"""
@inline function moist_air_mixture(air_value, vapor_value, x_w)
    fraction = moist_air_fraction(x_w)
    return (1 - fraction) * air_value + fraction * vapor_value
end

"""
    moist_air_gas_constant(air, x_w)

혼합 기체 상수 R = (1 − x̂) R_a + x̂ R_w [J/(kg·K)]다.
"""
moist_air_gas_constant(air::MoistAirProperties, x_w) =
    moist_air_mixture(air.dry_air_gas_constant_J_kgK, air.vapor_gas_constant_J_kgK, x_w)

"""
    dry_air_enthalpy(air, T), water_vapor_enthalpy(air, T)

건공기와 수증기의 0 °C 기준 비엔탈피 [J/kg]다 (선형 보간과 선형 외삽).
"""
dry_air_enthalpy(air::MoistAirProperties, T) = moist_air_linear_lookup(air.temperatures_K, air.air_enthalpy_J_kg, T)
water_vapor_enthalpy(air::MoistAirProperties, T) =
    moist_air_linear_lookup(air.temperatures_K, air.vapor_enthalpy_J_kg, T)

"""
    condensed_water_enthalpy(air, T)

응결수 (액체 또는 얼음)의 비엔탈피 h_d = h_w − h_w_vap [J/kg]다.
"""
condensed_water_enthalpy(air::MoistAirProperties, T) =
    water_vapor_enthalpy(air, T) - moist_air_linear_lookup(air.temperatures_K, air.phase_change_enthalpy_J_kg, T)

"""
    moist_air_enthalpy(air, T, x_w)

습공기 비엔탈피 h = (1 − x̂) h_a(T) + x̂ h_w(T) [J/kg]다.
"""
moist_air_enthalpy(air::MoistAirProperties, T, x_w) =
    moist_air_mixture(dry_air_enthalpy(air, T), water_vapor_enthalpy(air, T), x_w)

"""
    moist_air_specific_heat(air, T, x_w)

습공기 정압 비열 c_p = (1 − x̂) c_p,a(T) + x̂ c_p,w(T) [J/(kg·K)]다 (c_p 표, 끝값 외삽).
"""
function moist_air_specific_heat(air::MoistAirProperties, T, x_w)
    air_heat = moist_air_nearest_lookup(air.temperatures_K, air.air_specific_heat_J_kgK, T)
    vapor_heat = moist_air_nearest_lookup(air.temperatures_K, air.vapor_specific_heat_J_kgK, T)
    return moist_air_mixture(air_heat, vapor_heat, x_w)
end

"""
    log_saturation_pressure(air, T)

ln(p_ws/1 Pa)의 선형 조회다.
"""
log_saturation_pressure(air::MoistAirProperties, T) =
    moist_air_linear_lookup(air.temperatures_K, air.log_saturation_pressure, T)

"""
    saturation_pressure_ratio(air, p, T)

p/p_ws(T) = exp(ln p − ln p_ws(T))다 (p [Pa]). Newton 반복 중의 p ≤ 1 Pa에서는 `protected_log`를 쓴다.
"""
saturation_pressure_ratio(air::MoistAirProperties, p, T) = exp(protected_log(p) - log_saturation_pressure(air, T))

"""
    saturation_temperature(air, p, saturation_humidity=1)

포화 온도 T_ws [K]: ln p_ws(T) = ln(p/RH_ws)를 표의 역조회 (선형 보간과 외삽)로 푼다.
"""
function saturation_temperature(air::MoistAirProperties, p, saturation_humidity=1.0)
    return moist_air_linear_lookup(air.log_saturation_pressure, air.temperatures_K, log(p / saturation_humidity))
end

"""
    saturation_specific_humidity(air, p, T, saturation_humidity=1)

포화 비습도 x_ws다 (미량 기체 없음). p_ws_ratio = p/p_ws(T), y_ws = min(RH_ws/p_ws_ratio, 1),
x_ws = y_ws R_a/(R_w + y_ws (R_a − R_w))다.
"""
function saturation_specific_humidity(air::MoistAirProperties, p, T, saturation_humidity=1.0)
    ratio = saturation_pressure_ratio(air, p, T)
    mole_fraction = saturation_humidity / ratio
    if mole_fraction >= 1
        mole_fraction = one(mole_fraction)
    end
    return mole_fraction_to_specific_humidity(air, mole_fraction)
end

"""
    mole_fraction_to_specific_humidity(air, y_w)

수증기 몰분율 y_w에서 비습도 x_w = y_w R_a/(R_w + y_w (R_a − R_w))다.
"""
function mole_fraction_to_specific_humidity(air::MoistAirProperties, y_w)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    return y_w * R_a / (R_w + y_w * (R_a - R_w))
end

# 건공기 (와 미량 기체) 질량 분율의 하한 보호 문턱 (Simscape x_ag_min).
const MOIST_AIR_DRY_FRACTION_MINIMUM = 0.01

"""
    dry_air_mass_fraction(x_w)

건공기 질량 분율 x_ag = 1 − x_w의 보호 꼴이다 (Simscape `dry_air_trace_gas_fraction`, x_min = 0.01):
x_ag ≥ x_min이면 x_ag, −10 x_min ≤ x_ag < x_min이면 x_min exp((x_ag − x_min)/x_min), 그 아래는 x_min e⁻¹¹다.
"""
function dry_air_mass_fraction(x_w)
    minimum_fraction = MOIST_AIR_DRY_FRACTION_MINIMUM
    dry_fraction = 1 - x_w
    if dry_fraction >= minimum_fraction
        return dry_fraction
    end
    if dry_fraction >= -10 * minimum_fraction
        return minimum_fraction * exp((dry_fraction - minimum_fraction) / minimum_fraction)
    end
    return minimum_fraction * exp(-11.0) + zero(x_w)
end

"""
    humidity_ratio_to_specific_humidity(humidity_ratio)

습도비 HR에서 비습도 x_w다 (포화를 자르지 않음): x_ag = 1/(1 + max(HR, 0)), t = (ln(x_ag/x_min) + 1) x_min일 때
1 (t < 0), 1 − t (t < x_min), 1 − x_ag (그 밖)이다.
"""
function humidity_ratio_to_specific_humidity(humidity_ratio)
    minimum_fraction = MOIST_AIR_DRY_FRACTION_MINIMUM
    dry_fraction = 1 / (1 + max(humidity_ratio, 0.0))
    protected_fraction = (log(dry_fraction / minimum_fraction) + 1) * minimum_fraction
    if protected_fraction < 0
        return 1.0
    elseif protected_fraction < minimum_fraction
        return 1 - protected_fraction
    end
    return 1 - dry_fraction
end

"""
    moist_air_specific_humidity(air, p, T, spec, value; saturation_humidity=1)

습도 지정에서 비습도 x_w를 계산한다 (Simscape `mass_fractions`, 미량 기체 없음). p [Pa], T [K].
spec과 value:
- `:relative_humidity` (RH): y_w = RH/(p/p_ws), y = clamp(y_w, 0, y_ws), x_w = y R_a/(R_w + y (R_a − R_w)).
- `:mole_fraction` (y_w): 같은 식에 y_w를 넣는다.
- `:specific_humidity` (x_w): min(clamp(x_w, 0, 1), x_ws).
- `:humidity_ratio` (HR): x_ag = 1/(1 + max(HR, 0)), t = (ln(x_ag/x_min) + 1) x_min,
  x_w = 1 (t < 0), 1 − t (t < x_min), 1 − x_ag (그 밖). 그리고 min(x_w, x_ws) (`humidity_ratio_to_specific_humidity`).
- `:wet_bulb_temperature` (T_w [K]): T_w,lim = clamp(T_w, 0, min(T, T_ws(p))), y = y_ws(T_w,lim),
  h_v = h_w_vap(T_w,lim), Δh = h(T) − h(T_w,lim)일 때
  x_w = max(0, (y R_a h_v − (1 − y) R_w Δh_a)/((R_w + y (R_a − R_w)) h_v − (1 − y) R_w (Δh_a − Δh_w))).
"""
function moist_air_specific_humidity(air::MoistAirProperties, p, T, spec::Symbol, value;
        saturation_humidity=1.0)
    R_a = air.dry_air_gas_constant_J_kgK
    R_w = air.vapor_gas_constant_J_kgK
    saturation = saturation_specific_humidity(air, p, T, saturation_humidity)
    if spec === :relative_humidity || spec === :mole_fraction
        ratio = saturation_pressure_ratio(air, p, T)
        saturation_mole_fraction = min(saturation_humidity / ratio, 1.0)
        mole_fraction = spec === :relative_humidity ? value / ratio : value
        limited = clamp(mole_fraction, 0.0, saturation_mole_fraction)
        return mole_fraction_to_specific_humidity(air, limited)
    end
    if spec === :specific_humidity
        return min(clamp(value, 0.0, 1.0), saturation)
    end
    if spec === :humidity_ratio
        return min(humidity_ratio_to_specific_humidity(value), saturation)
    end
    if spec === :wet_bulb_temperature
        saturation_temperature_K = saturation_temperature(air, p, saturation_humidity)
        wet_bulb_K = clamp(value, 0.0, min(T, saturation_temperature_K))
        wet_ratio = saturation_pressure_ratio(air, p, wet_bulb_K)
        y = min(saturation_humidity / wet_ratio, 1.0)
        latent = moist_air_linear_lookup(air.temperatures_K, air.phase_change_enthalpy_J_kg, wet_bulb_K)
        air_rise = dry_air_enthalpy(air, T) - dry_air_enthalpy(air, wet_bulb_K)
        vapor_rise = water_vapor_enthalpy(air, T) - water_vapor_enthalpy(air, wet_bulb_K)
        # 미량 기체 없음: 미량 기체 표는 건공기 표와 같다 (Δh_g = Δh_a).
        trace_limit = (1 - y) * R_w * (latent + vapor_rise) /
            ((R_w + y * (R_a - R_w)) * latent + (1 - y) * R_w * (vapor_rise - air_rise))
        if trace_limit <= 0
            return 1 - trace_limit
        end
        numerator = y * R_a * latent - (1 - y) * R_w * air_rise
        denominator = (R_w + y * (R_a - R_w)) * latent - (1 - y) * R_w * (air_rise - vapor_rise)
        return max(numerator / denominator, 0.0)
    end
    throw(ArgumentError("humidity spec must be relative_humidity, mole_fraction, specific_humidity, " *
                        "humidity_ratio or wet_bulb_temperature"))
end

"""
    MoistAirPropertiesMA(; keywords...)

포트 A의 습공기 연결 묶음에 물성 `MoistAirProperties(; keywords...)`를 제공한다. 유량은 0이다.
같은 습공기 절점과 부품을 따라 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct MoistAirPropertiesMA <: Component
    air::MoistAirProperties
end

MoistAirPropertiesMA(; keywords...) = MoistAirPropertiesMA(MoistAirProperties(; keywords...))

port_domains(::MoistAirPropertiesMA) = (MoistAir, MoistAirEnergy, MoistAirWater)
port_node_suffixes(::MoistAirPropertiesMA) = ("", THERMAL_LIQUID_ENERGY_SUFFIX, MOIST_AIR_WATER_SUFFIX)
evaluate!(residual, jacobian, ::MoistAirPropertiesMA, view, point, mode) = nothing
domain_parameter_source(component::MoistAirPropertiesMA) = component.air
