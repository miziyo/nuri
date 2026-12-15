# 열액체 분야의 물성표 (온도-압력 2차원), 표 보간과 Thermal Liquid Settings (TL) 블록을 정의한다.

"""
    PropertyValue(value, slope_T, slope_p)

표에서 읽은 물성 값과 편미분 ∂/∂T [값/K], ∂/∂p [값/Pa]이다.
"""
struct PropertyValue
    value::Float64
    slope_T::Float64
    slope_p::Float64
end

# 정렬된 격자 grid에서 x가 쓰는 칸 번호 i (grid[i] ≤ x ≤ grid[i+1])를 찾는다.
# 격자 밖이면 끝 칸을 쓴다 (선형 연장).
function table_cell(grid, x)
    last_cell = length(grid) - 1
    if x <= grid[2]
        return 1
    end
    if x >= grid[last_cell]
        return last_cell
    end
    low = 2
    high = last_cell
    while high - low > 1
        middle = (low + high) >>> 1
        if grid[middle] <= x
            low = middle
        else
            high = middle
        end
    end
    return low
end

"""
    bilinear_lookup(temperatures_K, pressures_Pa, table, T, p)

표 f[i, j] = f(Tᵢ, pⱼ)의 쌍선형 보간 값과 편미분을 반환한다. 격자 밖은 끝 칸의 쌍선형 식을 그대로 연장한다.
칸 [Tᵢ, Tᵢ₊₁] × [pⱼ, pⱼ₊₁]에서 a = (T − Tᵢ)/(Tᵢ₊₁ − Tᵢ), b = (p − pⱼ)/(pⱼ₊₁ − pⱼ)이고
f = (1 − a)(1 − b) f₁₁ + a (1 − b) f₂₁ + (1 − a) b f₁₂ + a b f₂₂다.
"""
function bilinear_lookup(temperatures_K, pressures_Pa, table, T, p)
    i = table_cell(temperatures_K, T)
    j = table_cell(pressures_Pa, p)
    step_T = temperatures_K[i + 1] - temperatures_K[i]
    step_p = pressures_Pa[j + 1] - pressures_Pa[j]
    a = (T - temperatures_K[i]) / step_T
    b = (p - pressures_Pa[j]) / step_p
    corner_11 = table[i, j]
    corner_21 = table[i + 1, j]
    corner_12 = table[i, j + 1]
    corner_22 = table[i + 1, j + 1]
    value = (1 - a) * (1 - b) * corner_11 + a * (1 - b) * corner_21 + (1 - a) * b * corner_12 + a * b * corner_22
    # ∂f/∂a와 ∂f/∂b를 격자 간격으로 나누면 ∂f/∂T, ∂f/∂p다.
    slope_a = (1 - b) * (corner_21 - corner_11) + b * (corner_22 - corner_12)
    slope_b = (1 - a) * (corner_12 - corner_11) + a * (corner_22 - corner_21)
    return PropertyValue(value, slope_a / step_T, slope_b / step_p)
end

"""
    nearest_lookup(temperatures_K, pressures_Pa, table, T, p)

격자 밖의 T, p를 격자 끝으로 자른 뒤 쌍선형 보간한다 (가장 가까운 값 연장). 잘린 방향의 편미분은 0이다.
"""
function nearest_lookup(temperatures_K, pressures_Pa, table, T, p)
    clamped_T = clamp(T, first(temperatures_K), last(temperatures_K))
    clamped_p = clamp(p, first(pressures_Pa), last(pressures_Pa))
    result = bilinear_lookup(temperatures_K, pressures_Pa, table, clamped_T, clamped_p)
    slope_T = clamped_T == T ? result.slope_T : 0.0
    slope_p = clamped_p == p ? result.slope_p : 0.0
    return PropertyValue(result.value, slope_T, slope_p)
end

"""
    ThermalLiquidFluid

열액체 연결 묶음이 공유하는 물성표다. 표의 행은 온도 Tᵢ [K], 열은 압력 pⱼ [Pa]다.
밀도 ρ, 체적 탄성 계수 β, 열팽창 계수 α, 동점성 계수 ν는 섞인 공기를 포함한 혼합물 값이다.
내부 에너지 u, 정압 비열 c_p, 점성 계수 μ, 열전도도 k, 프란틀 수 Pr은 액체 값이다.
k_cv = k/c_p (293.15 K, p_atm)는 포트 대류의 열전도 항에 쓴다 [kg/(m·s)].
`ThermalLiquidSettingsTL`의 키워드로 만든다.
"""
struct ThermalLiquidFluid
    temperatures_K::Vector{Float64}
    pressures_Pa::Vector{Float64}
    density_kg_m3::Matrix{Float64}
    bulk_modulus_Pa::Matrix{Float64}
    expansion_1_K::Matrix{Float64}
    internal_energy_J_kg::Matrix{Float64}
    specific_heat_J_kgK::Matrix{Float64}
    kinematic_viscosity_m2_s::Matrix{Float64}
    dynamic_viscosity_Pa_s::Matrix{Float64}
    conductivity_W_mK::Matrix{Float64}
    prandtl::Matrix{Float64}
    atmospheric_temperature_K::Float64
    atmospheric_pressure_Pa::Float64
    minimum_temperature_K::Float64
    maximum_temperature_K::Float64
    minimum_pressure_Pa::Float64
    maximum_pressure_Pa::Float64
    conduction_ratio_kg_ms::Float64
end

function thermal_liquid_grid(values, name)
    if !isa(values, AbstractVector) || !all(value -> value isa Real, values)
        throw(ArgumentError("$name must be a vector of real numbers"))
    end
    grid = Float64.(collect(values))
    if length(grid) < 2
        throw(ArgumentError("$name must have at least two values"))
    end
    if !all(isfinite, grid)
        throw(ArgumentError("$name must be finite"))
    end
    for i in 1:(length(grid) - 1)
        if grid[i + 1] <= grid[i]
            throw(ArgumentError("$name must be strictly increasing"))
        end
    end
    return grid
end

function thermal_liquid_table(values, name, rows, columns; positive=true)
    if !isa(values, AbstractMatrix) || !all(value -> value isa Real, values)
        throw(ArgumentError("$name must be a matrix of real numbers"))
    end
    table = Matrix{Float64}(values)
    if size(table) != (rows, columns)
        throw(ArgumentError("$name must be $rows × $columns (temperatures × pressures)"))
    end
    if !all(isfinite, table)
        throw(ArgumentError("$name must be finite"))
    end
    if positive && any(value -> value <= 0, table)
        throw(ArgumentError("$name must be positive"))
    end
    return table
end

# 섞인 공기가 녹지 않고 남은 비 θ(p): p ≤ p_atm에서 1, p ≥ p_c에서 0, 사이는 1 − (3s² − 2s³)이다.
# s = (p − p_atm)/(p_c − p_atm)이다. dθ/dp [1/Pa]도 반환한다.
function undissolved_air_ratio(pressure_Pa, atmospheric_pressure_Pa, critical_pressure_Pa)
    if pressure_Pa <= atmospheric_pressure_Pa
        return 1.0, 0.0
    end
    if pressure_Pa >= critical_pressure_Pa
        return 0.0, 0.0
    end
    span_Pa = critical_pressure_Pa - atmospheric_pressure_Pa
    s = (pressure_Pa - atmospheric_pressure_Pa) / span_Pa
    ratio = 1 - (3 * s^2 - 2 * s^3)
    # dθ/dp = 6 (p − p_atm)(p − p_c)/(p_c − p_atm)³.
    ratio_slope = 6 * (pressure_Pa - atmospheric_pressure_Pa) * (pressure_Pa - critical_pressure_Pa) / span_Pa^3
    return ratio, ratio_slope
end

"""
    ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3, bulk_modulus_Pa, expansion_1_K,
        internal_energy_J_kg, specific_heat_J_kgK, kinematic_viscosity_m2_s, conductivity_W_mK,
        atmospheric_temperature_K=293.15, atmospheric_pressure_Pa=101325,
        minimum_temperature_K=first(temperatures_K), maximum_temperature_K=last(temperatures_K),
        minimum_pressure_Pa=first(pressures_Pa), maximum_pressure_Pa=last(pressures_Pa),
        air_fraction=0.005, air_gas_constant_J_kgK=287, air_dissolution=false, critical_pressure_Pa=3e6)

액체 표 (행 Tᵢ, 열 pⱼ)에서 혼합물 표를 만든다. 기호: α_a 대기압의 공기 부피 비, R 공기 기체 상수,
θ(p) 녹지 않은 공기 비, ρ_atm = ρ(T_atm, p_atm), w = α_a p_atm/T_atm · T θ/p.
- 밀도: ρ_mix = ρ (w/R + (1 − α_a) ρ_atm)/(w ρ + (1 − α_a) ρ_atm). 여기서 분자의 w/R은 α_a p_atm/(R T_atm)이다.
- 체적 탄성 계수: β_mix = β (w ρ + (1 − α_a) ρ_atm)/(α_a p_atm/T_atm · T (θ/p² − θ′/p) ρ β + (1 − α_a) ρ_atm).
- 열팽창 계수: ω = w/(w + (1 − α_a) ρ_atm/ρ), α_mix = ω/T + (1 − ω) α.
- 동점성 계수: ν_mix = ν ρ/ρ_mix. 점성 계수 μ = ν ρ, 프란틀 수 Pr = c_p ν ρ/k (액체 값).
- k_cv = k/c_p를 T = 293.15 K, p = p_atm에서 가장 가까운 값 연장으로 읽는다.
α_a = 0이면 혼합물 표는 액체 표와 같다.
검사: 격자는 2개 이상이고 증가한다. 표 크기는 (온도 수 × 압력 수)이고 ρ, β, c_p, ν, k > 0이다.
T_atm, p_atm > 0, 0 ≤ α_a < 1, R > 0, T_min < T_max, p_min < p_max이다. 공기 용해가 있으면 p_c > p_atm이다.
"""
function ThermalLiquidFluid(; temperatures_K, pressures_Pa, density_kg_m3, bulk_modulus_Pa, expansion_1_K,
        internal_energy_J_kg, specific_heat_J_kgK, kinematic_viscosity_m2_s, conductivity_W_mK,
        atmospheric_temperature_K=293.15, atmospheric_pressure_Pa=101325,
        minimum_temperature_K=nothing, maximum_temperature_K=nothing,
        minimum_pressure_Pa=nothing, maximum_pressure_Pa=nothing,
        air_fraction=0.005, air_gas_constant_J_kgK=287, air_dissolution=false, critical_pressure_Pa=3e6)
    temperatures = thermal_liquid_grid(temperatures_K, :temperatures_K)
    pressures = thermal_liquid_grid(pressures_Pa, :pressures_Pa)
    rows = length(temperatures)
    columns = length(pressures)
    density = thermal_liquid_table(density_kg_m3, :density_kg_m3, rows, columns)
    bulk_modulus = thermal_liquid_table(bulk_modulus_Pa, :bulk_modulus_Pa, rows, columns)
    expansion = thermal_liquid_table(expansion_1_K, :expansion_1_K, rows, columns; positive=false)
    internal_energy = thermal_liquid_table(internal_energy_J_kg, :internal_energy_J_kg, rows, columns; positive=false)
    specific_heat = thermal_liquid_table(specific_heat_J_kgK, :specific_heat_J_kgK, rows, columns)
    kinematic_viscosity = thermal_liquid_table(kinematic_viscosity_m2_s, :kinematic_viscosity_m2_s, rows, columns)
    conductivity = thermal_liquid_table(conductivity_W_mK, :conductivity_W_mK, rows, columns)

    atmospheric_temperature_K = positive_liquid_parameter(atmospheric_temperature_K, :atmospheric_temperature_K)
    atmospheric_pressure_Pa = positive_liquid_parameter(atmospheric_pressure_Pa, :atmospheric_pressure_Pa)
    if minimum_temperature_K === nothing
        minimum_temperature_K = first(temperatures)
    end
    if maximum_temperature_K === nothing
        maximum_temperature_K = last(temperatures)
    end
    if minimum_pressure_Pa === nothing
        minimum_pressure_Pa = first(pressures)
    end
    if maximum_pressure_Pa === nothing
        maximum_pressure_Pa = last(pressures)
    end
    minimum_temperature_K = positive_liquid_parameter(minimum_temperature_K, :minimum_temperature_K)
    maximum_temperature_K = positive_liquid_parameter(maximum_temperature_K, :maximum_temperature_K)
    minimum_pressure_Pa = positive_liquid_parameter(minimum_pressure_Pa, :minimum_pressure_Pa)
    maximum_pressure_Pa = positive_liquid_parameter(maximum_pressure_Pa, :maximum_pressure_Pa)
    if minimum_temperature_K >= maximum_temperature_K
        throw(ArgumentError("minimum_temperature_K must be less than maximum_temperature_K"))
    end
    if minimum_pressure_Pa >= maximum_pressure_Pa
        throw(ArgumentError("minimum_pressure_Pa must be less than maximum_pressure_Pa"))
    end
    air_fraction = liquid_parameter(air_fraction, :air_fraction)
    if air_fraction < 0 || air_fraction >= 1
        throw(ArgumentError("air_fraction must be in [0, 1)"))
    end
    air_gas_constant_J_kgK = positive_liquid_parameter(air_gas_constant_J_kgK, :air_gas_constant_J_kgK)
    air_dissolution = liquid_flag(air_dissolution, :air_dissolution)
    critical_pressure_Pa = liquid_parameter(critical_pressure_Pa, :critical_pressure_Pa)
    if air_dissolution && critical_pressure_Pa <= atmospheric_pressure_Pa
        throw(ArgumentError("critical_pressure_Pa must exceed atmospheric_pressure_Pa"))
    end

    # 액체 표에서 바로 얻는 표.
    dynamic_viscosity = kinematic_viscosity .* density
    prandtl = specific_heat .* kinematic_viscosity .* density ./ conductivity
    reference_conductivity = nearest_lookup(temperatures, pressures, conductivity, 293.15, atmospheric_pressure_Pa).value
    reference_heat = nearest_lookup(temperatures, pressures, specific_heat, 293.15, atmospheric_pressure_Pa).value
    conduction_ratio = reference_conductivity / reference_heat

    # 섞인 공기를 넣은 혼합물 표.
    mixture_density = copy(density)
    mixture_bulk_modulus = copy(bulk_modulus)
    mixture_expansion = copy(expansion)
    if air_fraction > 0
        atmospheric_density = bilinear_lookup(temperatures, pressures, density,
            atmospheric_temperature_K, atmospheric_pressure_Pa).value
        liquid_share = (1 - air_fraction) * atmospheric_density
        air_factor = air_fraction * atmospheric_pressure_Pa / atmospheric_temperature_K
        for j in 1:columns
            p = pressures[j]
            if air_dissolution
                ratio, ratio_slope = undissolved_air_ratio(p, atmospheric_pressure_Pa, critical_pressure_Pa)
            else
                ratio = 1.0
                ratio_slope = 0.0
            end
            for i in 1:rows
                T = temperatures[i]
                rho = density[i, j]
                # w = α_a p_atm/T_atm · T θ/p: 대기압 기준 공기 부피를 p, T로 옮긴 양.
                air_volume = air_factor * T * ratio / p
                mixture_density[i, j] = rho * (air_factor / air_gas_constant_J_kgK + liquid_share) /
                    (air_volume * rho + liquid_share)
                numerator = air_volume * rho + liquid_share
                denominator = air_factor * T * (ratio / p^2 - ratio_slope / p) * rho * bulk_modulus[i, j] + liquid_share
                mixture_bulk_modulus[i, j] = numerator / denominator * bulk_modulus[i, j]
                weight = air_volume / (air_volume + liquid_share / rho)
                mixture_expansion[i, j] = weight / T + (1 - weight) * expansion[i, j]
            end
        end
    end
    mixture_kinematic_viscosity = kinematic_viscosity .* density ./ mixture_density

    return ThermalLiquidFluid(temperatures, pressures, mixture_density, mixture_bulk_modulus, mixture_expansion,
        internal_energy, specific_heat, mixture_kinematic_viscosity, dynamic_viscosity, conductivity, prandtl,
        atmospheric_temperature_K, atmospheric_pressure_Pa, minimum_temperature_K, maximum_temperature_K,
        minimum_pressure_Pa, maximum_pressure_Pa, conduction_ratio)
end

has_domain_parameters(::Type{ThermalLiquid}) = true
default_domain_parameters(::Type{ThermalLiquid}) = DEFAULT_THERMAL_LIQUID

# 선형 연장 물성 (Simscape의 ρ, u, c_p, α, β와 같다).
tl_density(fluid::ThermalLiquidFluid, T, p) =
    bilinear_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.density_kg_m3, T, p)
tl_internal_energy(fluid::ThermalLiquidFluid, T, p) =
    bilinear_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.internal_energy_J_kg, T, p)
tl_specific_heat(fluid::ThermalLiquidFluid, T, p) =
    bilinear_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.specific_heat_J_kgK, T, p)
tl_bulk_modulus(fluid::ThermalLiquidFluid, T, p) =
    bilinear_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.bulk_modulus_Pa, T, p)
tl_expansion(fluid::ThermalLiquidFluid, T, p) =
    bilinear_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.expansion_1_K, T, p)

# 가장 가까운 값 연장 물성 (Simscape의 ν, μ, k, Pr과 같다).
tl_kinematic_viscosity(fluid::ThermalLiquidFluid, T, p) =
    nearest_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.kinematic_viscosity_m2_s, T, p)
tl_dynamic_viscosity(fluid::ThermalLiquidFluid, T, p) =
    nearest_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.dynamic_viscosity_Pa_s, T, p)
tl_conductivity(fluid::ThermalLiquidFluid, T, p) =
    nearest_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.conductivity_W_mK, T, p)
tl_prandtl(fluid::ThermalLiquidFluid, T, p) =
    nearest_lookup(fluid.temperatures_K, fluid.pressures_Pa, fluid.prandtl, T, p)

"""
    ThermalLiquidSettingsTL(; keywords...)

포트 A의 열액체 연결 묶음에 물성 `ThermalLiquidFluid(; keywords...)`를 제공한다. 유량은 0이다.
같은 열액체 절점과 부품을 따라 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct ThermalLiquidSettingsTL <: Component
    fluid::ThermalLiquidFluid
end

ThermalLiquidSettingsTL(; keywords...) = ThermalLiquidSettingsTL(ThermalLiquidFluid(; keywords...))

port_domains(::ThermalLiquidSettingsTL) = (ThermalLiquid, ThermalLiquidEnergy)
port_node_suffixes(::ThermalLiquidSettingsTL) = ("", THERMAL_LIQUID_ENERGY_SUFFIX)
evaluate!(residual, jacobian, ::ThermalLiquidSettingsTL, view, point, mode) = nothing
domain_parameter_source(component::ThermalLiquidSettingsTL) = component.fluid
