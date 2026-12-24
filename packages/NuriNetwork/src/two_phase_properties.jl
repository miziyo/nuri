# 2상 유체 분야의 물성 (압력-정규화 내부 에너지 표), 표 보간, 시작 에너지 계산과 Two-Phase Fluid Properties (2P) 블록.
# 표의 행은 정규화 내부 에너지 ũ, 열은 압력 p [Pa]다. ũ는 u_min에서 −1, 포화 액체에서 0, 포화 증기에서 1,
# u_max에서 2다. 액체 표 (ũ = −1…0)와 증기 표 (ũ = 1…2)를 위아래로 이어 쓴다. ũ = 0…1 칸 (2상 혼합)은
# 두 포화값 사이의 선형 보간이다.

"""
    TwoPhaseFluid

2상 유체 연결 묶음이 공유하는 물성이다. 단위는 SI (Pa, J/kg, m³/kg, K)다.
- 격자: unorm (액체 + 증기 행), unorm_liquid, unorm_vapor, unorm_mixture (0…1, 50개), pressures_Pa.
- 표 (unorm × 압력): specific_volume_m3_kg, entropy_J_kgK, temperature_K, kinematic_viscosity_m2_s,
  conductivity_W_mK, prandtl.
- 포화선: saturated_liquid_energy_J_kg, saturated_vapor_energy_J_kg (압력마다).
- 밀도 미분표: density_pressure_* [kg/(m³·Pa)], density_energy_* [kg²/(m³·J)] (* = liquid, vapor, mixture).
- 범위: minimum_pressure_Pa, maximum_pressure_Pa (격자 끝), minimum_internal_energy_J_kg,
  maximum_internal_energy_J_kg, critical_pressure_Pa, atmospheric_pressure_Pa.
- 역류 문턱 동압 q_rev [Pa] (`reversal_pressure_Pa`), 밀도 미분 섞임 폭 (`transition_range`, 건도 단위).
"""
struct TwoPhaseFluid
    unorm::Vector{Float64}
    unorm_liquid::Vector{Float64}
    unorm_vapor::Vector{Float64}
    unorm_mixture::Vector{Float64}
    pressures_Pa::Vector{Float64}
    specific_volume_m3_kg::Matrix{Float64}
    entropy_J_kgK::Matrix{Float64}
    temperature_K::Matrix{Float64}
    kinematic_viscosity_m2_s::Matrix{Float64}
    conductivity_W_mK::Matrix{Float64}
    prandtl::Matrix{Float64}
    saturated_liquid_energy_J_kg::Vector{Float64}
    saturated_vapor_energy_J_kg::Vector{Float64}
    density_pressure_liquid::Matrix{Float64}
    density_pressure_vapor::Matrix{Float64}
    density_pressure_mixture::Matrix{Float64}
    density_energy_liquid::Matrix{Float64}
    density_energy_vapor::Matrix{Float64}
    density_energy_mixture::Matrix{Float64}
    minimum_pressure_Pa::Float64
    maximum_pressure_Pa::Float64
    minimum_internal_energy_J_kg::Float64
    maximum_internal_energy_J_kg::Float64
    critical_pressure_Pa::Float64
    atmospheric_pressure_Pa::Float64
    reversal_pressure_Pa::Float64
    transition_range::Float64
end

# 표의 크기와 값의 부호를 검사한다.
function two_phase_table(values, name, rows, columns; positive=true)
    table = Matrix{Float64}(values)
    if size(table) != (rows, columns)
        throw(ArgumentError("$(name)의 크기는 ($(rows), $(columns))여야 한다"))
    end
    if positive && any(x -> x <= 0, table)
        throw(ArgumentError("$(name)의 값은 모두 양수여야 한다"))
    end
    return table
end

# 격자가 엄격히 증가하는지 검사한다.
function two_phase_grid(values, name; minimum_count=3)
    grid = collect(Float64, values)
    if length(grid) < minimum_count
        throw(ArgumentError("$(name)는 값이 $(minimum_count)개 이상이어야 한다"))
    end
    if any(diff(grid) .<= 0)
        throw(ArgumentError("$(name)는 엄격히 증가해야 한다"))
    end
    return grid
end

const DEFAULT_WATER_TWO_PHASE_TABLES = water_two_phase_raw_tables()

"""
    TwoPhaseFluid(; unorm_liquid, unorm_vapor, pressures_Pa, specific_volume_liquid_m3_kg, specific_volume_vapor_m3_kg,
        entropy_liquid_J_kgK, entropy_vapor_J_kgK, temperature_liquid_K, temperature_vapor_K,
        kinematic_viscosity_liquid_m2_s, kinematic_viscosity_vapor_m2_s, conductivity_liquid_W_mK,
        conductivity_vapor_W_mK, prandtl_liquid, prandtl_vapor, saturated_liquid_energy_J_kg,
        saturated_vapor_energy_J_kg, minimum_internal_energy_J_kg=0, maximum_internal_energy_J_kg=3.6e6,
        critical_pressure_Pa=22.064e6, atmospheric_pressure_Pa=101325, reversal_pressure_Pa=0.01)

2상 유체 물성을 만든다. 기본값은 물 (`water_two_phase_raw_tables`, IAPWS-IF97)이다.
밀도 미분표는 `two_phase_density_derivatives`로 계산한다. 격자 ũ_mix는 0…1의 50개 등간격이다.
검사: 액체 격자 −1…0, 증기 격자 1…2, 압력 격자 양수, 표 크기와 양수, u_sat,l > u_min, u_sat,v < u_max,
임계 압력 아래에서 u_sat,v > u_sat,l, 임계 압력 이상에서 u_sat,v = u_sat,l, p_min ≤ p_atm ≤ p_max, q_rev > 0.
"""
function TwoPhaseFluid(; unorm_liquid=DEFAULT_WATER_TWO_PHASE_TABLES.unorm_liquid,
        unorm_vapor=DEFAULT_WATER_TWO_PHASE_TABLES.unorm_vapor,
        pressures_Pa=DEFAULT_WATER_TWO_PHASE_TABLES.pressures_Pa,
        specific_volume_liquid_m3_kg=DEFAULT_WATER_TWO_PHASE_TABLES.specific_volume_liquid_m3_kg,
        specific_volume_vapor_m3_kg=DEFAULT_WATER_TWO_PHASE_TABLES.specific_volume_vapor_m3_kg,
        entropy_liquid_J_kgK=DEFAULT_WATER_TWO_PHASE_TABLES.entropy_liquid_J_kgK,
        entropy_vapor_J_kgK=DEFAULT_WATER_TWO_PHASE_TABLES.entropy_vapor_J_kgK,
        temperature_liquid_K=DEFAULT_WATER_TWO_PHASE_TABLES.temperature_liquid_K,
        temperature_vapor_K=DEFAULT_WATER_TWO_PHASE_TABLES.temperature_vapor_K,
        kinematic_viscosity_liquid_m2_s=DEFAULT_WATER_TWO_PHASE_TABLES.kinematic_viscosity_liquid_m2_s,
        kinematic_viscosity_vapor_m2_s=DEFAULT_WATER_TWO_PHASE_TABLES.kinematic_viscosity_vapor_m2_s,
        conductivity_liquid_W_mK=DEFAULT_WATER_TWO_PHASE_TABLES.conductivity_liquid_W_mK,
        conductivity_vapor_W_mK=DEFAULT_WATER_TWO_PHASE_TABLES.conductivity_vapor_W_mK,
        prandtl_liquid=DEFAULT_WATER_TWO_PHASE_TABLES.prandtl_liquid,
        prandtl_vapor=DEFAULT_WATER_TWO_PHASE_TABLES.prandtl_vapor,
        saturated_liquid_energy_J_kg=DEFAULT_WATER_TWO_PHASE_TABLES.saturated_liquid_energy_J_kg,
        saturated_vapor_energy_J_kg=DEFAULT_WATER_TWO_PHASE_TABLES.saturated_vapor_energy_J_kg,
        minimum_internal_energy_J_kg=DEFAULT_WATER_TWO_PHASE_TABLES.minimum_internal_energy_J_kg,
        maximum_internal_energy_J_kg=DEFAULT_WATER_TWO_PHASE_TABLES.maximum_internal_energy_J_kg,
        critical_pressure_Pa=22.064e6, atmospheric_pressure_Pa=101325.0, reversal_pressure_Pa=0.01)
    liquid_grid = two_phase_grid(unorm_liquid, "unorm_liquid")
    vapor_grid = two_phase_grid(unorm_vapor, "unorm_vapor")
    pressure_grid = two_phase_grid(pressures_Pa, "pressures_Pa")
    if first(liquid_grid) != -1 || last(liquid_grid) != 0
        throw(ArgumentError("unorm_liquid는 −1에서 시작해 0에서 끝나야 한다"))
    end
    if first(vapor_grid) != 1 || last(vapor_grid) != 2
        throw(ArgumentError("unorm_vapor는 1에서 시작해 2에서 끝나야 한다"))
    end
    if first(pressure_grid) <= 0
        throw(ArgumentError("pressures_Pa는 양수여야 한다"))
    end
    liquid_rows = length(liquid_grid)
    vapor_rows = length(vapor_grid)
    columns = length(pressure_grid)
    liquid_table(values, name; positive=true) = two_phase_table(values, name, liquid_rows, columns; positive)
    vapor_table(values, name; positive=true) = two_phase_table(values, name, vapor_rows, columns; positive)
    liquid_volume = liquid_table(specific_volume_liquid_m3_kg, "specific_volume_liquid_m3_kg")
    vapor_volume = vapor_table(specific_volume_vapor_m3_kg, "specific_volume_vapor_m3_kg")
    saturated_liquid = collect(Float64, saturated_liquid_energy_J_kg)
    saturated_vapor = collect(Float64, saturated_vapor_energy_J_kg)
    u_min = Float64(minimum_internal_energy_J_kg)
    u_max = Float64(maximum_internal_energy_J_kg)
    if length(saturated_liquid) != columns || length(saturated_vapor) != columns
        throw(ArgumentError("포화 내부 에너지 벡터의 길이는 압력 격자와 같아야 한다"))
    end
    if any(saturated_liquid .<= u_min)
        throw(ArgumentError("saturated_liquid_energy_J_kg는 minimum_internal_energy_J_kg보다 커야 한다"))
    end
    if any(saturated_vapor .>= u_max)
        throw(ArgumentError("saturated_vapor_energy_J_kg는 maximum_internal_energy_J_kg보다 작아야 한다"))
    end
    subcritical = pressure_grid .< critical_pressure_Pa
    if any(saturated_vapor[subcritical] .<= saturated_liquid[subcritical])
        throw(ArgumentError("임계 압력 아래에서 saturated_vapor_energy_J_kg는 saturated_liquid_energy_J_kg보다 커야 한다"))
    end
    # 임계 압력 이상에서는 액체와 증기를 나누는 경계가 하나다 (유사 임계선).
    if any(saturated_vapor[.!subcritical] .!= saturated_liquid[.!subcritical])
        throw(ArgumentError("임계 압력 이상에서 saturated_vapor_energy_J_kg는 saturated_liquid_energy_J_kg와 같아야 한다"))
    end
    if atmospheric_pressure_Pa < first(pressure_grid) || atmospheric_pressure_Pa > last(pressure_grid)
        throw(ArgumentError("atmospheric_pressure_Pa는 압력 격자 안에 있어야 한다"))
    end
    if reversal_pressure_Pa <= 0
        throw(ArgumentError("reversal_pressure_Pa는 양수여야 한다"))
    end
    mixture_grid = collect(range(0.0, 1.0; length=50))
    derivatives = two_phase_density_derivatives(liquid_grid, vapor_grid, mixture_grid, pressure_grid,
        critical_pressure_Pa, liquid_volume, vapor_volume, saturated_liquid, saturated_vapor, u_min, u_max)
    return TwoPhaseFluid([liquid_grid; vapor_grid], liquid_grid, vapor_grid, mixture_grid, pressure_grid,
        [liquid_volume; vapor_volume],
        [liquid_table(entropy_liquid_J_kgK, "entropy_liquid_J_kgK"; positive=false);
            vapor_table(entropy_vapor_J_kgK, "entropy_vapor_J_kgK"; positive=false)],
        [liquid_table(temperature_liquid_K, "temperature_liquid_K"); vapor_table(temperature_vapor_K, "temperature_vapor_K")],
        [liquid_table(kinematic_viscosity_liquid_m2_s, "kinematic_viscosity_liquid_m2_s");
            vapor_table(kinematic_viscosity_vapor_m2_s, "kinematic_viscosity_vapor_m2_s")],
        [liquid_table(conductivity_liquid_W_mK, "conductivity_liquid_W_mK");
            vapor_table(conductivity_vapor_W_mK, "conductivity_vapor_W_mK")],
        [liquid_table(prandtl_liquid, "prandtl_liquid"); vapor_table(prandtl_vapor, "prandtl_vapor")],
        saturated_liquid, saturated_vapor,
        derivatives.density_pressure_liquid, derivatives.density_pressure_vapor, derivatives.density_pressure_mixture,
        derivatives.density_energy_liquid, derivatives.density_energy_vapor, derivatives.density_energy_mixture,
        first(pressure_grid), last(pressure_grid), u_min, u_max, Float64(critical_pressure_Pa),
        Float64(atmospheric_pressure_Pa), Float64(reversal_pressure_Pa), 0.1)
end

"""
    DEFAULT_TWO_PHASE_FLUID

물성 블록이 없는 2상 유체 연결 묶음이 쓰는 기본 물성이다. 물 표 (`water_two_phase_raw_tables`, IAPWS-IF97)와
기본 스칼라 (p_crit 22.064 MPa, p_atm 101325 Pa, q_rev 0.01 Pa)로 만든 `TwoPhaseFluid()`다.
"""
const DEFAULT_TWO_PHASE_FLUID = TwoPhaseFluid()

has_domain_parameters(::Type{TwoPhase}) = true
default_domain_parameters(::Type{TwoPhase}) = DEFAULT_TWO_PHASE_FLUID

"""
    two_phase_bilinear(row_grid, pressures_Pa, table, unorm, p)

쌍선형 보간과 선형 외삽이다 (Simscape 2차원 `tablelookup`, linear/linear). 칸 [ũᵢ, ũᵢ₊₁] × [pⱼ, pⱼ₊₁]에서
a = (ũ − ũᵢ)/(ũᵢ₊₁ − ũᵢ), b = (p − pⱼ)/(pⱼ₊₁ − pⱼ)일 때
f = (1 − a)(1 − b) fᵢⱼ + a (1 − b) fᵢ₊₁ⱼ + (1 − a) b fᵢⱼ₊₁ + a b fᵢ₊₁ⱼ₊₁다. 격자 밖은 끝 칸의 식을 연장한다.
"""
@inline function two_phase_bilinear(row_grid, pressures_Pa, table, unorm, p)
    i = moist_air_segment(row_grid, unorm)
    j = moist_air_segment(pressures_Pa, p)
    a = (unorm - row_grid[i]) / (row_grid[i + 1] - row_grid[i])
    b = (p - pressures_Pa[j]) / (pressures_Pa[j + 1] - pressures_Pa[j])
    return (1 - a) * (1 - b) * table[i, j] + a * (1 - b) * table[i + 1, j] + (1 - a) * b * table[i, j + 1] +
        a * b * table[i + 1, j + 1]
end

# 값을 [low, high]로 자른다. 잘린 쪽의 편미분은 0이다.
@inline function two_phase_clamp(x, low, high)
    if x <= low
        return low + zero(x)
    end
    if x >= high
        return high + zero(x)
    end
    return x
end

"""
    two_phase_bilinear_nearest(row_grid, pressures_Pa, table, unorm, p)

쌍선형 보간과 끝값 외삽이다 (linear/nearest). ũ와 p를 격자 끝으로 자른 뒤 보간한다.
"""
@inline function two_phase_bilinear_nearest(row_grid, pressures_Pa, table, unorm, p)
    clamped_unorm = two_phase_clamp(unorm, first(row_grid), last(row_grid))
    clamped_p = two_phase_clamp(p, first(pressures_Pa), last(pressures_Pa))
    return two_phase_bilinear(row_grid, pressures_Pa, table, clamped_unorm, clamped_p)
end

"""
    two_phase_saturation_energies(fluid, p)

압력 p에서 포화 액체와 포화 증기의 내부 에너지 (u_sat,l, u_sat,v) [J/kg]다 (선형 보간과 선형 외삽).
"""
@inline function two_phase_saturation_energies(fluid::TwoPhaseFluid, p)
    liquid = moist_air_linear_lookup(fluid.pressures_Pa, fluid.saturated_liquid_energy_J_kg, p)
    vapor = moist_air_linear_lookup(fluid.pressures_Pa, fluid.saturated_vapor_energy_J_kg, p)
    return liquid, vapor
end

"""
    two_phase_normalized_energy(fluid, u, p) -> (ũ, u_sat,l, u_sat,v)

정규화 내부 에너지다 (Simscape `normalized_internal_energy`).
u ≤ u_sat,l: ũ = (u − u_min)/(u_sat,l − u_min) − 1, u ≥ u_sat,v: ũ = (u − u_max)/(u_max − u_sat,v) + 2,
그 사이: ũ = (u − u_sat,l)/(u_sat,v − u_sat,l)다.
"""
@inline function two_phase_normalized_energy(fluid::TwoPhaseFluid, u, p)
    liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, p)
    u_min = fluid.minimum_internal_energy_J_kg
    u_max = fluid.maximum_internal_energy_J_kg
    if u <= liquid_energy
        unorm = (u - u_min) / (liquid_energy - u_min) - 1
    elseif u >= vapor_energy
        unorm = (u - u_max) / (u_max - vapor_energy) + 2
    else
        unorm = (u - liquid_energy) / (vapor_energy - liquid_energy)
    end
    return unorm, liquid_energy, vapor_energy
end

"""
    two_phase_specific_volume(fluid, unorm, p), two_phase_temperature(fluid, unorm, p)

표의 비체적 v [m³/kg]와 온도 T [K]다 (쌍선형 보간, 선형 외삽).
"""
@inline two_phase_specific_volume(fluid::TwoPhaseFluid, unorm, p) =
    two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.specific_volume_m3_kg, unorm, p)

@inline two_phase_temperature(fluid::TwoPhaseFluid, unorm, p) =
    two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.temperature_K, unorm, p)

"""
    two_phase_specific_volume_nearest(fluid, unorm, p)

끝값 외삽으로 읽은 비체적 [m³/kg]이다 (유동 저항과 국부 조임이 쓴다).
"""
@inline two_phase_specific_volume_nearest(fluid::TwoPhaseFluid, unorm, p) =
    two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, fluid.specific_volume_m3_kg, unorm, p)

"""
    two_phase_vapor_quality(unorm)

건도 x = clamp(ũ, 0, 1)이다 (Simscape `limit(ũ, 0, 1, false)`).
"""
@inline two_phase_vapor_quality(unorm) = two_phase_clamp(unorm, 0.0, 1.0)

"""
    two_phase_density_slopes(fluid, unorm, p) -> ((∂ρ/∂p)_u, (∂ρ/∂u)_p)

액체, 혼합, 증기 표의 값을 건도 폭 Δ (`transition_range`)로 섞는다:
D = blend(blend(D_l, D_mix, 0, Δ, ũ), D_v, 1 − Δ, 1, ũ)다 (`smooth_blend`). 각 표는 선형 외삽한다.
"""
@inline function two_phase_density_slopes(fluid::TwoPhaseFluid, unorm, p)
    pressures = fluid.pressures_Pa
    width = fluid.transition_range
    pressure_liquid = two_phase_bilinear(fluid.unorm_liquid, pressures, fluid.density_pressure_liquid, unorm, p)
    pressure_vapor = two_phase_bilinear(fluid.unorm_vapor, pressures, fluid.density_pressure_vapor, unorm, p)
    pressure_mixture = two_phase_bilinear(fluid.unorm_mixture, pressures, fluid.density_pressure_mixture, unorm, p)
    energy_liquid = two_phase_bilinear(fluid.unorm_liquid, pressures, fluid.density_energy_liquid, unorm, p)
    energy_vapor = two_phase_bilinear(fluid.unorm_vapor, pressures, fluid.density_energy_vapor, unorm, p)
    energy_mixture = two_phase_bilinear(fluid.unorm_mixture, pressures, fluid.density_energy_mixture, unorm, p)
    pressure_slope = smooth_blend(smooth_blend(pressure_liquid, pressure_mixture, 0.0, width, unorm), pressure_vapor,
        1 - width, 1.0, unorm)
    energy_slope = smooth_blend(smooth_blend(energy_liquid, energy_mixture, 0.0, width, unorm), energy_vapor,
        1 - width, 1.0, unorm)
    return pressure_slope, energy_slope
end

"""
    two_phase_reversal_flow(fluid, area_m2, p)

포트 대류의 역류 문턱 유량 [kg/s]이다. v_mix = v(ũ = 0.5, p) (압력 방향 끝값 외삽),
G² = q_rev S²/(2 v_mix)일 때 문턱은 2G = √(4G²)다 (|ṁ|의 매끈한 꼴 √(ṁ² + 4G²)에 쓴다).
"""
@inline function two_phase_reversal_flow(fluid::TwoPhaseFluid, area_m2, p)
    clamped_p = two_phase_clamp(p, fluid.minimum_pressure_Pa, fluid.maximum_pressure_Pa)
    mixture_volume = two_phase_bilinear(fluid.unorm, fluid.pressures_Pa, fluid.specific_volume_m3_kg, 0.5, clamped_p)
    flux_square = fluid.reversal_pressure_Pa / mixture_volume * area_m2^2 / 2
    return sqrt(4 * flux_square)
end

# 압력 p에서 액체 (또는 증기) 표의 한 열: 격자 ũ마다의 값 (압력 방향 끝값 외삽).
function two_phase_column(fluid::TwoPhaseFluid, table, row_grid, p)
    return [two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, table, unorm, p) for unorm in row_grid]
end

# ũ에서 내부 에너지 u [J/kg]를 만든다 (정규화의 역함수).
function two_phase_energy_from_unorm(fluid::TwoPhaseFluid, unorm, p)
    liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, p)
    u_min = fluid.minimum_internal_energy_J_kg
    u_max = fluid.maximum_internal_energy_J_kg
    if unorm <= 0
        return (unorm + 1) * (liquid_energy - u_min) + u_min
    elseif unorm >= 1
        return (unorm - 2) * (u_max - vapor_energy) + u_max
    end
    return unorm * (vapor_energy - liquid_energy) + liquid_energy
end

"""
    two_phase_initial_energy(fluid, p, spec, value; subcool_superheat=0)

시작 압력 p와 에너지 지정으로 내부 에너지 u [J/kg]를 계산한다 (Simscape `internal_energy` 함수).
spec: `:temperature` (T [K]), `:quality` (x), `:void_fraction` (α), `:enthalpy` (h [J/kg]),
`:internal_energy` (u [J/kg]). 압력 p에서 액체 열의 온도 T_l,i = T(ũ_l,i, p),
엔탈피 h_l,i = u(ũ_l,i) + p v(ũ_l,i, p) (증기도 같은 꼴, 압력 방향 끝값 외삽)를 만든 뒤
- 온도: T ≤ T_l,end면 T_l 열에서 ũ를 선형 보간·외삽, T ≥ T_v,1이면 T_v 열, 그 사이는
  (T − T_l,end)/(T_v,1 − T_l,end)다. subcool_superheat = −1이면 value는 과냉도 (T_l,end − value),
  +1이면 과열도 (T_v,1 + value)다.
- 건도: ũ = x. 기공률: ũ = (α/v_v)/((1 − α)/v_l + α/v_v) (v_l = v(0, p), v_v = v(1, p)).
- 엔탈피: 온도와 같은 꼴로 h 열에서 ũ를 찾는다 (사이는 (h − h_l,end)/(h_v,1 − h_l,end)).
그 뒤 u = `two_phase_energy_from_unorm(ũ)`다. `:internal_energy`는 value를 그대로 쓴다.
"""
function two_phase_initial_energy(fluid::TwoPhaseFluid, p, spec::Symbol, value; subcool_superheat=0)
    if spec === :internal_energy
        return Float64(value)
    end
    liquid_rows = fluid.unorm_liquid
    vapor_rows = fluid.unorm_vapor
    if spec === :temperature
        liquid_temperatures = two_phase_column(fluid, fluid.temperature_K, liquid_rows, p)
        vapor_temperatures = two_phase_column(fluid, fluid.temperature_K, vapor_rows, p)
        unorm = two_phase_unorm_from_columns(liquid_temperatures, vapor_temperatures, liquid_rows, vapor_rows, value,
            subcool_superheat)
    elseif spec === :quality
        unorm = Float64(value)
    elseif spec === :void_fraction
        liquid_volume = two_phase_specific_volume(fluid, 0.0, p)
        vapor_volume = two_phase_specific_volume(fluid, 1.0, p)
        unorm = value / vapor_volume / ((1 - value) / liquid_volume + value / vapor_volume)
    elseif spec === :enthalpy
        liquid_energy, vapor_energy = two_phase_saturation_energies(fluid, p)
        u_min = fluid.minimum_internal_energy_J_kg
        u_max = fluid.maximum_internal_energy_J_kg
        liquid_volumes = two_phase_column(fluid, fluid.specific_volume_m3_kg, liquid_rows, p)
        vapor_volumes = two_phase_column(fluid, fluid.specific_volume_m3_kg, vapor_rows, p)
        liquid_enthalpies = (liquid_rows .+ 1) .* (liquid_energy - u_min) .+ u_min .+ p .* liquid_volumes
        vapor_enthalpies = (vapor_rows .- 2) .* (u_max - vapor_energy) .+ u_max .+ p .* vapor_volumes
        unorm = two_phase_unorm_from_columns(liquid_enthalpies, vapor_enthalpies, liquid_rows, vapor_rows, value, 0)
    else
        throw(ArgumentError("energy spec must be :temperature, :quality, :void_fraction, :enthalpy or :internal_energy"))
    end
    return two_phase_energy_from_unorm(fluid, unorm, p)
end

# 증가하는 열 값 (액체 열, 증기 열)에서 value의 ũ를 찾는다 (선형 보간과 선형 외삽).
function two_phase_unorm_from_columns(liquid_values, vapor_values, liquid_rows, vapor_rows, value, subcool_superheat)
    if subcool_superheat == -1
        return moist_air_linear_lookup(liquid_values, liquid_rows, liquid_values[end] - value)
    elseif subcool_superheat == 1
        return moist_air_linear_lookup(vapor_values, vapor_rows, vapor_values[1] + value)
    end
    if value <= liquid_values[end]
        return moist_air_linear_lookup(liquid_values, liquid_rows, value)
    elseif value >= vapor_values[1]
        return moist_air_linear_lookup(vapor_values, vapor_rows, value)
    end
    return (value - liquid_values[end]) / (vapor_values[1] - liquid_values[end])
end

"""
    TwoPhaseFluidProperties2P(; keywords...)

포트 A의 2상 유체 연결 묶음에 물성 `TwoPhaseFluid(; keywords...)`를 제공한다. 유량은 0이다.
같은 2상 유체 절점과 부품을 따라 전파하며 묶음마다 출처는 하나까지 허용된다.
"""
struct TwoPhaseFluidProperties2P <: Component
    fluid::TwoPhaseFluid
end

TwoPhaseFluidProperties2P(; keywords...) = TwoPhaseFluidProperties2P(TwoPhaseFluid(; keywords...))

port_domains(::TwoPhaseFluidProperties2P) = (TwoPhase, TwoPhaseEnergy)
port_node_suffixes(::TwoPhaseFluidProperties2P) = ("", TWO_PHASE_ENERGY_SUFFIX)
evaluate!(residual, jacobian, ::TwoPhaseFluidProperties2P, view, point, mode) = nothing
domain_parameter_source(component::TwoPhaseFluidProperties2P) = component.fluid
