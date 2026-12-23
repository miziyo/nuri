# Simscape Fluids Pipe (TL)의 남은 선택지 (작업 501k): 열전달 4가지 (Colburn 표, Nu 표, Dittus-Boelter, 공칭),
# 유연한 벽 (면적, 면적 표, 지름, 선형·다중 선형 탄성), 단면 모양별 층류 값, 압축성 없음.
# 식은 PC 탐침 보고 docs/reports/501k-tl-pipe-probe.md에 있다.

const FLUIDS_PIPE_TL_HEAT_SPECS = (:gnielinski, :colburn, :nusselt_table, :dittus_boelter, :nominal)
const FLUIDS_PIPE_TL_ROUGHNESS_SPECS = (:commercial, :steel, :galvanized, :cast_iron)

# 열전달 공칭 방식과 벽 식의 기준 대기압 (Pa)
const FLUIDS_PIPE_TL_ATMOSPHERE_PA = 101325.0

"""
    fluids_pipe_roughness(roughness_spec, roughness_m)

Pipe (TL)의 거칠기 [m]다. `roughness_m`을 주면 그 값이고, `nothing`이면 이름의 값이다:
`:commercial` 1.52e-6 (Simscape 기본), `:steel` 4.6e-5, `:galvanized` 1.52e-4, `:cast_iron` 2.59e-4.
"""
function fluids_pipe_roughness(roughness_spec, roughness_m)
    if roughness_m !== nothing
        return positive_liquid_parameter(roughness_m, :roughness_m)
    end
    spec = liquid_choice(roughness_spec, :roughness_spec, FLUIDS_PIPE_TL_ROUGHNESS_SPECS)
    if spec === :commercial
        return 1.52e-6
    end
    if spec === :steel
        return 4.6e-5
    end
    if spec === :galvanized
        return 1.52e-4
    end
    return 2.59e-4
end

# 표 (xs 증가)의 선형 보간, 범위 밖은 끝값.
function clamped_table_value(xs, ys, x)
    if x <= xs[1]
        return Float64(ys[1])
    end
    if x >= xs[end]
        return Float64(ys[end])
    end
    k = 1
    while x >= xs[k + 1]
        k += 1
    end
    return ys[k] + (ys[k + 1] - ys[k]) * (x - xs[k]) / (xs[k + 1] - xs[k])
end

# 단면 모양별 층류 마찰 상수와 층류 Nu의 Simscape 표 (탐침 shapes). 비율 또는 꼭지각 (°)의 표다.
function fluids_pipe_tl_shape_tables(geometry)
    if geometry === :rectangular
        return (friction_x=(0.0, 1 / 8, 1 / 6, 0.2, 1 / 4, 1 / 3, 0.4, 1 / 2, 1.0),
            friction=(96.0, 82.32, 78.80, 76.28, 72.92, 68.36, 65.896, 62.20, 56.92),
            nusselt_x=(0.0, 1 / 16, 1 / 8, 1 / 6, 0.2, 1 / 4, 1 / 3, 0.4, 1 / 2, 1.0),
            nusselt=(7.54, 6.57, 5.60, 5.14, 4.86, 4.44, 3.96, 3.732, 3.39, 2.98))
    end
    if geometry === :elliptical
        return (friction_x=(1 / 16, 1 / 8, 1 / 4, 1 / 2, 1.0), friction=(78.16, 76.60, 72.96, 67.28, 64.0),
            nusselt_x=(1 / 16, 1 / 8, 1 / 4, 1 / 2, 1.0), nusselt=(3.65, 3.72, 3.79, 3.74, 3.66))
    end
    if geometry === :triangular
        return (friction_x=(10.0, 30.0, 60.0, 90.0, 120.0), friction=(50.80, 52.28, 53.32, 52.60, 50.96),
            nusselt_x=(10.0, 30.0, 60.0, 90.0, 120.0), nusselt=(1.61, 2.26, 2.47, 2.34, 2.00))
    end
    return (friction_x=(0.0, 0.05, 0.1, 1 / 4, 1 / 2, 3 / 4, 1.0),
        friction=(64.0, 86.268, 89.372, 91.577, 95.252, 95.868, 96.0),
        nusselt_x=(0.05, 0.1, 1 / 4, 1 / 2, 1.0), nusselt=(17.46, 11.56, 7.37, 5.74, 4.86))
end

"""
    fluids_pipe_tl_laminar_values(geometry, shape_factor, laminar_nusselt; width_m, height_m, major_axis_m,
        minor_axis_m, vertex_angle_deg, inner_diameter_m, outer_diameter_m) -> (λ, Nu_lam, Nu 배수)

Pipe (TL)의 층류 마찰 상수 λ, 층류 Nu, 모든 Nu에 곱하는 수다.
원은 (64, laminar_nusselt, 1), 사용자 지정 단면은 (shape_factor, laminar_nusselt, 1)이다.
직사각형 (짧은 변/긴 변), 타원 (짧은 축/긴 축), 이등변 삼각형 (꼭지각 °), 환형 (d_i/d_o)은 Simscape 표의 선형 보간
(범위 밖은 끝값)이다. 환형은 모든 Nu에 0.86 (d_i/d_o)^(−0.16)을 곱한다.
"""
function fluids_pipe_tl_laminar_values(geometry, shape_factor, laminar_nusselt; width_m=0.1, height_m=0.1,
        major_axis_m=0.1, minor_axis_m=0.05, vertex_angle_deg=30, inner_diameter_m=0.05, outer_diameter_m=0.1)
    if geometry === :circular
        return 64.0, Float64(laminar_nusselt), 1.0
    end
    if geometry === :custom
        return Float64(shape_factor), Float64(laminar_nusselt), 1.0
    end
    factor = 1.0
    if geometry === :rectangular
        x = min(width_m, height_m) / max(width_m, height_m)
    elseif geometry === :elliptical
        x = min(major_axis_m, minor_axis_m) / max(major_axis_m, minor_axis_m)
    elseif geometry === :triangular
        x = Float64(vertex_angle_deg)
    else
        x = inner_diameter_m / outer_diameter_m
        factor = 0.86 * x^(-0.16)
    end
    tables = fluids_pipe_tl_shape_tables(geometry)
    friction = clamped_table_value(tables.friction_x, tables.friction, x)
    nusselt = clamped_table_value(tables.nusselt_x, tables.nusselt, x)
    return friction, nusselt, factor
end

"""
    FluidsPipeSectionTL

Fluids Pipe (TL)의 분할 하나 (작업 501k)다. `FluidsPipeSegmentTL` (마찰, 국부 저항, 높이)에 열전달 방식, 유연한 벽,
환형 Nu 배수를 더한다. 상태는 [p_I, T_I, (관성이면 ṁ_A, ṁ_B), (유연한 벽이면 벽 변수 X)]다.

열전달 (`heat_transfer`): 501i의 틀 (입구와 관 안 물성의 평균, NTU = Nu (4L/D_h)/(|Re| Pr) ≤ 30,
Q = ṁ c_p (T_H − T_in)(1 − e^(−NTU)), 두 방향을 Re_avg ±Re_lam/100에서 3차 이음, 전도 k_I S_H/D_h (T_H − T_I))에서
Nu만 다르다.
- `:gnielinski`: 501i의 Gnielinski 식 (마찰 계수는 Haaland, 거칠기는 관의 거칠기).
- `:dittus_boelter`: a Re^b Pr^c. `:nominal`: Nu = K_N |ṁ|^0.8 D_h/(k S_H), K_N = K/N.
  이 셋은 |Re|에서 층류 Nu와 Re_lam ~ Re_tur 3차로 잇는다.
- `:colburn`: j(|Re|) √(Re² + Re_1²) Pr^(1/3) (j는 선형 보간, 끝값). `:nusselt_table`: Nu(|Re|, Pr) 두 방향 선형 보간.
- 공칭 K = Σ f_k c_p(T_in,k, 1 atm) ṁ_k^1.8/Σ ṁ_k^1.6, f_k = ln((T_w − T_in)/(T_w − T_out)) (최소 제곱).
  유연한 벽이면 K에 (S_N/S)^0.4 (4 S_N/(π D_N²))^1.4를 곱한다.
- 모든 Nu에 `nusselt_factor` (환형 0.86 (d_i/d_o)^(−0.16), 나머지 1)를 곱한다.

유연한 벽 (`wall`): p_g = p_I − 1 atm, ΔT = T_I − T_ref (열팽창을 끄면 0), τ dX/dt = X_static − X.
- `:area`: S = S_N + K_ps p_g + 2 α S_N ΔT. `:area_table`: S = S_N + ΔS(p_g) + 2 α S_N ΔT
  (ΔS는 첫 압력 아래 (0, 0)과 첫 점의 직선, 표 사이 선형, 끝 밖 끝 두 점의 직선).
- `:diameter`: D = D_N + K_pd p_g + α D_N ΔT. `:linear_elastic`, `:multilinear_elastic`: D = D_N (1 + ε) + α D_N ΔT
  (ε는 `FluidsPipeIL`과 같고 고리 응력에 현재 지름을 쓴다).
- 다른 단면 값은 닮은꼴: D = D_N √(S/S_N) 또는 S = S_N (D/D_N)². 마찰, 열전달, 상대 거칠기, 관성, 체적은 현재 S, D를 쓴다.
  공칭 마찰 손실은 (S_N/S)²을 곱한다.
- 질량: V dρ/dt = Σṁ − ρ V̇. 에너지: V d(ρu)/dt = ΣΦ + Q − ρ h V̇ − ṁ_avg g Δz − Ė_k (벽이 하는 일 −p V̇ 포함).
"""
struct FluidsPipeSectionTL <: Component
    base::FluidsPipeSegmentTL
    roughness_m::Float64
    heat_roughness_m::Float64
    heat_transfer::Symbol
    nusselt_factor::Float64
    dittus_boelter::NTuple{3, Float64}
    colburn_reynolds::Vector{Float64}
    colburn_factor::Vector{Float64}
    nusselt_reynolds::Vector{Float64}
    nusselt_prandtl::Vector{Float64}
    nusselt_table::Matrix{Float64}
    heat_nominal::NTuple{4, Vector{Float64}}
    nominal_heat_coefficient::Float64
    segments::Int
    wall::Symbol
    area_gain_m2_Pa::Float64
    gauge_pressure_table_Pa::Vector{Float64}
    area_gain_table_m2::Vector{Float64}
    diameter_gain_m_Pa::Float64
    wall_thickness_m::Float64
    youngs_modulus_Pa::Float64
    poisson_ratio::Float64
    stress_table_Pa::Vector{Float64}
    strain_table::Vector{Float64}
    wall_time_constant_s::Float64
    wall_expansion_1_K::Float64
    wall_reference_temperature_K::Float64
end

"""
    fluids_pipe_tl_section(segment::FluidsPipeSegmentTL; segments, roughness_m, heat_transfer, nusselt_factor, …)

`FluidsPipeSectionTL`을 만들고 값을 검사한다. 키워드는 `FluidsPipeTL`과 같다.
검사: 표는 길이가 맞고 Re, Pr, 압력, 응력, 변형률이 증가한다. 공칭 열전달은 T_w > T_out > T_in (또는 모두 반대)이다.
벽 두께, E, τ > 0, 0 ≤ ν < 0.5, α ≥ 0이다.
"""
function fluids_pipe_tl_section(segment::FluidsPipeSegmentTL; segments, roughness_m, heat_transfer, nusselt_factor,
        dittus_boelter_coefficient, dittus_boelter_reynolds_power, dittus_boelter_prandtl_power, colburn_reynolds_table,
        colburn_factor_table, nusselt_reynolds_table, nusselt_prandtl_table, nusselt_table, heat_nominal_mass_flow_kg_s,
        heat_nominal_inlet_temperature_K, heat_nominal_outlet_temperature_K, heat_nominal_wall_temperature_K, wall,
        area_gain_m2_Pa, gauge_pressure_table_Pa, area_gain_table_m2, diameter_gain_m_Pa, wall_thickness_m,
        youngs_modulus_Pa, poisson_ratio, stress_table_Pa, strain_table, wall_time_constant_s, thermal_expansion,
        wall_expansion_1_K, wall_reference_temperature_K)
    dittus_boelter = (positive_liquid_parameter(dittus_boelter_coefficient, :dittus_boelter_coefficient),
        liquid_parameter(dittus_boelter_reynolds_power, :dittus_boelter_reynolds_power),
        liquid_parameter(dittus_boelter_prandtl_power, :dittus_boelter_prandtl_power))
    colburn_reynolds = Float64.(collect(colburn_reynolds_table))
    colburn_factor = Float64.(collect(colburn_factor_table))
    fluids_pipe_tl_check_table(colburn_reynolds, length(colburn_factor), :colburn_reynolds_table)
    nusselt_reynolds = Float64.(collect(nusselt_reynolds_table))
    nusselt_prandtl = Float64.(collect(nusselt_prandtl_table))
    nusselt_values = Float64.(reshape(collect(nusselt_table), size(nusselt_table, 1), size(nusselt_table, 2)))
    fluids_pipe_tl_check_table(nusselt_reynolds, size(nusselt_values, 1), :nusselt_reynolds_table)
    fluids_pipe_tl_check_table(nusselt_prandtl, size(nusselt_values, 2), :nusselt_prandtl_table)
    flows = Float64.(collect(heat_nominal_mass_flow_kg_s))
    inlet = Float64.(collect(heat_nominal_inlet_temperature_K))
    outlet = Float64.(collect(heat_nominal_outlet_temperature_K))
    wall_temperatures = Float64.(collect(heat_nominal_wall_temperature_K))
    lengths = (length(inlet), length(outlet), length(wall_temperatures))
    if isempty(flows) || any(!=(length(flows)), lengths) || any(<=(0), flows)
        throw(ArgumentError("heat nominal vectors must have equal length and positive mass flows"))
    end
    ratios = (wall_temperatures .- inlet) ./ (wall_temperatures .- outlet)
    if any(<=(1), ratios)
        throw(ArgumentError("heat nominal outlet temperatures must lie between inlet and wall temperatures"))
    end
    gauge_pressures = Float64.(collect(gauge_pressure_table_Pa))
    area_gains = Float64.(collect(area_gain_table_m2))
    fluids_pipe_tl_check_table(gauge_pressures, length(area_gains), :gauge_pressure_table_Pa)
    if gauge_pressures[1] <= 0
        throw(ArgumentError("gauge_pressure_table_Pa must start above zero"))
    end
    stresses = Float64.(collect(stress_table_Pa))
    strains = Float64.(collect(strain_table))
    fluids_pipe_tl_check_table(stresses, length(strains), :stress_table_Pa)
    if any(<=(0), stresses) || any(<=(0), strains) || any(<=(0), diff(strains))
        throw(ArgumentError("stress_table_Pa and strain_table must be positive and increasing"))
    end
    wall_thickness_m = positive_liquid_parameter(wall_thickness_m, :wall_thickness_m)
    youngs_modulus_Pa = positive_liquid_parameter(youngs_modulus_Pa, :youngs_modulus_Pa)
    poisson_ratio = liquid_parameter(poisson_ratio, :poisson_ratio)
    if poisson_ratio < 0 || poisson_ratio >= 0.5
        throw(ArgumentError("poisson_ratio must lie in [0, 0.5)"))
    end
    wall_time_constant_s = positive_liquid_parameter(wall_time_constant_s, :wall_time_constant_s)
    wall_expansion_1_K = liquid_parameter(wall_expansion_1_K, :wall_expansion_1_K)
    if wall_expansion_1_K < 0
        throw(ArgumentError("wall_expansion_1_K must be nonnegative"))
    end
    expansion = liquid_flag(thermal_expansion, :thermal_expansion) ? wall_expansion_1_K : 0.0
    # Gnielinski의 거칠기는 관의 거칠기다 (Simscape의 공칭·표 마찰 조합은 1.52e-6 m, docstring 참고).
    return FluidsPipeSectionTL(segment, roughness_m, roughness_m, heat_transfer, Float64(nusselt_factor),
        dittus_boelter, colburn_reynolds, colburn_factor, nusselt_reynolds, nusselt_prandtl, nusselt_values,
        (flows, inlet, outlet, wall_temperatures), 0.0, Int(segments), wall,
        liquid_parameter(area_gain_m2_Pa, :area_gain_m2_Pa), gauge_pressures, area_gains,
        liquid_parameter(diameter_gain_m_Pa, :diameter_gain_m_Pa), wall_thickness_m, youngs_modulus_Pa, poisson_ratio,
        stresses, strains, wall_time_constant_s, expansion,
        positive_liquid_parameter(wall_reference_temperature_K, :wall_reference_temperature_K))
end

# 표의 x는 증가하고 길이가 count여야 한다.
function fluids_pipe_tl_check_table(xs, count, name)
    if isempty(xs) || length(xs) != count || any(<=(0), diff(xs))
        throw(ArgumentError("$name must increase and match its table values"))
    end
    return nothing
end

function with_domain_parameters(component::FluidsPipeSectionTL, port_parameters)
    base = with_domain_parameters(component.base, port_parameters)
    coefficient = fluids_pipe_tl_nominal_heat(base.pipe.fluid, component.heat_nominal) / component.segments
    return FluidsPipeSectionTL(base, component.roughness_m, component.heat_roughness_m, component.heat_transfer,
        component.nusselt_factor, component.dittus_boelter, component.colburn_reynolds, component.colburn_factor,
        component.nusselt_reynolds, component.nusselt_prandtl, component.nusselt_table, component.heat_nominal,
        coefficient, component.segments, component.wall, component.area_gain_m2_Pa, component.gauge_pressure_table_Pa,
        component.area_gain_table_m2, component.diameter_gain_m_Pa, component.wall_thickness_m,
        component.youngs_modulus_Pa, component.poisson_ratio, component.stress_table_Pa, component.strain_table,
        component.wall_time_constant_s, component.wall_expansion_1_K, component.wall_reference_temperature_K)
end

# 공칭 열전달 계수 K (W/K per (kg/s)^0.8, 관 전체)의 최소 제곱 값.
function fluids_pipe_tl_nominal_heat(fluid, heat_nominal)
    flows, inlet, outlet, wall = heat_nominal
    numerator = 0.0
    denominator = 0.0
    for k in eachindex(flows)
        logarithm = log((wall[k] - inlet[k]) / (wall[k] - outlet[k]))
        specific_heat = tl_specific_heat(fluid, inlet[k], FLUIDS_PIPE_TL_ATMOSPHERE_PA).value
        numerator += logarithm * specific_heat * flows[k]^1.8
        denominator += flows[k]^1.6
    end
    return numerator / denominator
end

port_domains(component::FluidsPipeSectionTL) = port_domains(component.base)
port_node_suffixes(component::FluidsPipeSectionTL) = port_node_suffixes(component.base)
component_internals(component::FluidsPipeSectionTL) = component_internals(component.base)
has_state_dependent_coefficients(::FluidsPipeSectionTL) = true
is_linear(::FluidsPipeSectionTL) = false
initial_internals(component::FluidsPipeSectionTL) = initial_internals(component.base)

fluids_pipe_tl_flexible(component::FluidsPipeSectionTL) = component.wall !== :rigid
fluids_pipe_tl_area_wall(component::FluidsPipeSectionTL) = component.wall === :area || component.wall === :area_table

function component_states(component::FluidsPipeSectionTL)
    count = component_states(component.base)
    if fluids_pipe_tl_flexible(component)
        count += 1
    end
    return count
end

# 벽 변수 X의 상태 번호
fluids_pipe_tl_wall_state(component::FluidsPipeSectionTL) = component.base.pipe.fluid_inertia ? 5 : 3

function initial_states(component::FluidsPipeSectionTL)
    states = initial_states(component.base)
    if fluids_pipe_tl_flexible(component)
        pipe = component.base.pipe
        push!(states, fluids_pipe_tl_initial_wall(component, pipe.initial_pressure_Pa, pipe.initial_temperature_K))
    end
    return states
end

function limit_newton_step!(component::FluidsPipeSectionTL, view, p, step)
    limit_newton_step!(component.base.pipe, view, p, step)
    return nothing
end

# 면적 표의 ΔS(p_g): 첫 압력 아래는 (0, 0)과 첫 점의 직선, 표 사이 선형, 끝 밖은 끝 두 점의 직선.
function fluids_pipe_tl_area_table(component::FluidsPipeSectionTL, gauge_Pa)
    pressures = component.gauge_pressure_table_Pa
    values = component.area_gain_table_m2
    if gauge_Pa < pressures[1] || length(pressures) == 1
        return values[1] * gauge_Pa / pressures[1]
    end
    k = clamp(searchsortedlast(pressures, gauge_Pa), 1, length(pressures) - 1)
    return values[k] + (values[k + 1] - values[k]) * (gauge_Pa - pressures[k]) / (pressures[k + 1] - pressures[k])
end

# 응력-변형 곡선의 전체 변형률 (`fluids_pipe_total_strain`와 같다).
function fluids_pipe_tl_total_strain(component::FluidsPipeSectionTL, stress)
    stresses = component.stress_table_Pa
    strains = component.strain_table
    if stress <= stresses[1]
        return stress / component.youngs_modulus_Pa
    end
    if length(stresses) == 1
        return strains[1] + (stress - stresses[1]) / component.youngs_modulus_Pa
    end
    k = clamp(searchsortedlast(stresses, stress), 1, length(stresses) - 1)
    return strains[k] + (strains[k + 1] - strains[k]) * (stress - stresses[k]) / (stresses[k + 1] - stresses[k])
end

"""
    fluids_pipe_tl_static_wall(component, pressure_Pa, temperature_K, diameter_m)

벽 변수의 정적 값 (면적 방식은 S [m²], 나머지는 D [m])이다. 식은 `FluidsPipeSectionTL` 설명에 있다.
탄성 벽의 고리 응력은 `diameter_m` (현재 지름)으로 계산한다.
"""
function fluids_pipe_tl_static_wall(component::FluidsPipeSectionTL, pressure_Pa, temperature_K, diameter_m)
    pipe = component.base.pipe
    nominal_area = pipe.area_m2
    nominal_diameter = pipe.hydraulic_diameter_m
    gauge_Pa = pressure_Pa - FLUIDS_PIPE_TL_ATMOSPHERE_PA
    expansion = component.wall_expansion_1_K * (temperature_K - component.wall_reference_temperature_K)
    wall = component.wall
    if wall === :area
        return nominal_area + component.area_gain_m2_Pa * gauge_Pa + 2 * nominal_area * expansion
    end
    if wall === :area_table
        return nominal_area + fluids_pipe_tl_area_table(component, gauge_Pa) + 2 * nominal_area * expansion
    end
    if wall === :diameter
        return nominal_diameter + component.diameter_gain_m_Pa * gauge_Pa + nominal_diameter * expansion
    end
    E = component.youngs_modulus_Pa
    hoop = gauge_Pa * diameter_m / (2 * component.wall_thickness_m)
    strain = (hoop - component.poisson_ratio * hoop / 2) / E
    if wall === :multilinear_elastic
        von_mises = sqrt(3 / 4) * hoop
        total = fluids_pipe_tl_total_strain(component, abs(von_mises))
        if total > 0
            secant = abs(von_mises) / total
            strain += 3 / 2 * (1 / secant - 1 / E) * hoop / 2
        end
    end
    return nominal_diameter * (1 + strain) + nominal_diameter * expansion
end

# 시작 압력과 온도의 정적 벽 변수. 탄성 벽은 D = D_static(p, T, D)를 고정점 반복으로 푼다.
function fluids_pipe_tl_initial_wall(component::FluidsPipeSectionTL, pressure_Pa, temperature_K)
    value = fluids_pipe_tl_static_wall(component, pressure_Pa, temperature_K, component.base.pipe.hydraulic_diameter_m)
    if fluids_pipe_tl_area_wall(component)
        return value
    end
    for _ in 1:500
        next_value = fluids_pipe_tl_static_wall(component, pressure_Pa, temperature_K, value)
        converged = abs(next_value - value) <= 1e-15 * abs(value)
        value = next_value
        if converged
            break
        end
    end
    return value
end

# 현재 단면 (S, D)
function fluids_pipe_tl_geometry(component::FluidsPipeSectionTL, view, point)
    pipe = component.base.pipe
    if !fluids_pipe_tl_flexible(component)
        return pipe.area_m2, pipe.hydraulic_diameter_m
    end
    wall_value = state(point, view, fluids_pipe_tl_wall_state(component))
    if fluids_pipe_tl_area_wall(component)
        return wall_value, pipe.hydraulic_diameter_m * sqrt(wall_value / pipe.area_m2)
    end
    return pipe.area_m2 * (wall_value / pipe.hydraulic_diameter_m)^2, wall_value
end

# 현재 단면의 분할 (마찰 식에 넘긴다). 공칭 마찰은 (S_N/S)²을 곱한다.
function fluids_pipe_tl_current_segment(component::FluidsPipeSectionTL, area_m2, diameter_m)
    base = component.base
    pipe = base.pipe
    if !fluids_pipe_tl_flexible(component)
        return base
    end
    roughness_term = (component.roughness_m / diameter_m / 3.7)^1.11
    current = PipeTL(pipe.length_m, area_m2, diameter_m, pipe.added_length_m, roughness_term, pipe.laminar_reynolds,
        pipe.turbulent_reynolds, pipe.shape_factor, pipe.laminar_nusselt, pipe.fluid_inertia, pipe.initial_pressure_Pa,
        pipe.initial_temperature_K, pipe.initial_mass_flow_kg_s, pipe.fluid)
    nominal_coefficient = base.half_nominal_coefficient * (pipe.area_m2 / area_m2)^2
    return FluidsPipeSegmentTL(current, base.friction, base.half_length_m, base.half_loss_coefficient,
        nominal_coefficient, base.reversal_mass_flow_kg_s, base.reynolds_table, base.friction_factor_table,
        base.half_elevation_m, base.gravity_m_s2)
end

# 물성 값을 온도의 이중수로 만든다 (T_in이 이중수일 때 ∂/∂T_in이 들어간다).
@inline function fluids_pipe_tl_property_dual(property, temperature)
    return property.value + property.slope_T * (temperature - dual_value(temperature))
end

# 층류와 난류 Nu를 |Re|에서 Re_lam ~ Re_tur 3차로 잇는다.
@inline function fluids_pipe_tl_blend_nusselt(pipe, reynolds, laminar, turbulent)
    if reynolds <= pipe.laminar_reynolds
        return laminar + zero(turbulent)
    end
    if reynolds >= pipe.turbulent_reynolds
        return turbulent
    end
    u = (reynolds - pipe.laminar_reynolds) / (pipe.turbulent_reynolds - pipe.laminar_reynolds)
    weight = 3 * u^2 - 2 * u^3
    return (1 - weight) * laminar + weight * turbulent
end

# 두 방향 선형 보간 (끝값) Nu(Re, Pr). Re, Pr은 실수 또는 이중수다.
function fluids_pipe_tl_nusselt_table(component::FluidsPipeSectionTL, reynolds, prandtl)
    reynolds_table = component.nusselt_reynolds
    prandtl_table = component.nusselt_prandtl
    table = component.nusselt_table
    i, s = fluids_pipe_tl_table_cell(reynolds_table, reynolds)
    j, t = fluids_pipe_tl_table_cell(prandtl_table, prandtl)
    low = (1 - t) * table[i, j] + t * table[i, j + 1]
    high = (1 - t) * table[i + 1, j] + t * table[i + 1, j + 1]
    return (1 - s) * low + s * high
end

# 표의 구간 번호와 구간 안 위치 (끝 밖은 0 또는 1에서 멈춘다). 표가 한 점이면 (1, 0)이다.
function fluids_pipe_tl_table_cell(table, x)
    if length(table) == 1
        return 1, zero(x)
    end
    if x <= table[1]
        return 1, zero(x)
    end
    if x >= table[end]
        return length(table) - 1, one(x)
    end
    k = searchsortedlast(table, dual_value(x))
    return k, (x - table[k]) / (table[k + 1] - table[k])
end

"""
    fluids_pipe_tl_inlet_heat(component, area_m2, diameter_m, flow, inlet_temperature, wall_temperature, pressure_Pa,
        volume_properties)

한 방향 흐름 (입구 온도 T_in)의 벽 대류 열유량 Q [W]다 (`FluidsPipeSectionTL`의 열전달 식).
flow, inlet_temperature, wall_temperature는 실수 또는 이중수다.
"""
function fluids_pipe_tl_inlet_heat(component::FluidsPipeSectionTL, area_m2, diameter_m, flow, inlet_temperature,
        wall_temperature, pressure_Pa, volume_properties)
    pipe = component.base.pipe
    fluid = pipe.fluid
    inlet_value = dual_value(inlet_temperature)
    viscosity = (fluids_pipe_tl_property_dual(tl_dynamic_viscosity(fluid, inlet_value, pressure_Pa), inlet_temperature) +
        volume_properties.viscosity) / 2
    conductivity = (fluids_pipe_tl_property_dual(tl_conductivity(fluid, inlet_value, pressure_Pa), inlet_temperature) +
        volume_properties.conductivity) / 2
    prandtl = (fluids_pipe_tl_property_dual(tl_prandtl(fluid, inlet_value, pressure_Pa), inlet_temperature) +
        volume_properties.prandtl) / 2
    reynolds = flow * diameter_m / (area_m2 * viscosity)
    size = abs(reynolds)
    surface_ratio = 4 * pipe.length_m / diameter_m
    heat = component.heat_transfer
    if heat === :colburn
        first_reynolds = component.colburn_reynolds[1]
        j_factor = fluids_pipe_tl_colburn(component, size)
        nusselt = j_factor * sqrt(size^2 + first_reynolds^2) * prandtl^(1 / 3)
    elseif heat === :nusselt_table
        nusselt = fluids_pipe_tl_nusselt_table(component, size, prandtl)
    else
        if heat === :gnielinski
            limited = size
            if size < 1000
                limited = zero(size) + 1000.0
            end
            argument = 6.9 / limited + fluids_pipe_tl_heat_roughness_term(component, diameter_m)
            friction_factor = 1 / (1.8 * log(argument) / log(10.0))^2
            root = sqrt(friction_factor / 8)
            denominator = 1 + 12.7 * root * (prandtl^(2 / 3) - 1)
            if denominator < 1e-6
                denominator = zero(denominator) + 1e-6
            end
            turbulent = friction_factor / 8 * (limited - 1000) * prandtl / denominator
        elseif heat === :dittus_boelter
            a, b, c = component.dittus_boelter
            turbulent = a * size^b * prandtl^c
        else
            coefficient = component.nominal_heat_coefficient * fluids_pipe_tl_nominal_scale(component, area_m2)
            surface_m2 = surface_ratio * area_m2
            turbulent = coefficient * abs(flow)^0.8 * diameter_m / (conductivity * surface_m2)
        end
        nusselt = fluids_pipe_tl_blend_nusselt(pipe, size, pipe.laminar_nusselt, turbulent)
    end
    nusselt = nusselt * component.nusselt_factor
    maximum_ntu = 30.0
    if size * prandtl * maximum_ntu > nusselt * surface_ratio
        ntu = nusselt * surface_ratio / (size * prandtl)
    else
        ntu = zero(nusselt) + maximum_ntu
    end
    capacity = reynolds * area_m2 / diameter_m * prandtl * conductivity
    return capacity * (wall_temperature - inlet_temperature) * (1 - exp(-ntu))
end

# Gnielinski 식의 거칠기 항 (ε_h/(3.7 D))^1.11 (현재 지름)
fluids_pipe_tl_heat_roughness_term(component::FluidsPipeSectionTL, diameter_m) =
    (component.heat_roughness_m / diameter_m / 3.7)^1.11

# 유연한 벽의 공칭 열전달 배수 (S_N/S)^0.4 (4 S_N/(π D_N²))^1.4. 단단한 벽은 1이다.
function fluids_pipe_tl_nominal_scale(component::FluidsPipeSectionTL, area_m2)
    if !fluids_pipe_tl_flexible(component)
        return 1.0
    end
    pipe = component.base.pipe
    shape = 4 * pipe.area_m2 / (π * pipe.hydraulic_diameter_m^2)
    return (pipe.area_m2 / area_m2)^0.4 * shape^1.4
end

# Colburn 계수 j(Re): 선형 보간, 끝값.
function fluids_pipe_tl_colburn(component::FluidsPipeSectionTL, reynolds)
    k, s = fluids_pipe_tl_table_cell(component.colburn_reynolds, reynolds)
    values = component.colburn_factor
    if length(values) == 1
        return zero(reynolds) + values[1]
    end
    return (1 - s) * values[k] + s * values[k + 1]
end

"""
    fluids_pipe_tl_heat_flow(component, area_m2, diameter_m, flow_a, flow_b, temperature_a, temperature_b,
        wall_temperature, pressure_Pa, temperature_K)

벽에서 액체로 들어가는 열유량 Q_conv + Q_cond [W]다. 두 방향 열유량을 Re_avg ±Re_lam/100에서 3차로 잇는다
(`pipe_heat_flow`와 같은 틀). 유량과 온도는 실수 또는 이중수다.
"""
function fluids_pipe_tl_heat_flow(component::FluidsPipeSectionTL, area_m2, diameter_m, flow_a, flow_b, temperature_a,
        temperature_b, wall_temperature, pressure_Pa, temperature_K)
    pipe = component.base.pipe
    fluid = pipe.fluid
    volume_viscosity = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    volume_conductivity = tl_conductivity(fluid, temperature_K, pressure_Pa).value
    volume_prandtl = tl_prandtl(fluid, temperature_K, pressure_Pa).value
    volume_properties = (viscosity=volume_viscosity, conductivity=volume_conductivity, prandtl=volume_prandtl)
    average_flow = (flow_a - flow_b) / 2
    forward = fluids_pipe_tl_inlet_heat(component, area_m2, diameter_m, average_flow, temperature_a, wall_temperature,
        pressure_Pa, volume_properties)
    backward = fluids_pipe_tl_inlet_heat(component, area_m2, diameter_m, -average_flow, temperature_b, wall_temperature,
        pressure_Pa, volume_properties)
    average_reynolds = average_flow * diameter_m / (area_m2 * volume_viscosity)
    blend_limit = pipe.laminar_reynolds / 100
    if average_reynolds <= -blend_limit
        convection = backward
    elseif average_reynolds >= blend_limit
        convection = forward
    else
        u = (average_reynolds + blend_limit) / (2 * blend_limit)
        weight = 3 * u^2 - 2 * u^3
        convection = (1 - weight) * backward + weight * forward
    end
    surface_m2 = 4 * area_m2 * pipe.length_m / diameter_m
    conduction = volume_conductivity * surface_m2 / diameter_m * (wall_temperature - temperature_K)
    return convection + conduction
end

@inline function evaluate!(residual, jacobian, component::FluidsPipeSectionTL, view, point, mode)
    pipe = component.base.pipe
    fluid = pipe.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    area_m2, diameter_m = fluids_pipe_tl_geometry(component, view, point)
    segment = fluids_pipe_tl_current_segment(component, area_m2, diameter_m)
    density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
    viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    conductance = port_conductance(fluid, area_m2, pipe.length_m / 2)

    for k in 1:2
        mass_port = 2k - 1
        energy_port = 2k
        columns = pipe_port_columns(pipe, view, k)
        mass_flow_kg_s = pipe_port_flow(pipe, view, point, k)
        energy_flow_W = point.z[columns.energy]
        add_flow!(residual, view, mass_port, mass_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), columns.flow, 1.0)
        add_jacobian!(jacobian, port_node(view, energy_port), columns.energy, 1.0)
        # 관성이 없으면 포트 압력 식 p_port − p_I − δ(ṁ) ∓ ρ g δz = 0을 ṁ 열의 행에 둔다.
        if !pipe.fluid_inertia
            loss_Pa, loss_slope = fluids_tl_port_loss(segment, k, mass_flow_kg_s, density_kg_m3, viscosity_Pa_s)
            residual[columns.flow] += across(point, view, mass_port) - pressure_Pa - loss_Pa
            add_jacobian!(jacobian, columns.flow, port_node(view, mass_port), 1.0)
            add_jacobian!(jacobian, columns.flow, columns.flow, -loss_slope)
        end
        convection = ConvectionColumns(columns.flow, columns.energy, columns.temperature, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0,
            mass_flow_kg_s, energy_flow_W, point.z[columns.temperature], inner_energy_J_kg, columns.energy,
            columns.temperature, mass_port, energy_port)
    end

    # 열 포트: Q_H − (Q_conv + Q_cond) = 0. 편미분은 이중수 (ṁ_A, ṁ_B, T_A, T_B, T_H)로 구한다.
    heat_port = 5
    heat_column = view.internals[end]
    heat_W = point.z[heat_column]
    add_flow!(residual, view, heat_port, heat_W)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    flow_a, flow_b, temperature_a, temperature_b, wall_temperature = seed_duals((
        Float64(pipe_port_flow(pipe, view, point, 1)), Float64(pipe_port_flow(pipe, view, point, 2)),
        Float64(across(point, view, 2)), Float64(across(point, view, 4)), Float64(across(point, view, heat_port))))
    wall_heat = fluids_pipe_tl_heat_flow(component, area_m2, diameter_m, flow_a, flow_b, temperature_a, temperature_b,
        wall_temperature, pressure_Pa, temperature_K)
    slopes = wall_heat.partials
    residual[heat_column] += heat_W - dual_value(wall_heat)
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    add_jacobian!(jacobian, heat_column, pipe_port_columns(pipe, view, 1).flow, -slopes[1])
    add_jacobian!(jacobian, heat_column, pipe_port_columns(pipe, view, 2).flow, -slopes[2])
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -slopes[3])
    add_jacobian!(jacobian, heat_column, port_node(view, 4), -slopes[4])
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -slopes[5])
    return nothing
end

@inline function state_derivatives!(dx, component::FluidsPipeSectionTL, view, point, mode)
    base = component.base
    pipe = base.pipe
    fluid = pipe.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    area_m2, diameter_m = fluids_pipe_tl_geometry(component, view, point)
    segment = fluids_pipe_tl_current_segment(component, area_m2, diameter_m)
    flow_a_kg_s = pipe_port_flow(pipe, view, point, 1)
    flow_b_kg_s = pipe_port_flow(pipe, view, point, 2)
    energy_inflow_W = point.z[pipe_port_columns(pipe, view, 1).energy] +
        point.z[pipe_port_columns(pipe, view, 2).energy] + point.z[view.internals[end]]
    volume_m3 = area_m2 * pipe.length_m
    density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
    # 높이 항: −ṁ_avg g Δz_분할.
    average_flow_kg_s = (flow_a_kg_s - flow_b_kg_s) / 2
    energy_inflow_W -= average_flow_kg_s * base.gravity_m_s2 * 2 * base.half_elevation_m

    if pipe.fluid_inertia
        viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
        loss_a_Pa, _ = fluids_tl_port_loss(segment, 1, flow_a_kg_s, density_kg_m3, viscosity_Pa_s)
        loss_b_Pa, _ = fluids_tl_port_loss(segment, 2, flow_b_kg_s, density_kg_m3, viscosity_Pa_s)
        # 관성 압력 I = p_port − p_I − δ ∓ ρ g δz = (L/(2 S)) dṁ/dt (현재 S).
        inertia_a_Pa = across(point, view, 1) - pressure_Pa - loss_a_Pa
        inertia_b_Pa = across(point, view, 3) - pressure_Pa - loss_b_Pa
        inertance = pipe.length_m / (2 * area_m2)
        dx[view.states[3]] = inertia_a_Pa / inertance
        dx[view.states[4]] = inertia_b_Pa / inertance
        kinetic_energy_J = (flow_a_kg_s^2 + flow_b_kg_s^2) * pipe.length_m / (4 * area_m2 * density_kg_m3)
        kinetic_rate_W = (flow_a_kg_s * inertia_a_Pa + flow_b_kg_s * inertia_b_Pa) / density_kg_m3 -
            kinetic_energy_J * (flow_a_kg_s + flow_b_kg_s) / (density_kg_m3 * volume_m3)
        energy_inflow_W -= kinetic_rate_W
    end

    mass_inflow_kg_s = flow_a_kg_s + flow_b_kg_s
    if fluids_pipe_tl_flexible(component)
        wall_state = fluids_pipe_tl_wall_state(component)
        wall_value = state(point, view, wall_state)
        static_value = fluids_pipe_tl_static_wall(component, pressure_Pa, temperature_K, diameter_m)
        wall_rate = (static_value - wall_value) / component.wall_time_constant_s
        dx[view.states[wall_state]] = wall_rate
        if fluids_pipe_tl_area_wall(component)
            area_rate = wall_rate
        else
            area_rate = 2 * pipe.area_m2 * wall_value * wall_rate / pipe.hydraulic_diameter_m^2
        end
        volume_rate = pipe.length_m * area_rate
        enthalpy = tl_internal_energy(fluid, temperature_K, pressure_Pa).value + pressure_Pa / density_kg_m3
        mass_inflow_kg_s -= density_kg_m3 * volume_rate
        energy_inflow_W -= density_kg_m3 * enthalpy * volume_rate
    end

    pressure_rate, temperature_rate = chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K, mass_inflow_kg_s,
        energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end

"""
    FluidsPipeIncompressibleTL

압축성이 없는 Fluids Pipe (TL)이다 (작업 501k). 분할 수, 관성, 유연한 벽은 쓰지 않는다 (늘 분할 하나).
포트 순서와 열전달은 `FluidsPipeSectionTL` (단단한 벽)과 같다. 상태는 [T_I, p*]다.
- ṁ_A + ṁ_B = 0, p_I = (p_A + p_B)/2, p_A − p_B = 2 δ(ṁ_A) + ρ* g Δz (δ는 반 관 마찰 손실, 물성은 (T_I, p_I)).
- p*는 밀도를 일정하게 두는 숨은 압력이다: ṗ* = α β Ṫ_I (물성은 (T_I, p*)).
- 에너지: [(ρ*h*/β* − T_I α*) ṗ* + (c_p* − h*α*) ρ* Ṫ_I] V ρ_nom/ρ* = Φ_A + Φ_B + Q − ṁ_A g Δz.
  ρ_nom = ρ(T_nom, p_nom), 별표는 (T_I, p*)의 값이다.
p*의 시작값은 initial_pressure_Pa다 (Simscape는 시작 시각의 p_I).
"""
struct FluidsPipeIncompressibleTL <: Component
    section::FluidsPipeSectionTL
    nominal_pressure_Pa::Float64
    nominal_temperature_K::Float64
end

function with_domain_parameters(component::FluidsPipeIncompressibleTL, port_parameters)
    section = with_domain_parameters(component.section, port_parameters)
    return FluidsPipeIncompressibleTL(section, component.nominal_pressure_Pa, component.nominal_temperature_K)
end

port_domains(component::FluidsPipeIncompressibleTL) = port_domains(component.section)
port_node_suffixes(component::FluidsPipeIncompressibleTL) = port_node_suffixes(component.section)
has_state_dependent_coefficients(::FluidsPipeIncompressibleTL) = true
is_linear(::FluidsPipeIncompressibleTL) = false
component_states(::FluidsPipeIncompressibleTL) = 2

# 내부 미지수 순서: [ṁ_A, Φ_A, T_cA, Φ_B, T_cB, Q_H]
component_internals(::FluidsPipeIncompressibleTL) = 6

function initial_states(component::FluidsPipeIncompressibleTL)
    pipe = component.section.base.pipe
    return [pipe.initial_temperature_K, pipe.initial_pressure_Pa]
end

function initial_internals(component::FluidsPipeIncompressibleTL)
    temperature_K = component.section.base.pipe.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, temperature_K, 0.0]
end

function limit_newton_step!(component::FluidsPipeIncompressibleTL, view, p, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[3], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[5], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::FluidsPipeIncompressibleTL, view, point, mode)
    section = component.section
    base = section.base
    pipe = base.pipe
    fluid = pipe.fluid
    temperature_K = state(point, view, 1)
    hidden_pressure_Pa = state(point, view, 2)
    pressure_Pa = (across(point, view, 1) + across(point, view, 3)) / 2
    density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
    viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    hidden_density = tl_density(fluid, temperature_K, hidden_pressure_Pa).value
    conductance = port_conductance(fluid, pipe.area_m2, pipe.length_m / 2)
    flow_column = view.internals[1]
    flow_kg_s = point.z[flow_column]

    # 운동량: p_A − p_B − 2 δ(ṁ_A) − ρ* g Δz = 0 (마찰 δ는 홀함수라 두 반 관이 같다).
    flow = seed_duals((Float64(flow_kg_s),))[1]
    loss = fluids_tl_half_loss(base, flow, density_kg_m3, viscosity_Pa_s)
    head_Pa = hidden_density * base.gravity_m_s2 * 2 * base.half_elevation_m
    residual[flow_column] += across(point, view, 1) - across(point, view, 3) - 2 * dual_value(loss) - head_Pa
    add_jacobian!(jacobian, flow_column, port_node(view, 1), 1.0)
    add_jacobian!(jacobian, flow_column, port_node(view, 3), -1.0)
    add_jacobian!(jacobian, flow_column, flow_column, -2 * loss.partials[1])

    for k in 1:2
        mass_port = 2k - 1
        energy_port = 2k
        energy_column = view.internals[2k]
        temperature_column = view.internals[2k + 1]
        flow_sign = k == 1 ? 1.0 : -1.0
        port_flow_kg_s = flow_sign * flow_kg_s
        energy_flow_W = point.z[energy_column]
        add_flow!(residual, view, mass_port, port_flow_kg_s)
        add_flow!(residual, view, energy_port, energy_flow_W)
        add_jacobian!(jacobian, port_node(view, mass_port), flow_column, flow_sign)
        add_jacobian!(jacobian, port_node(view, energy_port), energy_column, 1.0)
        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, flow_sign,
            port_flow_kg_s, energy_flow_W, point.z[temperature_column], inner_energy_J_kg, energy_column,
            temperature_column, mass_port, energy_port)
    end

    # 열 포트: Q_H − (Q_conv + Q_cond) = 0. 편미분은 이중수 (ṁ_A, T_A, T_B, T_H)로 구한다.
    heat_port = 5
    heat_column = view.internals[end]
    heat_W = point.z[heat_column]
    add_flow!(residual, view, heat_port, heat_W)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    flow_a, temperature_a, temperature_b, wall_temperature = seed_duals((Float64(flow_kg_s),
        Float64(across(point, view, 2)), Float64(across(point, view, 4)), Float64(across(point, view, heat_port))))
    wall_heat = fluids_pipe_tl_heat_flow(section, pipe.area_m2, pipe.hydraulic_diameter_m, flow_a, -flow_a,
        temperature_a, temperature_b, wall_temperature, pressure_Pa, temperature_K)
    slopes = wall_heat.partials
    residual[heat_column] += heat_W - dual_value(wall_heat)
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    add_jacobian!(jacobian, heat_column, flow_column, -slopes[1])
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -slopes[2])
    add_jacobian!(jacobian, heat_column, port_node(view, 4), -slopes[3])
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -slopes[4])
    return nothing
end

@inline function state_derivatives!(dx, component::FluidsPipeIncompressibleTL, view, point, mode)
    base = component.section.base
    pipe = base.pipe
    fluid = pipe.fluid
    temperature_K = state(point, view, 1)
    hidden_pressure_Pa = state(point, view, 2)
    flow_kg_s = point.z[view.internals[1]]
    energy_inflow_W = point.z[view.internals[2]] + point.z[view.internals[4]] + point.z[view.internals[end]]
    energy_inflow_W -= flow_kg_s * base.gravity_m_s2 * 2 * base.half_elevation_m
    # 별표 물성 (T_I, p*)
    density = tl_density(fluid, temperature_K, hidden_pressure_Pa).value
    bulk_modulus = tl_bulk_modulus(fluid, temperature_K, hidden_pressure_Pa).value
    expansion = tl_expansion(fluid, temperature_K, hidden_pressure_Pa).value
    specific_heat = tl_specific_heat(fluid, temperature_K, hidden_pressure_Pa).value
    enthalpy = tl_internal_energy(fluid, temperature_K, hidden_pressure_Pa).value + hidden_pressure_Pa / density
    nominal_density = tl_density(fluid, component.nominal_temperature_K, component.nominal_pressure_Pa).value
    volume_m3 = pipe.area_m2 * pipe.length_m
    # ṗ* = α β Ṫ를 에너지 식에 넣은 Ṫ의 계수
    hidden_pressure_slope = expansion * bulk_modulus
    capacity = ((density * enthalpy / bulk_modulus - temperature_K * expansion) * hidden_pressure_slope +
        (specific_heat - enthalpy * expansion) * density) * volume_m3 * nominal_density / density
    temperature_rate = energy_inflow_W / capacity
    dx[view.states[1]] = temperature_rate
    dx[view.states[2]] = hidden_pressure_slope * temperature_rate
    return nothing
end
