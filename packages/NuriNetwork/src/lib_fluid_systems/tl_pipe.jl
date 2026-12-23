# Simscape Fluids Pipe (TL): N개 분할의 열액체 관. 기본 선택지는 분할마다 Foundation `PipeTL` (작업 501i),
# 마찰·국부 저항·높이 선택지는 분할마다 `FluidsPipeSegmentTL` (작업 501j)이다.

"""
    FluidsPipeTL(; segments=1, length_m=5, geometry=:circular, diameter_m=0.1, …, added_length_m=1,
        roughness_spec=:commercial, roughness_m=nothing, laminar_reynolds=2000, turbulent_reynolds=4000,
        shape_factor=64, laminar_nusselt=3.66, elevation_gain_m=0, gravity_m_s2=9.81, friction=:haaland,
        local_resistance=:equivalent_length, loss_coefficient=0.1, nominal_mass_flow_kg_s=[0.1, 1],
        nominal_pressure_drop_Pa=[1e3, 1e4], reversal_mass_flow_kg_s=1e-6, reynolds_table=[…],
        friction_factor_table=[…], heat_transfer=:gnielinski, dittus_boelter_coefficient=0.023,
        dittus_boelter_reynolds_power=0.8, dittus_boelter_prandtl_power=0.4, colburn_reynolds_table=[100, 150, 1000],
        colburn_factor_table=[0.019, 0.013, 0.002], nusselt_reynolds_table=[100, 150, 1000],
        nusselt_prandtl_table=[1, 10], nusselt_table=[3.72 4.21; 3.75 4.44; 4.21 7.15],
        heat_nominal_mass_flow_kg_s=[0.1, 1], heat_nominal_inlet_temperature_K=[293.15, 293.15],
        heat_nominal_outlet_temperature_K=[300, 300], heat_nominal_wall_temperature_K=[303.15, 303.15], wall=:rigid,
        area_gain_m2_Pa=1e-12, gauge_pressure_table_Pa=[1e5, 1e6], area_gain_table_m2=[1e-5, 1.1e-5],
        diameter_gain_m_Pa=1e-12, wall_thickness_m=0.05, youngs_modulus_Pa=69e9, poisson_ratio=0.33,
        stress_table_Pa=[276e6, 310e6], strain_table=[0.004, 0.02], wall_time_constant_s=0.01,
        thermal_expansion=false, wall_expansion_1_K=24e-6, wall_reference_temperature_K=293.15,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)

Simscape Fluids Pipe (TL)이다. 단면 (S, D_h)은 `fluids_pipe_cross_section`으로 구한다 (원, 환형, 직사각형, 타원,
삼각형, 사용자 지정 S·D_h). 관을 길이 L/N인 분할 N개로 나눈다.
분할 사이에는 열액체 안쪽 마디 `name/s1 … name/s(N−1)`이 있고, 모든 분할의 열 포트는 관의 열 포트 H에 잇는다.
- 기본 선택지 (Haaland, 등가 길이, 높이 0, Gnielinski, 단단한 벽, 환형이 아님)는 분할 i가 Foundation `PipeTL`
  (길이 L/N, 추가 길이 L_add/N)이다 (작업 501i).
- 마찰·국부 저항·높이 선택지만 바꾸면 분할 i가 `FluidsPipeSegmentTL`이다 (작업 501j).
- 열전달 방식, 유연한 벽, 환형 단면은 `FluidsPipeSectionTL`, 압축성 없음은 `FluidsPipeIncompressibleTL`이다 (작업 501k).
층류 마찰 상수와 층류 Nu는 단면 모양의 Simscape 표다 (`fluids_pipe_tl_laminar_values`).
거칠기는 `roughness_m`을 주면 그 값, 아니면 `roughness_spec`의 값이다 (`fluids_pipe_roughness`, 기본 1.52e-6 m).
시작 압력과 온도는 스칼라 또는 분할마다 하나인 벡터다.
Simscape와 다른 점: Simscape는 몇 조합에서 준 값을 무시한다 (Haaland 마찰 + Gnielinski가 아닌 열전달이면 거칠기
15e-6 m, 공칭·표 마찰 + Gnielinski이면 Gnielinski 거칠기 1.52e-6 m, 공칭 마찰이면 열전달의 Re_lam, Re_tur는 2000,
4000). Nuri는 준 값을 쓴다. 공칭 열전달의 유량은 `heat_nominal_mass_flow_kg_s`로 따로 준다 (Simscape는 늘 [0.1, 1]).
아직 없는 선택지: EL·G 신호 입력, 응력 검사, 섞인 공기.
검사: N ≥ 1 정수, 단면 치수 > 0, 나머지는 `PipeTL`, `FluidsPipeSegmentTL`, 부품 생성 함수의 검사.
"""
struct FluidsPipeTL
    segments::Int
    segment::Component
    sections::Vector{Component}
end

function FluidsPipeTL(; segments=1, length_m=5, geometry=:circular, diameter_m=0.1, inner_diameter_m=0.05,
        outer_diameter_m=0.1, width_m=0.1, height_m=0.1, major_axis_m=0.1, minor_axis_m=0.05, side_length_m=0.1,
        vertex_angle_deg=30, area_m2=0.01, hydraulic_diameter_m=0.1128, added_length_m=1, roughness_spec=:commercial,
        roughness_m=nothing, laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        elevation_gain_m=0, gravity_m_s2=9.81, friction=:haaland, local_resistance=:equivalent_length,
        loss_coefficient=0.1, nominal_mass_flow_kg_s=[0.1, 1], nominal_pressure_drop_Pa=[1e3, 1e4],
        reversal_mass_flow_kg_s=1e-6,
        reynolds_table=[400, 1000, 1500, 3000, 4000, 6000, 10000, 20000, 40000, 60000, 100000, 1e8],
        friction_factor_table=[0.264, 0.112, 0.071, 0.0417, 0.0387, 0.0268, 0.025, 0.0232, 0.0226, 0.022, 0.0214, 0.0214],
        heat_transfer=:gnielinski, dittus_boelter_coefficient=0.023, dittus_boelter_reynolds_power=0.8,
        dittus_boelter_prandtl_power=0.4, colburn_reynolds_table=[100, 150, 1000],
        colburn_factor_table=[0.019, 0.013, 0.002], nusselt_reynolds_table=[100, 150, 1000],
        nusselt_prandtl_table=[1, 10], nusselt_table=[3.72 4.21; 3.75 4.44; 4.21 7.15],
        heat_nominal_mass_flow_kg_s=[0.1, 1], heat_nominal_inlet_temperature_K=[293.15, 293.15],
        heat_nominal_outlet_temperature_K=[300, 300], heat_nominal_wall_temperature_K=[303.15, 303.15],
        wall=:rigid, area_gain_m2_Pa=1e-12, gauge_pressure_table_Pa=[1e5, 1e6], area_gain_table_m2=[1e-5, 1.1e-5],
        diameter_gain_m_Pa=1e-12, wall_thickness_m=0.05, youngs_modulus_Pa=69e9, poisson_ratio=0.33,
        stress_table_Pa=[276e6, 310e6], strain_table=[0.004, 0.02], wall_time_constant_s=0.01,
        thermal_expansion=false, wall_expansion_1_K=24e-6, wall_reference_temperature_K=293.15,
        dynamic_compressibility=true, fluid_inertia=false, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        initial_mass_flow_kg_s=0, nominal_pressure_Pa=101325, nominal_temperature_K=293.15)
    valid_segments = segments isa Integer && segments >= 1
    if !valid_segments
        throw(ArgumentError("segments must be a positive integer"))
    end
    geometry = liquid_choice(geometry, :geometry, FLUIDS_PIPE_GEOMETRIES)
    length_m = positive_liquid_parameter(length_m, :length_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    heat_transfer = liquid_choice(heat_transfer, :heat_transfer, FLUIDS_PIPE_TL_HEAT_SPECS)
    wall = liquid_choice(wall, :wall, FLUIDS_PIPE_WALLS)
    dynamic_compressibility = liquid_flag(dynamic_compressibility, :dynamic_compressibility)
    roughness_m = fluids_pipe_roughness(roughness_spec, roughness_m)
    # 압축성이 없으면 분할 수를 쓰지 않는다 (늘 분할 하나, Simscape와 같다).
    if !dynamic_compressibility
        segments = 1
    end
    # 단면적 S와 수력 직경 D_h.
    area, diameter = fluids_pipe_cross_section(geometry; diameter_m, inner_diameter_m, outer_diameter_m, width_m,
        height_m, major_axis_m, minor_axis_m, side_length_m, vertex_angle_deg, hydraulic_diameter_m, area_m2)
    # 층류 마찰 상수 λ, 층류 Nu, Nu 배수 (환형).
    laminar_factor, laminar_nu, nusselt_factor = fluids_pipe_tl_laminar_values(geometry, shape_factor,
        laminar_nusselt; width_m, height_m, major_axis_m, minor_axis_m, vertex_angle_deg, inner_diameter_m,
        outer_diameter_m)
    initial_pressures = fluids_pipe_tl_initial_vector(initial_pressure_Pa, segments, :initial_pressure_Pa)
    initial_temperatures = fluids_pipe_tl_initial_vector(initial_temperature_K, segments, :initial_temperature_K)
    friction = liquid_choice(friction, :friction, FLUIDS_PIPE_FRICTIONS)
    local_resistance = liquid_choice(local_resistance, :local_resistance, FLUIDS_PIPE_LOCAL_SPECS)
    elevation_gain_m = liquid_parameter(elevation_gain_m, :elevation_gain_m)
    sections = Component[]
    for i in 1:segments
        # 분할 하나: 길이 L/N, 추가 길이 L_add/N.
        pipe = PipeTL(; length_m=length_m / segments, area_m2=area, hydraulic_diameter_m=diameter,
            added_length_m=added_length_m / segments, roughness_m, laminar_reynolds, turbulent_reynolds,
            shape_factor=laminar_factor, laminar_nusselt=laminar_nu, dynamic_compressibility=true,
            fluid_inertia=fluid_inertia && dynamic_compressibility, initial_pressure_Pa=initial_pressures[i],
            initial_temperature_K=initial_temperatures[i], initial_mass_flow_kg_s)
        default_friction = friction === :haaland && local_resistance === :equivalent_length && elevation_gain_m == 0
        default_heat = heat_transfer === :gnielinski && wall === :rigid && nusselt_factor == 1
        if default_friction && default_heat && dynamic_compressibility
            push!(sections, pipe)
            continue
        end
        segment = FluidsPipeSegmentTL(pipe; segments, elevation_gain_m, gravity_m_s2, friction, local_resistance,
            loss_coefficient, nominal_mass_flow_kg_s, nominal_pressure_drop_Pa, reversal_mass_flow_kg_s,
            reynolds_table, friction_factor_table)
        if default_heat && dynamic_compressibility
            push!(sections, segment)
            continue
        end
        section_wall = dynamic_compressibility ? wall : :rigid
        section = fluids_pipe_tl_section(segment; segments, roughness_m, heat_transfer, nusselt_factor,
            dittus_boelter_coefficient, dittus_boelter_reynolds_power, dittus_boelter_prandtl_power,
            colburn_reynolds_table, colburn_factor_table, nusselt_reynolds_table, nusselt_prandtl_table, nusselt_table,
            heat_nominal_mass_flow_kg_s, heat_nominal_inlet_temperature_K, heat_nominal_outlet_temperature_K,
            heat_nominal_wall_temperature_K, wall=section_wall, area_gain_m2_Pa, gauge_pressure_table_Pa,
            area_gain_table_m2, diameter_gain_m_Pa, wall_thickness_m, youngs_modulus_Pa, poisson_ratio,
            stress_table_Pa, strain_table, wall_time_constant_s, thermal_expansion, wall_expansion_1_K,
            wall_reference_temperature_K)
        if dynamic_compressibility
            push!(sections, section)
            continue
        end
        nominal_pressure_Pa = positive_liquid_parameter(nominal_pressure_Pa, :nominal_pressure_Pa)
        nominal_temperature_K = positive_liquid_parameter(nominal_temperature_K, :nominal_temperature_K)
        push!(sections, FluidsPipeIncompressibleTL(section, nominal_pressure_Pa, nominal_temperature_K))
    end
    return FluidsPipeTL(Int(segments), sections[1], sections)
end

# 스칼라 또는 분할마다 하나인 시작값 벡터
function fluids_pipe_tl_initial_vector(value, segments, name)
    values = Float64.(collect(value))
    if length(values) == 1
        return fill(values[1], segments)
    end
    if length(values) != segments
        throw(ArgumentError("$name must be a scalar or have one value per segment"))
    end
    return values
end

# ---------------------------------------------------------------------------
# 선택지가 있는 분할 (작업 501j)
# ---------------------------------------------------------------------------

"""
    FluidsPipeSegmentTL(pipe::PipeTL; segments=1, elevation_gain_m=0, gravity_m_s2=9.81, friction=:haaland,
        local_resistance=:equivalent_length, loss_coefficient=0.1, nominal_mass_flow_kg_s=[0.1, 1],
        nominal_pressure_drop_Pa=[1e3, 1e4], reversal_mass_flow_kg_s=1e-6, reynolds_table=[…],
        friction_factor_table=[…])

Fluids Pipe (TL)의 분할 하나다. 질량·에너지 식, 포트 대류, 벽 열전달 (Gnielinski), 관성은 `PipeTL` (pipe, 길이 L/N)과
같고 운동량 식과 에너지 식의 높이 항이 다르다. 반 분할의 높이 δz = Δz/(2N), 손실 δ(ṁ, ρ_I, μ_I)로
- p_A − p_I = δ(ṁ_A) + ρ_I g δz, p_B − p_I = δ(ṁ_B) − ρ_I g δz (관성이 있으면 (L/(2N S)) dṁ/dt가 더해진다),
- 에너지: dE/dt = Φ_A + Φ_B + Q_H − ṁ_avg g (2 δz), ṁ_avg = (ṁ_A − ṁ_B)/2다.
반 분할 손실 δ (Re = |ṁ| D_h/(S μ), 층류 μ λ L_h ṁ/(2 ρ D_h² S), 난류 (f L_h/D_h + C_h) ṁ|ṁ|/(2ρS²),
Re_lam ~ Re_tur는 3차 이음, `FluidsPipeIL`과 같은 규칙):
- Haaland, 등가 길이: L_h = (L + L_add)/(2N), C_h = 0. 손실 계수: L_h = L/(2N), C_h = C_loss/(2N).
- 표: 난류 f는 표 f(Re)의 선형 보간 (끝값 연장), 국부 저항 없음 (L_h = L/(2N), C_h = 0).
- 공칭: δ = K_p/(2N) ṁ √(ṁ² + ṁ_th²), K_p = Σ Δp_N ṁ_N²/Σ ṁ_N⁴ (최소 제곱).
검사: g ≥ 0, L_add, C_loss ≥ 0, 공칭 벡터는 양수이고 길이가 같다, 표는 Re 증가이고 f > 0이다.
"""
struct FluidsPipeSegmentTL <: Component
    pipe::PipeTL
    friction::Symbol
    half_length_m::Float64
    half_loss_coefficient::Float64
    half_nominal_coefficient::Float64
    reversal_mass_flow_kg_s::Float64
    reynolds_table::Vector{Float64}
    friction_factor_table::Vector{Float64}
    half_elevation_m::Float64
    gravity_m_s2::Float64
end

function FluidsPipeSegmentTL(pipe::PipeTL; segments=1, elevation_gain_m=0, gravity_m_s2=9.81, friction=:haaland,
        local_resistance=:equivalent_length, loss_coefficient=0.1, nominal_mass_flow_kg_s=[0.1, 1],
        nominal_pressure_drop_Pa=[1e3, 1e4], reversal_mass_flow_kg_s=1e-6,
        reynolds_table=[400, 1000, 1500, 3000, 4000, 6000, 10000, 20000, 40000, 60000, 100000, 1e8],
        friction_factor_table=[0.264, 0.112, 0.071, 0.0417, 0.0387, 0.0268, 0.025, 0.0232, 0.0226, 0.022, 0.0214, 0.0214])
    friction = liquid_choice(friction, :friction, FLUIDS_PIPE_FRICTIONS)
    local_resistance = liquid_choice(local_resistance, :local_resistance, FLUIDS_PIPE_LOCAL_SPECS)
    gravity_m_s2 = liquid_parameter(gravity_m_s2, :gravity_m_s2)
    if gravity_m_s2 < 0
        throw(ArgumentError("gravity_m_s2 must be nonnegative"))
    end
    loss_coefficient = liquid_parameter(loss_coefficient, :loss_coefficient)
    if loss_coefficient < 0
        throw(ArgumentError("loss_coefficient must be nonnegative"))
    end
    # 반 분할 길이 L_h와 손실 계수 C_h. 표 마찰 방식은 국부 저항을 쓰지 않는다.
    segment_length_m = pipe.length_m
    if friction === :tabulated
        half_length_m = segment_length_m / 2
        half_loss_coefficient = 0.0
    elseif local_resistance === :equivalent_length
        half_length_m = (segment_length_m + pipe.added_length_m) / 2
        half_loss_coefficient = 0.0
    else
        half_length_m = segment_length_m / 2
        half_loss_coefficient = loss_coefficient / (2 * segments)
    end
    flows = Float64.(collect(nominal_mass_flow_kg_s))
    drops = Float64.(collect(nominal_pressure_drop_Pa))
    valid_nominal = length(flows) >= 1 && length(flows) == length(drops) && all(>(0), flows) && all(>(0), drops)
    if !valid_nominal
        throw(ArgumentError("nominal_mass_flow_kg_s and nominal_pressure_drop_Pa must be positive vectors of equal length"))
    end
    nominal_coefficient = sum(drops .* flows .^ 2) / sum(flows .^ 4)
    reversal_mass_flow_kg_s = positive_liquid_parameter(reversal_mass_flow_kg_s, :reversal_mass_flow_kg_s)
    reynolds_table = Float64.(collect(reynolds_table))
    friction_factor_table = Float64.(collect(friction_factor_table))
    valid_table = length(reynolds_table) >= 2 && length(reynolds_table) == length(friction_factor_table) &&
        all(>(0), diff(reynolds_table)) && all(>(0), friction_factor_table)
    if !valid_table
        throw(ArgumentError("reynolds_table must increase and match friction_factor_table (positive)"))
    end
    elevation_gain_m = liquid_parameter(elevation_gain_m, :elevation_gain_m)
    half_elevation_m = elevation_gain_m / (2 * segments)
    return FluidsPipeSegmentTL(pipe, friction, half_length_m, half_loss_coefficient,
        nominal_coefficient / (2 * segments), reversal_mass_flow_kg_s, reynolds_table, friction_factor_table,
        half_elevation_m, gravity_m_s2)
end

function with_domain_parameters(component::FluidsPipeSegmentTL, port_parameters)
    pipe = with_domain_parameters(component.pipe, port_parameters)
    return FluidsPipeSegmentTL(pipe, component.friction, component.half_length_m, component.half_loss_coefficient,
        component.half_nominal_coefficient, component.reversal_mass_flow_kg_s, component.reynolds_table,
        component.friction_factor_table, component.half_elevation_m, component.gravity_m_s2)
end

port_domains(component::FluidsPipeSegmentTL) = port_domains(component.pipe)
port_node_suffixes(component::FluidsPipeSegmentTL) = port_node_suffixes(component.pipe)
component_states(component::FluidsPipeSegmentTL) = component_states(component.pipe)
component_internals(component::FluidsPipeSegmentTL) = component_internals(component.pipe)
has_state_dependent_coefficients(::FluidsPipeSegmentTL) = true
is_linear(::FluidsPipeSegmentTL) = false
initial_states(component::FluidsPipeSegmentTL) = initial_states(component.pipe)
initial_internals(component::FluidsPipeSegmentTL) = initial_internals(component.pipe)
# 표 마찰과 전이 혼합은 Δp(ṁ)의 기울기가 꺾여, 큰 Newton 걸음이 꺾인 점 사이를 오갈 수 있다.
# 포트 유량의 새 |ṁ|을 max(2|ṁ|, ṁ_c)로 자른다. ṁ_c = Re_tur S μ/D_h는 난류 임계 유량이다.
function limit_newton_step!(component::FluidsPipeSegmentTL, view, p, step)
    pipe = component.pipe
    limit_newton_step!(pipe, view, p, step)
    if pipe.fluid_inertia
        return nothing
    end
    viscosity_Pa_s = tl_dynamic_viscosity(pipe.fluid, state(p, view, 2), state(p, view, 1)).value
    critical_flow = pipe.turbulent_reynolds * pipe.area_m2 * viscosity_Pa_s / pipe.hydraulic_diameter_m
    for k in 1:2
        index = pipe_port_columns(pipe, view, k).flow
        old_flow = p.z[index]
        largest_flow = max(2 * abs(old_flow), critical_flow)
        new_flow = clamp(old_flow - step[index], -largest_flow, largest_flow)
        step[index] = old_flow - new_flow
    end
    return nothing
end

"""
    fluids_tl_half_loss(segment, mass_flow, density, viscosity)

반 분할의 마찰 손실 δ(ṁ) [Pa]다 (`FluidsPipeSegmentTL` 설명의 식). μ는 동점성이 아니라 점성 계수 [Pa·s]다.
mass_flow는 실수 또는 이중수다.
"""
@inline function fluids_tl_half_loss(segment::FluidsPipeSegmentTL, mass_flow, density, viscosity)
    if segment.friction === :nominal
        return segment.half_nominal_coefficient * mass_flow * sqrt(mass_flow^2 + segment.reversal_mass_flow_kg_s^2)
    end
    pipe = segment.pipe
    diameter = pipe.hydraulic_diameter_m
    area = pipe.area_m2
    laminar = viscosity * pipe.shape_factor * segment.half_length_m / (2 * density * diameter^2 * area) * mass_flow
    reynolds = abs(mass_flow) * diameter / (area * viscosity)
    if reynolds <= pipe.laminar_reynolds
        return laminar
    end
    if segment.friction === :haaland
        friction_factor = 1 / (-1.8 * log(6.9 / reynolds + pipe.roughness_term) / log(10.0))^2
    else
        friction_factor = fluids_tl_table_friction(segment, reynolds)
    end
    turbulent = (friction_factor * segment.half_length_m / diameter + segment.half_loss_coefficient) *
        mass_flow * abs(mass_flow) / (2 * density * area^2)
    if reynolds >= pipe.turbulent_reynolds
        return turbulent
    end
    u = (reynolds - pipe.laminar_reynolds) / (pipe.turbulent_reynolds - pipe.laminar_reynolds)
    weight = 3 * u^2 - 2 * u^3
    return (1 - weight) * laminar + weight * turbulent
end

# 표 마찰 계수 f(Re): 선형 보간, 끝값 연장. Re는 실수 또는 이중수다.
@inline function fluids_tl_table_friction(segment::FluidsPipeSegmentTL, reynolds)
    table = segment.reynolds_table
    values = segment.friction_factor_table
    if reynolds <= table[1]
        return zero(reynolds) + values[1]
    elseif reynolds >= table[end]
        return zero(reynolds) + values[end]
    end
    k = 1
    while reynolds >= table[k + 1]
        k += 1
    end
    return values[k] + (values[k + 1] - values[k]) * (reynolds - table[k]) / (table[k + 1] - table[k])
end

# 포트 k (1 = A, 2 = B)의 운동량 손실 δ(ṁ) ± ρ g δz와 ∂/∂ṁ.
@inline function fluids_tl_port_loss(segment::FluidsPipeSegmentTL, k, mass_flow_kg_s, density, viscosity)
    flow = seed_duals((Float64(mass_flow_kg_s),))[1]
    loss = fluids_tl_half_loss(segment, flow, density, viscosity)
    elevation_sign = k == 1 ? 1.0 : -1.0
    head_Pa = elevation_sign * density * segment.gravity_m_s2 * segment.half_elevation_m
    return dual_value(loss) + head_Pa, loss.partials[1]
end

@inline function evaluate!(residual, jacobian, component::FluidsPipeSegmentTL, view, point, mode)
    pipe = component.pipe
    fluid = pipe.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
    viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    inner_energy_J_kg = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    conductance = port_conductance(fluid, pipe.area_m2, pipe.length_m / 2)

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
            loss_Pa, loss_slope = fluids_tl_port_loss(component, k, mass_flow_kg_s, density_kg_m3, viscosity_Pa_s)
            residual[columns.flow] += across(point, view, mass_port) - pressure_Pa - loss_Pa
            add_jacobian!(jacobian, columns.flow, port_node(view, mass_port), 1.0)
            add_jacobian!(jacobian, columns.flow, columns.flow, -loss_slope)
        end

        convection = ConvectionColumns(columns.flow, columns.energy, columns.temperature, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0,
            mass_flow_kg_s, energy_flow_W, point.z[columns.temperature], inner_energy_J_kg, columns.energy,
            columns.temperature, mass_port, energy_port)
    end

    # 열 포트: Q_H − (Q_conv + Q_cond) = 0 (`PipeTL`과 같다).
    heat_port = 5
    heat_column = view.internals[end]
    heat_W = point.z[heat_column]
    add_flow!(residual, view, heat_port, heat_W)
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    flow_a_kg_s = pipe_port_flow(pipe, view, point, 1)
    flow_b_kg_s = pipe_port_flow(pipe, view, point, 2)
    wall_heat_W, flow_a_slope, flow_b_slope, temperature_a_slope, temperature_b_slope, wall_slope = pipe_heat_flow(
        pipe, flow_a_kg_s, flow_b_kg_s, across(point, view, 2), across(point, view, 4),
        across(point, view, heat_port), pressure_Pa, temperature_K)
    residual[heat_column] += heat_W - wall_heat_W
    add_jacobian!(jacobian, heat_column, heat_column, 1.0)
    add_jacobian!(jacobian, heat_column, pipe_port_columns(pipe, view, 1).flow, -flow_a_slope)
    add_jacobian!(jacobian, heat_column, pipe_port_columns(pipe, view, 2).flow, -flow_b_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -temperature_a_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, 4), -temperature_b_slope)
    add_jacobian!(jacobian, heat_column, port_node(view, heat_port), -wall_slope)
    return nothing
end

@inline function state_derivatives!(dx, component::FluidsPipeSegmentTL, view, point, mode)
    pipe = component.pipe
    fluid = pipe.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    flow_a_kg_s = pipe_port_flow(pipe, view, point, 1)
    flow_b_kg_s = pipe_port_flow(pipe, view, point, 2)
    energy_inflow_W = point.z[pipe_port_columns(pipe, view, 1).energy] +
        point.z[pipe_port_columns(pipe, view, 2).energy] + point.z[view.internals[end]]
    volume_m3 = pipe.area_m2 * pipe.length_m
    # 높이 항: −ṁ_avg g Δz_분할.
    average_flow_kg_s = (flow_a_kg_s - flow_b_kg_s) / 2
    energy_inflow_W -= average_flow_kg_s * component.gravity_m_s2 * 2 * component.half_elevation_m

    if pipe.fluid_inertia
        density_kg_m3 = tl_density(fluid, temperature_K, pressure_Pa).value
        viscosity_Pa_s = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
        loss_a_Pa, _ = fluids_tl_port_loss(component, 1, flow_a_kg_s, density_kg_m3, viscosity_Pa_s)
        loss_b_Pa, _ = fluids_tl_port_loss(component, 2, flow_b_kg_s, density_kg_m3, viscosity_Pa_s)
        # 관성 압력 I = p_port − p_I − δ ∓ ρ g δz = (L/(2S)) dṁ/dt.
        inertia_a_Pa = across(point, view, 1) - pressure_Pa - loss_a_Pa
        inertia_b_Pa = across(point, view, 3) - pressure_Pa - loss_b_Pa
        inertance = pipe.length_m / (2 * pipe.area_m2)
        dx[view.states[3]] = inertia_a_Pa / inertance
        dx[view.states[4]] = inertia_b_Pa / inertance
        # 운동 에너지 변화율 Ė_k = (ṁ_A I_A + ṁ_B I_B)/ρ − E_k (ṁ_A + ṁ_B)/(ρ V).
        kinetic_energy_J = (flow_a_kg_s^2 + flow_b_kg_s^2) * pipe.length_m / (4 * pipe.area_m2 * density_kg_m3)
        kinetic_rate_W = (flow_a_kg_s * inertia_a_Pa + flow_b_kg_s * inertia_b_Pa) / density_kg_m3 -
            kinetic_energy_J * (flow_a_kg_s + flow_b_kg_s) / (density_kg_m3 * volume_m3)
        energy_inflow_W -= kinetic_rate_W
    end

    pressure_rate, temperature_rate = chamber_rates(fluid, volume_m3, pressure_Pa, temperature_K,
        flow_a_kg_s + flow_b_kg_s, energy_inflow_W)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end

"""
    add_component!(network::PhysicalNetwork, name, pipe::FluidsPipeTL, a, b, h)

관을 분할 `name/1 … name/N` (각각 `PipeTL`)으로 펼쳐 더한다. 분할 i는 열액체 마디 (s_{i−1}, s_i)와 열 마디 h에 잇는다.
s_0 = a, s_N = b이고 안쪽 마디는 `name/s1 … name/s(N−1)`이다. 더한 분할 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, pipe::FluidsPipeTL, a::AbstractString,
        b::AbstractString, h::AbstractString)
    indices = Int[]
    for i in 1:pipe.segments
        left = i == 1 ? String(a) : "$name/s$(i - 1)"
        right = i == pipe.segments ? String(b) : "$name/s$i"
        push!(indices, add_component!(network, "$name/$i", pipe.sections[i], left, right, h))
    end
    return indices
end
