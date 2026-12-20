# 501f 구형 유압 관의 압축성, 벽 탄성 및 분할 관의 관성. 포트 순서는 A, B다.
struct HydraulicLine{Kind} <: Component
    tube::HydraulicResistiveTube
    length_m::Float64
    segments::Int
    initial_pressure_Pa::Vector{Float64}
    initial_flow_rate_m3_s::Float64
    compliant::Bool
    pressure_diameter_coefficient_m_Pa::Float64
    time_constant_s::Float64
    specific_heat_ratio::Float64
    height_a_m::Float64
    height_b_m::Float64
    gravity_m_s2::Float64
end

"""
    HydraulicPipeline(; diameter_m=0.01, length_m=5, added_length_m=1, initial_pressure_Pa=0, ...)

두 저항관 사이에 압력 [Pa] 상태가 하나 있는 유압 관이다. 벽이 탄성이면
초기 직경 증가량 [m]은 초기 압력에 대응하는 평형값이다. 유체 관성은 제외한다.
"""
const HydraulicPipeline = HydraulicLine{:pipe}

"""
    HydraulicPipeLP(; height_a_m=0, height_b_m=0, gravity_m_s2=9.80665, ...)

양쪽 고도 [m]의 평균에 압축성 체적실을 둔다. 탄성 벽의 초기 직경 증가량은 0 m다.
"""
const HydraulicPipeLP = HydraulicLine{:low}

"""
    VariableElevationHydraulicPipeLP(; gravity_m_s2=9.80665, ...)

매 시각 입력 z_A, z_B [m]로 수두를 계산하는 압축성 저압 관이다.
"""
const VariableElevationHydraulicPipeLP = HydraulicLine{:variable}

"""
    SegmentedPipeline(; segments=1, initial_pressure_Pa=0, initial_flow_rate_m3_s=0, ...)

N개 압축성 체적실과 N+1개 관성·저항 가지를 직렬로 잇는다.
초기 압력 [Pa]은 스칼라 또는 N개 값이고, 초기 유량 [m³/s]은 A에서 B 방향이 양수다.
"""
const SegmentedPipeline = HydraulicLine{:segmented}

"""
    SegmentedPipeLP(; segments=1, height_a_m=0, height_b_m=0, ...)

분할 관의 N+1개 관성·저항 가지에 두 포트의 고도 차 [m]를 균등하게 나눈다.
"""
const SegmentedPipeLP = HydraulicLine{:low_segmented}

has_pipe_inertia_h(::HydraulicLine{Kind}) where {Kind} = Kind in (:segmented, :low_segmented)

function HydraulicLine{Kind}(; cross_section=:circular, diameter_m=0.01, area_m2=1e-4,
        hydraulic_diameter_m=0.0112, shape_factor=64, length_m=5, added_length_m=1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, segments=1, initial_pressure_Pa=0,
        initial_flow_rate_m3_s=0, wall_type=:rigid, pressure_diameter_coefficient_m_Pa=nothing,
        time_constant_s=nothing, specific_heat_ratio=1.4, height_a_m=0, height_b_m=0, gravity_m_s2=9.80665) where {Kind}
    inertia = Kind in (:segmented, :low_segmented)
    if !isa(segments, Integer) || isa(segments, Bool) || segments < 1 || (!inertia && segments != 1)
        throw(ArgumentError("segments must be a positive integer and 1 for a single chamber"))
    end
    n = Int(segments)
    if inertia && cross_section !== :circular
        throw(ArgumentError("segmented pipelines require a circular cross section"))
    end
    wall = liquid_choice(wall_type, :wall_type, (:rigid, :compliant))
    if wall === :compliant && cross_section !== :circular
        throw(ArgumentError("wall expansion requires a circular cross section"))
    end
    pipe_length = positive_liquid_parameter(length_m, :length_m)
    extra = nonnegative_valve_parameter(added_length_m, :added_length_m)
    tube = HydraulicResistiveTube(; cross_section, diameter_m, area_m2, hydraulic_diameter_m, shape_factor,
        length_m=pipe_length / (n + 1), added_length_m=extra / (n + 1), roughness_m,
        laminar_reynolds, turbulent_reynolds)
    p = initial_pressure_Pa isa Real ? fill(liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa), n) :
        tank_vector(initial_pressure_Pa, :initial_pressure_Pa)
    if length(p) != n || minimum(p) <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        throw(ArgumentError("provide one positive absolute initial pressure per segment"))
    end
    q = liquid_parameter(initial_flow_rate_m3_s, :initial_flow_rate_m3_s)
    if !inertia && !iszero(q)
        throw(ArgumentError("initial flow rate requires a segmented pipeline"))
    end
    coefficient = isnothing(pressure_diameter_coefficient_m_Pa) ? (inertia ? 2e-10 : 2e-12) :
        positive_liquid_parameter(pressure_diameter_coefficient_m_Pa, :pressure_diameter_coefficient_m_Pa)
    tau = isnothing(time_constant_s) ? (inertia ? 0.008 : 0.01) : positive_liquid_parameter(time_constant_s, :time_constant_s)
    ratio = specific_heat_ratio_parameter(specific_heat_ratio, Inf)
    za = liquid_parameter(height_a_m, :height_a_m)
    zb = liquid_parameter(height_b_m, :height_b_m)
    if Kind ∉ (:low, :low_segmented) && (!iszero(za) || !iszero(zb))
        throw(ArgumentError("fixed elevations require HydraulicPipeLP or SegmentedPipeLP"))
    end
    g = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    return HydraulicLine{Kind}(tube, pipe_length, n, p, q, wall === :compliant, coefficient, tau, ratio, za, zb, g)
end

port_domains(::HydraulicLine) = (Hydraulic, Hydraulic)
component_inputs(::VariableElevationHydraulicPipeLP) = 2
is_linear(::HydraulicLine) = false

function with_domain_parameters(c::HydraulicLine, ports)
    return typeof(c)(with_domain_parameters(c.tube, ports), c.length_m, c.segments, c.initial_pressure_Pa,
        c.initial_flow_rate_m3_s, c.compliant, c.pressure_diameter_coefficient_m_Pa, c.time_constant_s,
        c.specific_heat_ratio, c.height_a_m, c.height_b_m, c.gravity_m_s2)
end

# 상태 순서는 압력 N개, 탄성 벽이면 직경 증가량 N개, 관성이 있으면 유량 N+1개다.
pipe_flow_offset_h(c) = c.compliant ? 2 * c.segments : c.segments
component_states(c::HydraulicLine) = pipe_flow_offset_h(c) + (has_pipe_inertia_h(c) ? c.segments + 1 : 0)

function initial_states(c::HydraulicLine)
    initial = copy(c.initial_pressure_Pa)
    if c.compliant
        for p in c.initial_pressure_Pa
            increase = c isa HydraulicPipeline ? p * c.pressure_diameter_coefficient_m_Pa : 0.0
            if increase <= -c.tube.hydraulic_diameter_m
                throw(ArgumentError("initial pipe diameter must be positive"))
            end
            push!(initial, increase)
        end
    end
    if has_pipe_inertia_h(c)
        append!(initial, fill(c.initial_flow_rate_m3_s, c.segments + 1))
    end
    return initial
end

@inline function pipe_branch_head_h(c, view, point)
    difference = c isa VariableElevationHydraulicPipeLP ?
        input(point, view, 1) - input(point, view, 2) : c.height_a_m - c.height_b_m
    return c.tube.fluid.density_kg_m3 * c.gravity_m_s2 * difference / (c.segments + 1)
end

@inline function pipe_boundary_flows_h(c, view, point)
    head = pipe_branch_head_h(c, view, point)
    middle = state(point, view, 1)
    qa, da = hydraulic_pipe_flow(c.tube, across(point, view, 1) - middle + head)
    qb, db = hydraulic_pipe_flow(c.tube, across(point, view, 2) - middle - head)
    return qa, qb, da, db
end

@inline function evaluate!(residual, jacobian, c::HydraulicLine, view, point, mode)
    if has_pipe_inertia_h(c)
        offset = pipe_flow_offset_h(c)
        add_flow!(residual, view, 1, state(point, view, offset + 1))
        add_flow!(residual, view, 2, -state(point, view, offset + c.segments + 1))
    else
        qa, qb, da, db = pipe_boundary_flows_h(c, view, point)
        add_flow!(residual, view, 1, qa)
        add_flow!(residual, view, 2, qb)
        for (i, slope) in enumerate((da, db))
            node = port_node(view, i)
            add_jacobian!(jacobian, node, node, slope)
        end
    end
    return nothing
end

@inline function pipe_chamber_rate_h!(dx, c, view, point, i, inflow)
    p = state(point, view, i)
    bulk = hydraulic_bulk_modulus(c.tube.fluid, p, c.specific_heat_ratio)
    length = c.length_m / c.segments
    volume = c.tube.area_m2 * length
    if c.compliant
        increase = state(point, view, c.segments + i)
        diameter = c.tube.hydraulic_diameter_m + increase
        if diameter <= 0
            throw(DomainError(diameter, "expanded pipe diameter must be positive"))
        end
        rate = (c.pressure_diameter_coefficient_m_Pa * p - increase) / c.time_constant_s
        dx[view.states[c.segments + i]] = rate
        volume = π * diameter^2 / 4 * length
        inflow -= π * diameter / 2 * length * (1 + p / bulk) * rate
    end
    dx[view.states[i]] = inflow * bulk / volume
    return nothing
end

@inline function state_derivatives!(dx, c::HydraulicLine, view, point, mode)
    if !has_pipe_inertia_h(c)
        qa, qb, _, _ = pipe_boundary_flows_h(c, view, point)
        return pipe_chamber_rate_h!(dx, c, view, point, 1, qa + qb)
    end
    n = c.segments
    offset = pipe_flow_offset_h(c)
    head = pipe_branch_head_h(c, view, point)
    inverse_inertia = c.tube.area_m2 * (n + 1) / (c.tube.fluid.density_kg_m3 * c.length_m)
    previous = across(point, view, 1)
    for i in 1:(n + 1)
        following = i <= n ? state(point, view, i) : across(point, view, 2)
        flow = state(point, view, offset + i)
        loss, _ = hydraulic_pipe_pressure(c.tube, flow)
        dx[view.states[offset + i]] = (previous - following + head - loss) * inverse_inertia
        if i <= n
            inflow = flow - state(point, view, offset + i + 1)
            pipe_chamber_rate_h!(dx, c, view, point, i, inflow)
        end
        previous = following
    end
    return nothing
end

function component_outputs!(outputs, c::HydraulicLine, view, point, mode)
    for i in 1:c.segments
        p = state(point, view, i)
        if !isfinite(p) || p <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
            throw(DomainError(p, "pipeline chamber requires positive absolute pressure"))
        end
    end
    return nothing
end

const HYDRAULIC_LINE_KEYS = (cs_type=:cross_section, d_in=:diameter_m, area=:area_m2,
    D_h=:hydraulic_diameter_m, s_factor=:shape_factor, length=:length_m, length_ad=:added_length_m,
    roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_turb=:turbulent_reynolds, wall_type=:wall_type,
    pr_r_coef=:pressure_diameter_coefficient_m_Pa, time_const=:time_constant_s, k_sh=:specific_heat_ratio)
const HYDRAULIC_HEIGHT_KEYS = (elevation_A=:height_a_m, elevation_B=:height_b_m, g=:gravity_m_s2)
register_network_component!("hydraulic_pipeline", HydraulicPipeline,
    (; HYDRAULIC_LINE_KEYS..., initial_pressure=:initial_pressure_Pa); symbol_keywords=(:cross_section, :wall_type))
register_network_component!("hydraulic_pipe_lp", HydraulicPipeLP,
    (; HYDRAULIC_LINE_KEYS..., HYDRAULIC_HEIGHT_KEYS..., p0=:initial_pressure_Pa);
    symbol_keywords=(:cross_section, :wall_type))
register_network_component!("variable_elevation_hydraulic_pipe_lp", VariableElevationHydraulicPipeLP,
    (; HYDRAULIC_LINE_KEYS..., g=:gravity_m_s2, p0=:initial_pressure_Pa); symbol_keywords=(:cross_section, :wall_type))
register_network_component!("segmented_pipeline", SegmentedPipeline,
    (; HYDRAULIC_LINE_KEYS..., segm_num=:segments, initial_pressure=:initial_pressure_Pa,
        initial_flow_rate=:initial_flow_rate_m3_s); symbol_keywords=(:cross_section, :wall_type))
register_network_component!("segmented_pipe_lp", SegmentedPipeLP,
    (; HYDRAULIC_LINE_KEYS..., HYDRAULIC_HEIGHT_KEYS..., segm_num=:segments, p0_vec=:initial_pressure_Pa,
        q0=:initial_flow_rate_m3_s); symbol_keywords=(:cross_section, :wall_type))
