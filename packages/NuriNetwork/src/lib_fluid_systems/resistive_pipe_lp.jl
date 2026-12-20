# 낮은 압력에서 관 양 끝의 높이 차와 마찰을 함께 계산한다. 포트 순서는 A, B다.
struct LowPressureResistance{Variable} <: Component
    tube::HydraulicResistiveTube
    height_a_m::Float64
    height_b_m::Float64
    gravity_m_s2::Float64
end

"""
    ResistivePipeLP(; diameter_m=0.01, length_m=5, added_length_m=1, height_a_m=0, height_b_m=0, ...)

고정 높이 저압 저항관이다. p_A − p_B = Δp_f(q) + ρ g (z_B − z_A)로 체적 유량 q [m³/s]를 구한다.
길이, 등가 길이, 거칠기와 두 포트 높이의 단위는 m다. 관성과 압축성은 포함하지 않는다.
"""
const ResistivePipeLP = LowPressureResistance{false}

"""
    VariableElevationResistivePipeLP(; diameter_m=0.01, length_m=5, added_length_m=1, ...)

입력 z_A, z_B [m]로 두 포트 높이를 정하는 저압 저항관이다.
Δp_f = p_A − p_B + ρ g (z_A − z_B). 마찰 손실 [Pa]은 층류식과 Haaland 식을 매끄럽게 잇는다.
"""
const VariableElevationResistivePipeLP = LowPressureResistance{true}

function LowPressureResistance{false}(; height_a_m=0, height_b_m=0, gravity_m_s2=9.80665, kwargs...)
    height_a = liquid_parameter(height_a_m, :height_a_m)
    height_b = liquid_parameter(height_b_m, :height_b_m)
    gravity = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    return ResistivePipeLP(HydraulicResistiveTube(; kwargs...), height_a, height_b, gravity)
end

function LowPressureResistance{true}(; gravity_m_s2=9.80665, kwargs...)
    gravity = positive_liquid_parameter(gravity_m_s2, :gravity_m_s2)
    return VariableElevationResistivePipeLP(HydraulicResistiveTube(; kwargs...), 0.0, 0.0, gravity)
end

port_domains(::LowPressureResistance) = (Hydraulic, Hydraulic)
component_inputs(::VariableElevationResistivePipeLP) = 2
is_linear(::LowPressureResistance) = false

function with_domain_parameters(c::LowPressureResistance, ports)
    return typeof(c)(with_domain_parameters(c.tube, ports), c.height_a_m, c.height_b_m, c.gravity_m_s2)
end

@inline function hydraulic_pipe_pressure(tube, flow)
    density = tube.fluid.density_kg_m3
    loss, slope, _ = pipe_friction_loss(tube, density * flow, density, tube.effective_length_m)
    return loss, density * slope
end

# 층류 한계 이하는 닫힌 식이다. 그 밖에서는 구간을 두 배로 넓혀 상한을 찾고
# Newton 걸음이 구간을 벗어나면 이분법을 쓴다. 덕분에 역류와 무유량에서 같은 식을 쓴다.
@inline function hydraulic_pipe_flow(tube, difference)
    target = abs(difference)
    lower = tube.laminar_reynolds * tube.area_m2 * tube.fluid.kinematic_viscosity_m2_s / tube.hydraulic_diameter_m
    transition, _ = hydraulic_pipe_pressure(tube, lower)
    if target <= transition
        conductance = lower / transition
        return difference * conductance, conductance
    end
    upper = 2 * lower
    for i in 1:64
        loss, _ = hydraulic_pipe_pressure(tube, upper)
        if loss >= target
            break
        end
        lower = upper
        upper *= 2
    end
    flow = upper
    for i in 1:80
        loss, slope = hydraulic_pipe_pressure(tube, flow)
        error = loss - target
        if abs(error) <= 32 * eps(target)
            return copysign(flow, difference), inv(slope)
        end
        if error > 0
            upper = flow
        else
            lower = flow
        end
        trial = flow - error / slope
        if trial <= lower || trial >= upper || !isfinite(trial)
            trial = (lower + upper) / 2
        end
        flow = trial
    end
    throw(ErrorException("Low-pressure pipe friction solve did not converge"))
end

@inline function evaluate!(residual, jacobian, c::LowPressureResistance, view, point, mode)
    if c isa VariableElevationResistivePipeLP
        gain = input(point, view, 2) - input(point, view, 1)
    else
        gain = c.height_b_m - c.height_a_m
    end
    friction = across_difference(point, view) - c.tube.fluid.density_kg_m3 * c.gravity_m_s2 * gain
    flow, slope = hydraulic_pipe_flow(c.tube, friction)
    return evaluate_liquid_flow!(residual, jacobian, view, flow, slope, -slope)
end

const LOW_PRESSURE_PIPE_KEYS = (cs_type=:cross_section, d_in=:diameter_m, area=:area_m2,
    D_h=:hydraulic_diameter_m, s_factor=:shape_factor, length=:length_m, length_ad=:added_length_m,
    roughness=:roughness_m, Re_lam=:laminar_reynolds, Re_turb=:turbulent_reynolds, g=:gravity_m_s2)

register_network_component!("resistive_pipe_lp", ResistivePipeLP,
    (; LOW_PRESSURE_PIPE_KEYS..., elevation_A=:height_a_m, elevation_B=:height_b_m);
    symbol_keywords=(:cross_section,))
register_network_component!("variable_elevation_resistive_pipe_lp", VariableElevationResistivePipeLP,
    LOW_PRESSURE_PIPE_KEYS; symbol_keywords=(:cross_section,))
