# 밸브 작동기와 밸브 힘: Spool Orifice Flow Force (IL), Proportional Valve Actuator.

"""
    SpoolOrificeFlowForceIL(; geometry=:round_holes, hole_diameter_m=5e-3, hole_count=6, slot_width_m=0.01,
        maximum_opening_m=1, radial_clearance_m=1e-5, closed_position_m=0, opening_orientation=:positive,
        leakage_area_m2=1e-10, smoothing_factor=0.01)

스풀 오리피스의 축 방향 유동력. 포트 A, B 사이에서 p_A = p_B를 유지하며 흐르는 질량 유량 ṁ (내부 미지수)를 재고,
입력 u [m] (스풀 위치)에서 힘 F [N]을 출력한다.

    F = −ṁ²/(ρ(p_A) S) cos α ε
    α = 0.3663 + 0.8373 (1 − exp(−h/(1.848 c)))

S는 Spool Orifice (IL)와 같은 면적 (`spool_orifice_area`), h는 ε (u − u_closed)를 [0, h_max]로 매끈하게 자른 열림,
c는 반지름 틈새, ε = ±1은 열림 방향이다. 양의 힘은 오리피스를 닫는 쪽이다.
"""
struct SpoolOrificeFlowForceIL <: Component
    orifice::SpoolOrificeIL
    radial_clearance_m::Float64
    fluid::IsothermalLiquidFluid
end

function SpoolOrificeFlowForceIL(; geometry=:round_holes, hole_diameter_m=5e-3, hole_count=6, slot_width_m=0.01,
        maximum_opening_m=1, radial_clearance_m=1e-5, closed_position_m=0, opening_orientation=:positive,
        leakage_area_m2=1e-10, smoothing_factor=0.01)
    orifice = SpoolOrificeIL(; geometry, hole_diameter_m, hole_count, slot_width_m, maximum_opening_m,
        closed_position_m, opening_orientation, leakage_area_m2, smoothing_factor)
    radial_clearance_m = positive_valve_parameter(radial_clearance_m, :radial_clearance_m)
    return SpoolOrificeFlowForceIL(orifice, radial_clearance_m, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::SpoolOrificeFlowForceIL, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::SpoolOrificeFlowForceIL) = (IsothermalLiquid, IsothermalLiquid)
component_internals(::SpoolOrificeFlowForceIL) = 1
component_inputs(::SpoolOrificeFlowForceIL) = 1
component_outputs(::SpoolOrificeFlowForceIL) = 1

@inline function evaluate!(residual, jacobian, ::SpoolOrificeFlowForceIL, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

"""
    spool_jet_angle(opening_m, radial_clearance_m)

von Mises 근사의 분류 각 α [rad]이다: α = 0.3663 + 0.8373 (1 − exp(−h/(1.848 c))).
"""
function spool_jet_angle(opening_m, radial_clearance_m)
    return 0.3663 + 0.8373 * (1 - exp(-opening_m / (1.848 * radial_clearance_m)))
end

"""
    spool_force_opening(orifice, position_m)

분류 각에 쓰는 열림 h [m]이다. h = ε (u − u_closed)를 면적과 같은 식으로 [0, h_max]에 매끈하게 자른다
(둥근 구멍은 h_max = d, PC Simscape 비교, 작업 176).
"""
function spool_force_opening(orifice::SpoolOrificeIL, position_m)
    opening_m = orifice.orientation * (position_m - orifice.closed_position_m)
    largest_m = orifice.round_holes ? orifice.hole_diameter_m : orifice.maximum_opening_m
    return largest_m * smoothed_opening_fraction(opening_m / largest_m, orifice.smoothing_factor)
end

@inline function component_outputs!(y, component::SpoolOrificeFlowForceIL, view, point, mode)
    orifice = component.orifice
    position_m = input(point, view, 1)
    mass_flow_kg_s = internal(point, view, 1)
    area_m2 = spool_orifice_area(orifice, position_m)
    density = liquid_density(component.fluid, across(point, view, 1))
    angle_rad = spool_jet_angle(spool_force_opening(orifice, position_m), component.radial_clearance_m)
    y[view.outputs[1]] = -mass_flow_kg_s^2 / (density * area_m2) * cos(angle_rad) * orifice.orientation
    return nothing
end

"""
    ProportionalValveActuator(; actuator_gain_m=5e-4, time_constant_s=0.01, valve_stroke_m=0.005,
        initial_position_m=0)

비례 밸브 작동기. 포트가 없고, 입력 A (열림 신호)에서 출력 S (열림 거리 [m])를 낸다.

    I_G = clamp(K A, −x_stroke, x_stroke),  dd/dt = (I_G − d)/τ,  S = d

검사: K, τ, x_stroke > 0, |d₀| ≤ x_stroke.
"""
struct ProportionalValveActuator <: Component
    actuator_gain_m::Float64
    time_constant_s::Float64
    valve_stroke_m::Float64
    initial_position_m::Float64
end

function ProportionalValveActuator(; actuator_gain_m=5e-4, time_constant_s=0.01, valve_stroke_m=0.005,
        initial_position_m=0)
    actuator_gain_m = positive_valve_parameter(actuator_gain_m, :actuator_gain_m)
    time_constant_s = positive_valve_parameter(time_constant_s, :time_constant_s)
    valve_stroke_m = positive_valve_parameter(valve_stroke_m, :valve_stroke_m)
    initial_position_m = valve_parameter(initial_position_m, :initial_position_m)
    if abs(initial_position_m) > valve_stroke_m
        throw(ArgumentError("initial_position_m must be within the valve stroke"))
    end
    return ProportionalValveActuator(actuator_gain_m, time_constant_s, valve_stroke_m, initial_position_m)
end

port_domains(::ProportionalValveActuator) = ()
component_inputs(::ProportionalValveActuator) = 1
component_states(::ProportionalValveActuator) = 1
component_outputs(::ProportionalValveActuator) = 1
initial_states(component::ProportionalValveActuator) = [component.initial_position_m]

@inline evaluate!(residual, jacobian, ::ProportionalValveActuator, view, point, mode) = nothing

@inline function state_derivatives!(dx, component::ProportionalValveActuator, view, point, mode)
    command_m = component.actuator_gain_m * input(point, view, 1)
    target_m = min(max(command_m, -component.valve_stroke_m), component.valve_stroke_m)
    dx[view.states[1]] = (target_m - state(point, view, 1)) / component.time_constant_s
    return nothing
end

@inline function component_outputs!(y, component::ProportionalValveActuator, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end

"""
    PressureForceActuator(port_count, force_ports, force_areas_m2, reference_force_N, preload_N, stiffness_N_m,
        stroke_m, double_acting, preload_y_N, stiffness_y_N_m, stroke_y_m, orientation, smoothing_factor,
        actuator_dynamics, time_constant_s, domain)

압력으로 밀리는 밸브 작동기. 포트로는 흐름이 없다 (압력만 잰다). 출력은 작동기 위치 x [m]다.

    F = Σ_k A_k p_k − F_ref
    F̂_X = (F − F_pre,X)/(K_X s_X),  F̂_Y = (−F − F_pre,Y)/(K_Y s_Y)
    x_steady = ε (s_X λ_s(F̂_X) − s_Y λ_s(F̂_Y))   (단동이면 Y 항이 없다)

λ_s는 `smoothed_opening_fraction`이다. 작동기 동역학이 있으면 dx/dt = (x_steady − x)/τ, 없으면 x = x_steady다.
"""
struct PressureForceActuator <: Component
    port_count::Int
    force_ports::Vector{Int}
    force_areas_m2::Vector{Float64}
    reference_force_N::Float64
    preload_N::Float64
    stiffness_N_m::Float64
    stroke_m::Float64
    double_acting::Bool
    preload_y_N::Float64
    stiffness_y_N_m::Float64
    stroke_y_m::Float64
    orientation::Float64
    smoothing_factor::Float64
    actuator_dynamics::Bool
    time_constant_s::Float64
    domain::Type{<:Domain}
end

port_domains(component::PressureForceActuator) = ntuple(_ -> component.domain, component.port_count)
component_states(component::PressureForceActuator) = component.actuator_dynamics ? 1 : 0
component_outputs(::PressureForceActuator) = 1
initial_states(component::PressureForceActuator) = component.actuator_dynamics ? [0.0] : Float64[]
is_linear(::PressureForceActuator) = false

@inline evaluate!(residual, jacobian, ::PressureForceActuator, view, point, mode) = nothing

"""
    actuator_steady_position(component, view, point)

압력에서 정한 정상 위치 x_steady [m]이다.
"""
function actuator_steady_position(component::PressureForceActuator, view, point)
    force_N = -component.reference_force_N
    for (port, area_m2) in zip(component.force_ports, component.force_areas_m2)
        force_N += area_m2 * across(point, view, port)
    end
    factor = component.smoothing_factor
    span_x = component.stiffness_N_m * component.stroke_m
    position_m = component.stroke_m * smoothed_opening_fraction((force_N - component.preload_N) / span_x, factor)
    if component.double_acting
        span_y = component.stiffness_y_N_m * component.stroke_y_m
        fraction_y = smoothed_opening_fraction((-force_N - component.preload_y_N) / span_y, factor)
        position_m -= component.stroke_y_m * fraction_y
    end
    return component.orientation * position_m
end

@inline function state_derivatives!(dx, component::PressureForceActuator, view, point, mode)
    if component.actuator_dynamics
        target_m = actuator_steady_position(component, view, point)
        dx[view.states[1]] = (target_m - state(point, view, 1)) / component.time_constant_s
    end
    return nothing
end

@inline function component_outputs!(y, component::PressureForceActuator, view, point, mode)
    if component.actuator_dynamics
        y[view.outputs[1]] = state(point, view, 1)
        return nothing
    end
    y[view.outputs[1]] = actuator_steady_position(component, view, point)
    return nothing
end

"""
    actuator_settings(orientation, smoothing_factor, actuator_dynamics, time_constant_s)

작동기 공통 설정을 검사해 (ε, f, 동역학, τ)로 반환한다.
"""
function actuator_settings(orientation, smoothing_factor, actuator_dynamics, time_constant_s)
    return (orientation_sign(orientation), smoothing_parameter(smoothing_factor),
        liquid_flag(actuator_dynamics, :actuator_dynamics), positive_valve_parameter(time_constant_s, :time_constant_s))
end

"""
    pilot_valve_actuator(domain, atmospheric_pressure_Pa; actuator_type=:single_acting, area_x_m2=1e-4,
        area_y_m2=1e-4, preload_N=20, stiffness_N_m=15e3, stroke_m=5e-3, preload_y_N=20, stiffness_y_N_m=15e3,
        stroke_y_m=5e-3, mechanical_orientation=:positive, smoothing_factor=0.01, actuator_dynamics=false,
        time_constant_s=0.1)

파일럿 밸브 작동기, 포트 (X) 또는 (X, Y). F = (p_X − p_atm) A_X − (p_Y − p_atm) A_Y.
"""
function pilot_valve_actuator(domain, atmospheric_pressure_Pa; actuator_type=:single_acting, area_x_m2=1e-4,
        area_y_m2=1e-4, preload_N=20, stiffness_N_m=15e3, stroke_m=5e-3, preload_y_N=20, stiffness_y_N_m=15e3,
        stroke_y_m=5e-3, mechanical_orientation=:positive, smoothing_factor=0.01, actuator_dynamics=false,
        time_constant_s=0.1)
    actuator_type = liquid_choice(actuator_type, :actuator_type, (:single_acting, :double_acting))
    double_acting = actuator_type === :double_acting
    area_x_m2 = positive_valve_parameter(area_x_m2, :area_x_m2)
    area_y_m2 = positive_valve_parameter(area_y_m2, :area_y_m2)
    orientation, smoothing_factor, actuator_dynamics, time_constant_s =
        actuator_settings(mechanical_orientation, smoothing_factor, actuator_dynamics, time_constant_s)
    ports = double_acting ? [1, 2] : [1]
    areas = double_acting ? [area_x_m2, -area_y_m2] : [area_x_m2]
    reference_N = sum(areas) * atmospheric_pressure_Pa
    return PressureForceActuator(length(ports), ports, areas, reference_N, valve_parameter(preload_N, :preload_N),
        positive_valve_parameter(stiffness_N_m, :stiffness_N_m), positive_valve_parameter(stroke_m, :stroke_m),
        double_acting, valve_parameter(preload_y_N, :preload_y_N),
        positive_valve_parameter(stiffness_y_N_m, :stiffness_y_N_m), positive_valve_parameter(stroke_y_m, :stroke_y_m),
        orientation, smoothing_factor, actuator_dynamics, time_constant_s, domain)
end

"""
    cartridge_valve_actuator(domain; port_count=3, area_a_m2=1e-4, area_ratio=0.5, area_y_m2=1.5e-4, preload_N=25,
        stiffness_N_m=15e3, stroke_m=5e-3, opening_orientation=:positive, smoothing_factor=0.01,
        actuator_dynamics=false, time_constant_s=0.1)

카트리지 밸브 작동기, 포트 (A, B, X) 또는 (A, B, X, Y). A_X = A_A/비, A_B = A_X − A_A (4포트에서도 같다,
PC Simscape 비교, 작업 175).

    F = p_A A_A + p_B A_B − p_X A_X (− p_Y A_Y),  x_steady = ε s λ_s((F − F_pre)/(K s))

3포트는 면적 합이 0이라 대기압이 힘에서 지워진다. 4포트 (IL, 절대 압력)는 −A_Y p_atm을 기준 힘으로 뺀다.
"""
function cartridge_valve_actuator(domain; port_count=3, area_a_m2=1e-4, area_ratio=0.5, area_y_m2=1.5e-4, preload_N=25,
        stiffness_N_m=15e3, stroke_m=5e-3, opening_orientation=:positive, smoothing_factor=0.01,
        actuator_dynamics=false, time_constant_s=0.1)
    if port_count != 3 && port_count != 4
        throw(ArgumentError("port_count must be 3 or 4"))
    end
    area_a_m2 = positive_valve_parameter(area_a_m2, :area_a_m2)
    area_ratio = positive_valve_parameter(area_ratio, :area_ratio)
    if area_ratio >= 1
        throw(ArgumentError("area_ratio must be less than 1"))
    end
    area_y_m2 = positive_valve_parameter(area_y_m2, :area_y_m2)
    area_x_m2 = area_a_m2 / area_ratio
    area_b_m2 = area_x_m2 - area_a_m2
    ports = [1, 2, 3]
    areas = [area_a_m2, area_b_m2, -area_x_m2]
    if port_count == 4
        # 포트 B의 힘 면적은 4포트에서도 A_X − A_A다 (PC Simscape 비교, 작업 175).
        areas = [area_a_m2, area_b_m2, -area_x_m2, -area_y_m2]
        ports = [1, 2, 3, 4]
    end
    orientation, smoothing_factor, actuator_dynamics, time_constant_s =
        actuator_settings(opening_orientation, smoothing_factor, actuator_dynamics, time_constant_s)
    atmospheric_pressure_Pa = domain === Hydraulic ? 0.0 : 101325.0
    reference_N = sum(areas) * atmospheric_pressure_Pa
    return PressureForceActuator(port_count, ports, areas, reference_N, valve_parameter(preload_N, :preload_N),
        positive_valve_parameter(stiffness_N_m, :stiffness_N_m), positive_valve_parameter(stroke_m, :stroke_m), false,
        0.0, 1.0, 1.0, orientation, smoothing_factor, actuator_dynamics, time_constant_s, domain)
end

"""
    PilotValveActuatorIL(; keywords...)

파일럿 밸브 작동기 (IL). 키워드는 `pilot_valve_actuator`다. p_atm = 101325 Pa.
"""
PilotValveActuatorIL(; keywords...) = pilot_valve_actuator(IsothermalLiquid, 101325.0; keywords...)

"""
    CartridgeValveActuatorIL(; keywords...)

카트리지 밸브 작동기 (IL). 키워드는 `cartridge_valve_actuator`다.
"""
CartridgeValveActuatorIL(; keywords...) = cartridge_valve_actuator(IsothermalLiquid; keywords...)

"""
    HydraulicSingleActingValveActuator(; keywords...)

유압 단동 밸브 작동기 (H), 포트 (X). `pilot_valve_actuator`의 단동 식을 가정한다 (계기압, .ssc 확인 대기).
열림 매끈하게 하기 기본값은 0이다 (Simscape 유압 블록은 0과 1에서 바로 자른다, 작업 175).
"""
HydraulicSingleActingValveActuator(; keywords...) =
    pilot_valve_actuator(Hydraulic, 0.0; actuator_type=:single_acting, smoothing_factor=0, keywords...)

"""
    HydraulicDoubleActingValveActuator(; keywords...)

유압 복동 밸브 작동기 (H), 포트 (X, Y). `pilot_valve_actuator`의 복동 식을 가정한다 (.ssc 확인 대기).
열림 매끈하게 하기 기본값은 0이다 (Simscape 유압 블록은 0과 1에서 바로 자른다, 작업 175).
"""
HydraulicDoubleActingValveActuator(; keywords...) =
    pilot_valve_actuator(Hydraulic, 0.0; actuator_type=:double_acting, smoothing_factor=0, keywords...)

"""
    HydraulicCartridgeValveActuator(; keywords...)

유압 카트리지 밸브 작동기 (H), 포트 (A, B, X). `cartridge_valve_actuator`의 식을 가정한다 (.ssc 확인 대기).
열림 매끈하게 하기 기본값은 0이다 (Simscape 유압 블록은 0과 1에서 바로 자른다, 작업 175).
"""
HydraulicCartridgeValveActuator(; keywords...) = cartridge_valve_actuator(Hydraulic; port_count=3, smoothing_factor=0, keywords...)

"""
    HydraulicFourPortCartridgeValveActuator(; keywords...)

유압 4포트 카트리지 밸브 작동기 (H), 포트 (A, B, X, Y). `cartridge_valve_actuator`의 식을 가정한다.
열림 매끈하게 하기 기본값은 0이다 (Simscape 유압 블록은 0과 1에서 바로 자른다, 작업 175).
"""
HydraulicFourPortCartridgeValveActuator(; keywords...) = cartridge_valve_actuator(Hydraulic; port_count=4, smoothing_factor=0, keywords...)
