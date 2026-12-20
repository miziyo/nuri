# 축 회전각으로 밸브판의 통로 면적을 정한다. IL은 질량, H는 체적 유량을 전달한다.
struct PlateOrifice{F} <: Component
    pitch_radius_m::Float64
    radius_m::Float64
    pressure_angle_rad::Float64
    phase_angle_rad::Float64
    leakage_area_m2::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    smoothing_factor::Float64
    transition_angle_rad::Float64
    transition_area_m2::Float64
    fluid::F
end

"""
    ValvePlateOrificeIL(; pitch_radius_m=0.05, orifice_diameter_m=0.005, pressure_angle_rad=0.06, ...)

밸브판 오리피스. A·B의 압력과 회전각 신호 G [rad]를 받아 질량 유량을 계산한다.
원형 구멍의 겹침 영역에 누설 면적을 더한다. 입구·출구 경계에서 회전각을 매끈하게 잇는다.
"""
const ValvePlateOrificeIL = PlateOrifice{IsothermalLiquidFluid}

"""
    PortingPlateVariableOrificeH(; pitch_radius_m=0.05, orifice_diameter_m=0.005, ...)

구형 유압식 포팅 플레이트 가변 오리피스. 입구의 삼각형 전이 홈과 주 통로의
겹침 면적을 합산한다. 입력은 회전각 [rad], 두 포트의 보존량은 체적 유량 [m³/s]이다.
"""
const PortingPlateVariableOrificeH = PlateOrifice{HydraulicFluid}

function plate_orifice(fluid, pitch_radius_m, orifice_diameter_m, pressure_angle_rad, phase_angle_rad,
        leakage_area_m2, discharge_coefficient, critical_reynolds, smoothing_factor,
        transition_angle_rad, transition_area_m2)
    pitch = positive_liquid_parameter(pitch_radius_m, :pitch_radius_m)
    radius = positive_liquid_parameter(orifice_diameter_m, :orifice_diameter_m) / 2
    pressure = positive_liquid_parameter(pressure_angle_rad, :pressure_angle_rad)
    phase = liquid_parameter(phase_angle_rad, :phase_angle_rad)
    leakage = positive_liquid_parameter(leakage_area_m2, :leakage_area_m2)
    coefficient = positive_liquid_parameter(discharge_coefficient, :discharge_coefficient)
    reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    smoothing = smoothing_parameter(smoothing_factor)
    angle = nonnegative_valve_parameter(transition_angle_rad, :transition_angle_rad)
    area = nonnegative_valve_parameter(transition_area_m2, :transition_area_m2)
    if radius >= pitch
        throw(ArgumentError("orifice radius must be less than pitch_radius_m"))
    end
    half = fluid isa HydraulicFluid ? radius / pitch : asin(radius / pitch)
    if pressure < half || pressure + 3 * half > π
        throw(ArgumentError("pressure_angle_rad is incompatible with the orifice and pitch radii"))
    end
    if angle + half > pressure + eps(pressure)
        throw(ArgumentError("transition slot extends past the start of a revolution"))
    end
    return PlateOrifice(pitch, radius, pressure, phase, leakage, coefficient, reynolds, smoothing, angle, area, fluid)
end

function PlateOrifice{IsothermalLiquidFluid}(; pitch_radius_m=0.05, orifice_diameter_m=0.005,
        pressure_angle_rad=0.06, phase_angle_rad=0, leakage_area_m2=1e-10, discharge_coefficient=0.64,
        critical_reynolds=150, smoothing_factor=0.01)
    return plate_orifice(DEFAULT_ISOTHERMAL_LIQUID, pitch_radius_m, orifice_diameter_m, pressure_angle_rad,
        phase_angle_rad, leakage_area_m2, discharge_coefficient, critical_reynolds, smoothing_factor, 0, 0)
end

function PlateOrifice{HydraulicFluid}(; pitch_radius_m=0.05, orifice_diameter_m=0.005,
        pressure_angle_rad=0.06, phase_angle_rad=0, leakage_area_m2=1e-9, discharge_coefficient=0.65,
        critical_reynolds=12, transition_angle_rad=0.01, transition_area_m2=1e-6)
    return plate_orifice(DEFAULT_HYDRAULIC_FLUID, pitch_radius_m, orifice_diameter_m, pressure_angle_rad,
        phase_angle_rad, leakage_area_m2, discharge_coefficient, critical_reynolds, 0,
        transition_angle_rad, transition_area_m2)
end

port_domains(::ValvePlateOrificeIL) = (IsothermalLiquid, IsothermalLiquid)
port_domains(::PortingPlateVariableOrificeH) = (Hydraulic, Hydraulic)
with_domain_parameters(c::PlateOrifice, ports) = replace_valve_fluid(c, ports[1])
component_inputs(::PlateOrifice) = 1
is_linear(::PlateOrifice) = false

# 폭 2α의 양 끝에서 길이 fα만큼 이차식으로 잇는다. 중앙 구간의 기울기는 1/(1−f/2)다.
@inline function plate_transition_angle(distance, half, factor)
    width = factor * half
    if iszero(width)
        return distance
    end
    if distance < width
        adjusted = distance^2 / (2 * width)
    elseif distance > 2 * half - width
        adjusted = 2 * half - width - (2 * half - distance)^2 / (2 * width)
    else
        adjusted = distance - width / 2
    end
    return adjusted / (1 - factor / 2)
end

@inline function plate_orifice_area(c::PlateOrifice, signal)
    angle = mod(signal + c.phase_angle_rad, 2π)
    ratio = c.radius_m / c.pitch_radius_m
    legacy = c isa PortingPlateVariableOrificeH
    half = legacy ? ratio : asin(ratio)
    start = c.pressure_angle_rad + half
    stop = π - 2 * half
    distance = max(start - angle, angle - stop, 0.0)
    area = c.leakage_area_m2
    if distance < 2 * half
        separation = plate_transition_angle(distance, half, c.smoothing_factor)
        arc = 2 * acos(clamp(sin(separation / 2) / ratio, 0.0, 1.0))
        area += c.radius_m^2 * (arc - sin(arc))
    end
    if legacy && c.transition_angle_rad > 0
        # 구형 전이 홈은 주 통로가 완전히 열린 뒤 0.01 rad 동안 선형으로 닫힌다.
        entering = 1 + (angle - (c.pressure_angle_rad - half)) / c.transition_angle_rad
        leaving = 1 + (start - angle) / 0.01
        area += c.transition_area_m2 * clamp(min(entering, leaving), 0.0, 1.0)
    end
    return area
end

@inline function evaluate!(residual, jacobian, c::ValvePlateOrificeIL, view, point, mode)
    area = plate_orifice_area(c, input(point, view, 1))
    result = liquid_orifice_mass_flow(c.fluid, area, Inf, c.discharge_coefficient, c.critical_reynolds,
        false, across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, result...)
end

@inline function evaluate!(residual, jacobian, c::PortingPlateVariableOrificeH, view, point, mode)
    area = plate_orifice_area(c, input(point, view, 1))
    result = hydraulic_reynolds_orifice_flow(c.fluid, area, c.discharge_coefficient, c.critical_reynolds,
        across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, result...)
end

register_network_component!("valve_plate_orifice_il", ValvePlateOrificeIL,
    (piston_pitch_radius=:pitch_radius_m, orifice_diameter=:orifice_diameter_m, press_angle=:pressure_angle_rad,
        phase_angle=:phase_angle_rad, area_leak=:leakage_area_m2, Cd=:discharge_coefficient,
        Re_c=:critical_reynolds, smoothing_factor=:smoothing_factor))
register_network_component!("porting_plate_variable_orifice_h", PortingPlateVariableOrificeH,
    (piston_pitch_radius=:pitch_radius_m, orifice_diam=:orifice_diameter_m, pressure_angle=:pressure_angle_rad,
        phase_angle=:phase_angle_rad, A_leak=:leakage_area_m2, C_d=:discharge_coefficient,
        Re_cr=:critical_reynolds, tr_slot_angle=:transition_angle_rad, tr_slot_area=:transition_area_m2))
