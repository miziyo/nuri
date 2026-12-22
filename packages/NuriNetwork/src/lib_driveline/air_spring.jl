# Driveline Air Spring: 높이 표로 하중과 감쇠를 정하는 병진 공기 스프링이다.
# 식은 Simscape 문서 식과 PC MATLAB 탐침 (2026-12-22, 높이 부호와 힘 방향)을 따른다.

"""
    AirSpring(; height_breakpoints_m=[0.05, 0.07, 0.11, 0.14, 0.17, 0.20],
              load_N=[3000, 2000, 1500, 1200, 800, 100], damping_N_s_m=[10000, 6000, 3000, 1500, 1000, 1000],
              initial_height_m=0.1)

Simscape Driveline Air Spring (하중 매개변수화). 포트는 (R 바탕, C 따라감)이다. 높이 상태 h [m]는

    dh/dt = v_R − v_C,  h(0) = h₀

이고, R에서 C로 흐르는 힘은

    f = −F_load(h) + c(h) (v_R − v_C)

이다. 하중 F_load는 R과 C를 밀어 벌리고 (압축 지지), 감쇠 c는 상대 속도에 저항한다. F_load(h)와 c(h)는
매끄러운 보간 (`SmoothCurve`, 끝 밖은 선형 외삽)이다. 높이 부호와 힘 방향은 MATLAB 탐침으로 확인했다
(R을 +0.01 m/s로 움직이면 h가 늘고, h = 10 cm, v = ±0.01 m/s에서 f = −1569.5, −1641.3 N).
강성 매개변수화와 행정 끝 멈춤은 아직 없다.
"""
struct AirSpring <: Component
    load_curve::SmoothCurve
    damping_curve::SmoothCurve
    initial_height_m::Float64

    function AirSpring(; height_breakpoints_m=[0.05, 0.07, 0.11, 0.14, 0.17, 0.20],
                       load_N=[3000.0, 2000.0, 1500.0, 1200.0, 800.0, 100.0],
                       damping_N_s_m=[10000.0, 6000.0, 3000.0, 1500.0, 1000.0, 1000.0], initial_height_m=0.1)
        if any(value -> value < 0, damping_N_s_m)
            throw(ArgumentError("damping_N_s_m must be nonnegative"))
        end
        load_curve = SmoothCurve(height_breakpoints_m, load_N)
        damping_curve = SmoothCurve(height_breakpoints_m, damping_N_s_m)
        return new(load_curve, damping_curve, finite_mechanical_parameter(initial_height_m, :initial_height_m))
    end
end

port_domains(::AirSpring) = (MechanicalTranslational, MechanicalTranslational)
component_states(::AirSpring) = 1
is_linear(::AirSpring) = false
initial_states(component::AirSpring) = [component.initial_height_m]

"""
    air_spring_force(component, height_m, velocity_m_s)

높이 h [m]와 상대 속도 v = v_R − v_C [m/s]에서 R → C 힘 f = −F_load(h) + c(h) v [N]를 반환한다.
"""
function air_spring_force(component::AirSpring, height_m, velocity_m_s)
    load_N = curve_value(component.load_curve, height_m)
    damping_N_s_m = curve_value(component.damping_curve, height_m)
    return -load_N + damping_N_s_m * velocity_m_s
end

@inline function evaluate!(residual, jacobian, component::AirSpring, view, point, mode)
    height_m = state(point, view, 1)
    load_N = curve_value(component.load_curve, height_m)
    damping_N_s_m = curve_value(component.damping_curve, height_m)
    return evaluate_dissipator!(residual, jacobian, view, point, damping_N_s_m, -load_N)
end

@inline function state_derivatives!(dx, ::AirSpring, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end
