# 시제품 017b: Simscape Foundation 전기 블록과 같은 식의 부품 (network_core.jl 위).
# 식은 Simscape 원본(R2026a toolbox/physmod/simscape/library/m/+foundation/+electrical)에서 확인했다.
# 포트 1 = +(p), 포트 2 = −(n). 흐름량 q는 포트 1에서 부품 안으로 들어가 포트 2로 나오는 전류 [A].

"""
커패시터 (Simscape Capacitor). v = v_a − v_b, 내부 미지수 i (a→b), 상태 v_c.
    v = r i + v_c
    i = c dv_c/dt + g v_c
c [F], r 직렬 저항 [Ω], g 병렬 컨덕턴스 [S], 처음 v_c [V]. Simscape 기본값 c 1e-6, r 1e-6, g 0.
"""
struct SeriesCapacitor <: Component
    capacitance::Float64
    series_resistance::Float64
    parallel_conductance::Float64
    initial_voltage::Float64
end
port_domains(::SeriesCapacitor) = (Electrical, Electrical)
n_states(::SeriesCapacitor) = 1
n_internals(::SeriesCapacitor) = 1
initial_states(c::SeriesCapacitor) = [c.initial_voltage]
function evaluate!(F, J, c::SeriesCapacitor, view, p, mode)
    current = internal(p, view, 1)
    add_flow!(F, view, 1, current)
    add_flow!(F, view, 2, -current)
    stamp_internal_flow!(J, view, 1, 2, 1, 1.0)
    # 부품 식: (v_a − v_b) − r i − v_c = 0
    add_equation!(F, view, 1, across_difference(p, view) - c.series_resistance * current - state(p, view, 1))
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, equation_row(view, 1), internal_column(view, 1), -c.series_resistance)
    return nothing
end
function state_derivatives!(dx, c::SeriesCapacitor, view, p, mode)
    dx[view.states[1]] = (internal(p, view, 1) - c.parallel_conductance * state(p, view, 1)) / c.capacitance
    return nothing
end

"""
인덕터 (Simscape Inductor). v = v_a − v_b, 상태 i_L.
    v = r i_L + l di_L/dt
    i = g v + i_L          (포트를 지나는 전류)
l [H], r 직렬 저항 [Ω], g 병렬 컨덕턴스 [S], 처음 i_L [A]. Simscape 기본값 l 1e-6, r 0, g 1e-9.
"""
struct SeriesInductor <: Component
    inductance::Float64
    series_resistance::Float64
    parallel_conductance::Float64
    initial_current::Float64
end
port_domains(::SeriesInductor) = (Electrical, Electrical)
n_states(::SeriesInductor) = 1
initial_states(c::SeriesInductor) = [c.initial_current]
function evaluate!(F, J, c::SeriesInductor, view, p, mode)
    current = state(p, view, 1) + c.parallel_conductance * across_difference(p, view)
    add_flow!(F, view, 1, current)
    add_flow!(F, view, 2, -current)
    stamp_conductance!(J, view, 1, 2, c.parallel_conductance)
    return nothing
end
function state_derivatives!(dx, c::SeriesInductor, view, p, mode)
    dx[view.states[1]] = (across_difference(p, view) - c.series_resistance * state(p, view, 1)) / c.inductance
    return nothing
end

"직류 전압원 (Simscape DC Voltage Source). v_a − v_b = v0 [V]"
struct DCVoltageSource <: Component
    voltage::Float64
end
port_domains(::DCVoltageSource) = (Electrical, Electrical)
n_internals(::DCVoltageSource) = 1
evaluate!(F, J, c::DCVoltageSource, view, p, mode) = evaluate_across_source!(F, J, view, p, c.voltage)

"교류 전압원 (Simscape AC Voltage Source). v_a − v_b = amp sin(2π f t + shift). amp [V], shift [deg], f [Hz]"
struct ACVoltageSource <: Component
    amplitude::Float64
    shift_deg::Float64
    frequency::Float64
end
port_domains(::ACVoltageSource) = (Electrical, Electrical)
n_internals(::ACVoltageSource) = 1
function evaluate!(F, J, c::ACVoltageSource, view, p, mode)
    voltage = c.amplitude * sin(2pi * c.frequency * p.t + deg2rad(c.shift_deg))
    return evaluate_across_source!(F, J, view, p, voltage)
end

# Simscape 전류원의 부호: 부품 안 a→b 전류가 −i0 (원천은 i0를 + 포트 밖으로 내보낸다).
"직류 전류원 (Simscape DC Current Source). + 포트 밖으로 i0 [A]를 내보낸다: q(a→b) = −i0"
struct DCCurrentSource <: Component
    current::Float64
end
port_domains(::DCCurrentSource) = (Electrical, Electrical)
evaluate!(F, J, c::DCCurrentSource, view, p, mode) = evaluate_through_source!(F, view, -c.current)

"교류 전류원 (Simscape AC Current Source). q(a→b) = −amp sin(2π f t + shift). amp [A], shift [deg], f [Hz]"
struct ACCurrentSource <: Component
    amplitude::Float64
    shift_deg::Float64
    frequency::Float64
end
port_domains(::ACCurrentSource) = (Electrical, Electrical)
function evaluate!(F, J, c::ACCurrentSource, view, p, mode)
    current = c.amplitude * sin(2pi * c.frequency * p.t + deg2rad(c.shift_deg))
    return evaluate_through_source!(F, view, -current)
end

"제어 전류원 (Simscape Controlled Current Source). + 포트(head) 밖으로 입력 신호 1 [A]를 내보낸다: q(a→b) = −u"
struct ControlledCurrentSource <: Component end
port_domains(::ControlledCurrentSource) = (Electrical, Electrical)
n_inputs(::ControlledCurrentSource) = 1
evaluate!(F, J, c::ControlledCurrentSource, view, p, mode) = evaluate_through_source!(F, view, -input(p, view, 1))
