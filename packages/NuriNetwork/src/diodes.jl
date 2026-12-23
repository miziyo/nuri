# 구간 선형·이상·지수 다이오드의 식과 모드 전환을 정의한다.

"""
    PiecewiseLinearDiode(; forward_voltage_V=0.6, on_resistance_Ohm=0.3, off_conductance_S=1e-8)

V_f [V], R_on [Ω], G_off [S]는 음이 아니다.
꺼짐 모드의 전압과 전류는 v = V_f + s, i = G_off v다.
켜짐 모드에서는 v = V_f + R_on s, i = s + G_off V_f다.
내부 미지수 s가 0을 지날 때 모드를 바꾼다.
"""
struct PiecewiseLinearDiode <: Component
    forward_voltage_V::Float64
    on_resistance_Ohm::Float64
    off_conductance_S::Float64

    function PiecewiseLinearDiode(; forward_voltage_V=0.6, on_resistance_Ohm=0.3, off_conductance_S=1e-8)
        if forward_voltage_V < 0 || isnan(forward_voltage_V)
            throw(ArgumentError("forward_voltage_V must be nonnegative"))
        end
        if on_resistance_Ohm < 0 || isnan(on_resistance_Ohm)
            throw(ArgumentError("on_resistance_Ohm must be nonnegative"))
        end
        if off_conductance_S < 0 || isnan(off_conductance_S)
            throw(ArgumentError("off_conductance_S must be nonnegative"))
        end
        return new(forward_voltage_V, on_resistance_Ohm, off_conductance_S)
    end
end

"""
    ideal_diode()

꺼지면 i = 0 [A], 켜지면 v = 0 [V]인 다이오드다. V_f = R_on = G_off = 0으로 둔다.
"""
ideal_diode() = PiecewiseLinearDiode(; forward_voltage_V=0, on_resistance_Ohm=0, off_conductance_S=0)

port_domains(::PiecewiseLinearDiode) = (Electrical, Electrical)
component_internals(::PiecewiseLinearDiode) = 1
component_guards(::PiecewiseLinearDiode) = 1
guard_directions(::PiecewiseLinearDiode) = (1,)
crosses_from_rest(::PiecewiseLinearDiode) = false
next_mode(::PiecewiseLinearDiode, mode, guard) = 1 - mode

@inline function evaluate!(F, J, component::PiecewiseLinearDiode, view, p, mode)
    parameter = internal(p, view, 1)
    if mode == 1
        current_A = parameter + component.off_conductance_S * component.forward_voltage_V
        current_slope = 1.0
        voltage_slope = component.on_resistance_Ohm
        voltage_V = component.forward_voltage_V + voltage_slope * parameter
    else
        voltage_V = component.forward_voltage_V + parameter
        voltage_slope = 1.0
        current_slope = component.off_conductance_S
        current_A = current_slope * voltage_V
    end
    evaluate_through_source!(F, view, current_A)
    stamp_internal_flow!(J, view, 1, 2, 1, current_slope)
    add_equation!(F, view, 1, across_difference(p, view) - voltage_V)
    stamp_across_difference!(J, view, 1, 1, 2)
    add_jacobian!(J, view.internals[1], view.internals[1], -voltage_slope)
    return nothing
end

@inline function guards!(g, component::PiecewiseLinearDiode, view, p, mode)
    parameter = internal(p, view, 1)
    g[view.guards[1]] = mode == 1 ? -parameter : parameter
    return nothing
end

# 접합 전압의 무차원 지수 인수가 80을 넘으면 값과 미분이 같은 접선으로 잇는다.
const EXPONENT_LIMIT = 80.0

"""
    ExponentialDiode(; saturation_current_A=1e-12, emission_coefficient=1.0, temperature_K=298.15, reverse_cutoff=false)

i = I_S (exp(v/(N U_T)) − 1), U_T = kT/q [V]의 Shockley 다이오드다.
I_S [A], N, T [K]는 양수다. v/(N U_T) > 80에서는 지수 곡선을 접선으로 연장한다.
reverse_cutoff가 true이면 v ≤ 0인 모드에서 i = 0으로 두고 감시 함수 g = v로 전환한다.
"""
struct ExponentialDiode <: Component
    saturation_current_A::Float64
    emission_voltage_V::Float64
    critical_voltage_V::Float64
    reverse_cutoff::Bool

    function ExponentialDiode(; saturation_current_A=1e-12, emission_coefficient=1.0, temperature_K=298.15, reverse_cutoff=false)
        if saturation_current_A <= 0 || isnan(saturation_current_A)
            throw(ArgumentError("saturation_current_A must be positive"))
        end
        if emission_coefficient <= 0 || isnan(emission_coefficient)
            throw(ArgumentError("emission_coefficient must be positive"))
        end
        if temperature_K <= 0 || isnan(temperature_K)
            throw(ArgumentError("temperature_K must be positive"))
        end
        thermal_voltage_V = 1.380649e-23 * temperature_K / 1.602176634e-19
        emission_voltage_V = emission_coefficient * thermal_voltage_V
        critical_voltage_V = emission_voltage_V * log(emission_voltage_V / (sqrt(2) * saturation_current_A))
        return new(saturation_current_A, emission_voltage_V, critical_voltage_V, reverse_cutoff)
    end
end

port_domains(::ExponentialDiode) = (Electrical, Electrical)
is_linear(::ExponentialDiode) = false
component_guards(component::ExponentialDiode) = component.reverse_cutoff ? 1 : 0
guard_directions(component::ExponentialDiode) = component.reverse_cutoff ? (0,) : ()
next_mode(::ExponentialDiode, mode, guard) = 1 - mode

@inline function evaluate!(F, J, component::ExponentialDiode, view, p, mode)
    if component.reverse_cutoff && mode == 0
        return nothing
    end
    argument = across_difference(p, view) / component.emission_voltage_V
    if argument <= EXPONENT_LIMIT
        slope = exp(argument)
        exponential = slope
    else
        slope = exp(EXPONENT_LIMIT)
        exponential = slope * (1 + argument - EXPONENT_LIMIT)
    end
    current_A = component.saturation_current_A * (exponential - 1)
    conductance_S = component.saturation_current_A * slope / component.emission_voltage_V
    evaluate_through_source!(F, view, current_A)
    stamp_conductance!(J, view, 1, 2, conductance_S)
    return nothing
end

@inline function guards!(g, component::ExponentialDiode, view, p, mode)
    if component.reverse_cutoff
        g[view.guards[1]] = across_difference(p, view)
    end
    return nothing
end

function settled_mode(component::ExponentialDiode, view, p, mode)
    if !component.reverse_cutoff
        return mode
    end
    voltage_V = across_difference(p, view)
    if voltage_V > 0
        return 1
    elseif voltage_V < 0
        return 0
    end
    return mode
end

@inline function newton_step_scale(component::ExponentialDiode, view, p, step)
    emission_voltage_V = component.emission_voltage_V
    old_voltage_V = across_difference(p, view)
    # Newton은 보정량을 빼므로 양극과 음극의 보정량 차에 음수를 붙인다.
    change_V = -(node_value(step, view, 1) - node_value(step, view, 2))
    new_voltage_V = old_voltage_V + change_V
    if new_voltage_V <= component.critical_voltage_V || abs(change_V) <= 2 * emission_voltage_V
        return 1.0
    end
    if old_voltage_V / emission_voltage_V > EXPONENT_LIMIT
        return 1.0
    end

    if old_voltage_V > 0
        argument = 1 + change_V / emission_voltage_V
        limited_voltage_V = argument > 0 ? old_voltage_V + emission_voltage_V * log(argument) : component.critical_voltage_V
    else
        if new_voltage_V <= 0
            return 1.0
        end
        limited_voltage_V = emission_voltage_V * log(new_voltage_V / emission_voltage_V)
    end
    scale = (limited_voltage_V - old_voltage_V) / change_V
    if isfinite(scale) && 0 < scale <= 1
        return scale
    end
    return 1.0
end
