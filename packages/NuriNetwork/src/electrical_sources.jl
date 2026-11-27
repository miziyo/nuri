# 직류, 교류, 제어 전압원과 전류원의 포트 식이다.

"""
    DCVoltageSource(; voltage_V=1)

단자 전압 v₊ − v₋ = voltage_V [V]를 유지한다. 내부 미지수는 + 포트로 들어가는 전류 [A]다.
"""
struct DCVoltageSource <: Component
    voltage_V::Float64
end

DCVoltageSource(; voltage_V=1) = DCVoltageSource(voltage_V)

port_domains(::DCVoltageSource) = (Electrical, Electrical)
component_internals(::DCVoltageSource) = 1

@inline function evaluate!(F, J, component::DCVoltageSource, view, p, mode)
    return evaluate_across_source!(F, J, view, p, component.voltage_V)
end

"""
    ACVoltageSource(; amplitude_V=1, shift_deg=0, frequency_Hz=60)

v₊ − v₋ = amp sin(2π f t + φ) [V]를 유지한다.
주파수 f [Hz]는 양수이며 위상 φ는 shift_deg [deg]를 라디안으로 바꾼 값이다.
"""
struct ACVoltageSource <: Component
    amplitude_V::Float64
    shift_rad::Float64
    angular_frequency_rad_s::Float64

    function ACVoltageSource(; amplitude_V=1, shift_deg=0, frequency_Hz=60)
        if frequency_Hz <= 0 || isnan(frequency_Hz)
            throw(ArgumentError("frequency_Hz must be positive"))
        end
        return new(amplitude_V, deg2rad(shift_deg), 2pi * frequency_Hz)
    end
end

port_domains(::ACVoltageSource) = (Electrical, Electrical)
component_internals(::ACVoltageSource) = 1

@inline function evaluate!(F, J, component::ACVoltageSource, view, p, mode)
    voltage_V = component.amplitude_V * sin(component.angular_frequency_rad_s * p.t + component.shift_rad)
    return evaluate_across_source!(F, J, view, p, voltage_V)
end

@inline function time_derivative!(dF, component::ACVoltageSource, view, point, mode)
    angle_rad = component.angular_frequency_rad_s * point.t + component.shift_rad
    rate_V_s = -component.amplitude_V * component.angular_frequency_rad_s * cos(angle_rad)
    return add_equation!(dF, view, 1, rate_V_s)
end

"""
    ControlledVoltageSource()

단자 전압 v₊ − v₋ = u₁ [V]를 입력 신호로 지정한다.
"""
struct ControlledVoltageSource <: Component end

port_domains(::ControlledVoltageSource) = (Electrical, Electrical)
component_internals(::ControlledVoltageSource) = 1
component_inputs(::ControlledVoltageSource) = 1

@inline function evaluate!(F, J, component::ControlledVoltageSource, view, p, mode)
    return evaluate_across_source!(F, J, view, p, input(p, view, 1))
end

"""
    DCCurrentSource(; current_A=1)

+ 포트로 공급하는 전류가 current_A [A]다. 부품 안으로 들어가는 흐름량은 q = −current_A다.
"""
struct DCCurrentSource <: Component
    current_A::Float64
end

DCCurrentSource(; current_A=1) = DCCurrentSource(current_A)

port_domains(::DCCurrentSource) = (Electrical, Electrical)

@inline function evaluate!(F, J, component::DCCurrentSource, view, p, mode)
    return evaluate_through_source!(F, view, -component.current_A)
end

"""
    ACCurrentSource(; amplitude_A=1, shift_deg=0, frequency_Hz=60)

+ 포트에 공급하는 전류가 amp sin(2π f t + φ) [A]다. 부품 흐름량 q는 그 음수다.
주파수 f [Hz]는 양수이며 위상 φ는 shift_deg [deg]를 라디안으로 바꾼 값이다.
"""
struct ACCurrentSource <: Component
    amplitude_A::Float64
    shift_rad::Float64
    angular_frequency_rad_s::Float64

    function ACCurrentSource(; amplitude_A=1, shift_deg=0, frequency_Hz=60)
        if frequency_Hz <= 0 || isnan(frequency_Hz)
            throw(ArgumentError("frequency_Hz must be positive"))
        end
        return new(amplitude_A, deg2rad(shift_deg), 2pi * frequency_Hz)
    end
end

port_domains(::ACCurrentSource) = (Electrical, Electrical)

@inline function evaluate!(F, J, component::ACCurrentSource, view, p, mode)
    current_A = component.amplitude_A * sin(component.angular_frequency_rad_s * p.t + component.shift_rad)
    return evaluate_through_source!(F, view, -current_A)
end

@inline function time_derivative!(dF, component::ACCurrentSource, view, point, mode)
    angle_rad = component.angular_frequency_rad_s * point.t + component.shift_rad
    rate_A_s = -component.amplitude_A * component.angular_frequency_rad_s * cos(angle_rad)
    return evaluate_through_source!(dF, view, rate_A_s)
end

"""
    ControlledCurrentSource()

입력 u₁ [A]를 + 포트로 공급한다. 부품 흐름량은 q = −u₁이다.
"""
struct ControlledCurrentSource <: Component end

port_domains(::ControlledCurrentSource) = (Electrical, Electrical)
component_inputs(::ControlledCurrentSource) = 1

@inline function evaluate!(F, J, component::ControlledCurrentSource, view, p, mode)
    return evaluate_through_source!(F, view, -input(p, view, 1))
end
