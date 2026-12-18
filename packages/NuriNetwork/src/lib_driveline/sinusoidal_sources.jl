# Driveline의 사인 원천 4종 (토크, 힘, 각속도, 속도)을 조립한다.
# `.ssc`와 부호가 같다: 위치량 원천은 ω_F − ω_B = u, 흐름량 원천은 F에서 B로 흐르는 토크가 −u다.
# 위상 단위는 `.ssc`의 deg 대신 rad다.

"""
    SinusoidalWave(amplitude, bias, frequency_Hz, phase_rad)

사인 신호 s(t) = bias + amplitude sin(2π f t + phase)와 시간 미분
ds/dt = amplitude 2π f cos(2π f t + phase)을 계산하는 매개변수 묶음이다. 단위는 원천이 정한다.
"""
struct SinusoidalWave
    amplitude::Float64
    bias::Float64
    angular_frequency_rad_s::Float64
    phase_rad::Float64

    function SinusoidalWave(amplitude, bias, frequency_Hz, phase_rad)
        amplitude = finite_mechanical_parameter(amplitude, :amplitude)
        bias = finite_mechanical_parameter(bias, :bias)
        frequency_Hz = finite_mechanical_parameter(frequency_Hz, :frequency_Hz)
        if frequency_Hz < 0
            throw(ArgumentError("frequency_Hz must be nonnegative"))
        end
        phase_rad = finite_mechanical_parameter(phase_rad, :phase_rad)
        return new(amplitude, bias, 2pi * frequency_Hz, phase_rad)
    end
end

# s(t) = bias + amplitude sin(ω t + phase).
@inline function wave_value(wave::SinusoidalWave, t)
    return wave.bias + wave.amplitude * sin(wave.angular_frequency_rad_s * t + wave.phase_rad)
end

# ds/dt = amplitude ω cos(ω t + phase).
@inline function wave_rate(wave::SinusoidalWave, t)
    angle_rad = wave.angular_frequency_rad_s * t + wave.phase_rad
    return wave.amplitude * wave.angular_frequency_rad_s * cos(angle_rad)
end

"""
    SinusoidalFlowSource

흐름량 원천 q = −s(t)다. 양의 s는 포트 1 쪽 절점을 민다 (`ControlledTorqueSource`와 같은 부호).
생성자는 `SinusoidalTorqueSource`, `SinusoidalForceSource`이다.
"""
struct SinusoidalFlowSource{D<:Domain} <: Component
    wave::SinusoidalWave
end

"""
    SinusoidalTorqueSource(; amplitude_N_m=1, bias_N_m=0, frequency_Hz=1, phase_rad=0)

Simscape Driveline Sinusoidal Torque Source. 포트 (R, C)는 `.ssc`의 (F, B)다. 포트 사이에 τ(t) = τ_b + τ_a sin(2π f t + φ) [N·m]를
가한다. 양의 τ는 R 쪽을 양의 방향으로 돌린다.
"""
function SinusoidalTorqueSource(; amplitude_N_m=1, bias_N_m=0, frequency_Hz=1, phase_rad=0)
    wave = SinusoidalWave(amplitude_N_m, bias_N_m, frequency_Hz, phase_rad)
    return SinusoidalFlowSource{MechanicalRotational}(wave)
end

"""
    SinusoidalForceSource(; amplitude_N=1, bias_N=0, frequency_Hz=1, phase_rad=0)

Simscape Driveline Sinusoidal Force Source. 포트 (R, C)는 `.ssc`의 (F, B)다. 포트 사이에 F(t) = F_b + F_a sin(2π f t + φ) [N]를 가한다.
양의 F는 R 쪽을 양의 방향으로 민다.
"""
function SinusoidalForceSource(; amplitude_N=1, bias_N=0, frequency_Hz=1, phase_rad=0)
    wave = SinusoidalWave(amplitude_N, bias_N, frequency_Hz, phase_rad)
    return SinusoidalFlowSource{MechanicalTranslational}(wave)
end

port_domains(::SinusoidalFlowSource{D}) where {D} = (D, D)

@inline function evaluate!(residual, jacobian, component::SinusoidalFlowSource, view, point, mode)
    return evaluate_through_source!(residual, view, -wave_value(component.wave, point.t))
end

"""
    SinusoidalAcrossSource

위치량 원천 e₁ − e₂ = s(t)다. 포트 사이의 흐름량은 내부 미지수로 회로망에서 구한다.
생성자는 `SinusoidalRotationalVelocitySource`, `SinusoidalTranslationalVelocitySource`이다.
"""
struct SinusoidalAcrossSource{D<:Domain} <: Component
    wave::SinusoidalWave
end

"""
    SinusoidalRotationalVelocitySource(; amplitude_rad_s=1, bias_rad_s=0, frequency_Hz=1, phase_rad=0)

Simscape Driveline Sinusoidal Rotational Velocity Source. 포트 (R, C)는 `.ssc`의 (F, B)다.
ω_R − ω_C = ω_b + ω_a sin(2π f t + φ) [rad/s]다.
"""
function SinusoidalRotationalVelocitySource(; amplitude_rad_s=1, bias_rad_s=0, frequency_Hz=1, phase_rad=0)
    wave = SinusoidalWave(amplitude_rad_s, bias_rad_s, frequency_Hz, phase_rad)
    return SinusoidalAcrossSource{MechanicalRotational}(wave)
end

"""
    SinusoidalTranslationalVelocitySource(; amplitude_m_s=1, bias_m_s=0, frequency_Hz=1, phase_rad=0)

Simscape Driveline Sinusoidal Translational Velocity Source. 포트 (R, C)는 `.ssc`의 (F, B)다.
v_R − v_C = v_b + v_a sin(2π f t + φ) [m/s]다.
"""
function SinusoidalTranslationalVelocitySource(; amplitude_m_s=1, bias_m_s=0, frequency_Hz=1, phase_rad=0)
    wave = SinusoidalWave(amplitude_m_s, bias_m_s, frequency_Hz, phase_rad)
    return SinusoidalAcrossSource{MechanicalTranslational}(wave)
end

port_domains(::SinusoidalAcrossSource{D}) where {D} = (D, D)
component_internals(::SinusoidalAcrossSource) = 1

@inline function evaluate!(residual, jacobian, component::SinusoidalAcrossSource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, wave_value(component.wave, point.t))
end

@inline function time_derivative!(dF, component::SinusoidalAcrossSource, view, point, mode)
    # 식 e₁ − e₂ − s(t) = 0의 시간 편미분은 −ds/dt다.
    return add_equation!(dF, view, 1, -wave_rate(component.wave, point.t))
end
