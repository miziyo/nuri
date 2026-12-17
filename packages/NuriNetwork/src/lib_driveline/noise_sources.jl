# Driveline의 잡음 원천 4종 (토크, 힘, 각속도, 속도)을 조립한다.
#
# 잡음은 표본 시간 T_s마다 바뀌는 계단 신호다. k번째 구간 [k T_s, (k+1) T_s)의 값은 씨앗과 k만으로
# 정해지는 의사 난수다. 그래서 전역 난수 상태가 없고, 같은 씨앗이면 같은 결과가 나온다.
# 모드 m = k가 지금 구간 번호이며, 감시 함수 g = t − (k+1) T_s가 상승 교차하면 k를 하나 늘린다.

"""
    NoiseSequence(; distribution=:gaussian, mean=0, standard_deviation=1, minimum=-1, maximum=1,
                  sample_time_s=0.01, seed=0)

표본 구간 k의 잡음 값 n_k를 정한다.

- `:gaussian`: n_k = mean + σ ξ_k, ξ_k ~ N(0, 1) (Box–Muller).
- `:uniform`: n_k = min + (max − min) η_k, η_k ~ U(0, 1).

ξ_k와 η_k는 SplitMix64 해시 h(seed, k)로 만든 균등 난수에서 얻는다. 단위는 원천이 정한다.
"""
struct NoiseSequence
    distribution::Symbol
    mean::Float64
    standard_deviation::Float64
    minimum::Float64
    maximum::Float64
    sample_time_s::Float64
    seed::UInt64

    function NoiseSequence(; distribution=:gaussian, mean=0, standard_deviation=1, minimum=-1, maximum=1,
                           sample_time_s=0.01, seed=0)
        if distribution != :gaussian && distribution != :uniform
            throw(ArgumentError("distribution must be :gaussian or :uniform"))
        end
        mean = finite_mechanical_parameter(mean, :mean)
        standard_deviation = finite_mechanical_parameter(standard_deviation, :standard_deviation)
        if standard_deviation < 0
            throw(ArgumentError("standard_deviation must be nonnegative"))
        end
        minimum = finite_mechanical_parameter(minimum, :minimum)
        maximum = finite_mechanical_parameter(maximum, :maximum)
        if maximum < minimum
            throw(ArgumentError("maximum must not be smaller than minimum"))
        end
        sample_time_s = finite_mechanical_parameter(sample_time_s, :sample_time_s)
        if sample_time_s <= 0
            throw(ArgumentError("sample_time_s must be positive"))
        end
        if seed isa Integer
            if seed < 0
                throw(ArgumentError("seed must be a nonnegative integer"))
            end
        else
            throw(ArgumentError("seed must be a nonnegative integer"))
        end
        return new(distribution, mean, standard_deviation, minimum, maximum, sample_time_s, UInt64(seed))
    end
end

# SplitMix64 섞기 함수다. 64비트 정수를 고르게 퍼진 64비트 정수로 바꾼다.
@inline function splitmix64(value::UInt64)
    z = value + 0x9e3779b97f4a7c15
    z = (z ⊻ (z >> 30)) * 0xbf58476d1ce4e5b9
    z = (z ⊻ (z >> 27)) * 0x94d049bb133111eb
    return z ⊻ (z >> 31)
end

# 해시를 (0, 1) 구간의 실수로 바꾼다. 위 53비트를 쓰고 0을 피하려고 반 칸 민다.
@inline function hash_uniform(hash::UInt64)
    return ((hash >> 11) + 0.5) / 9007199254740992.0
end

"""
    noise_value(sequence, k)

표본 구간 k (0부터)의 잡음 값 n_k를 반환한다.
"""
function noise_value(sequence::NoiseSequence, k::Integer)
    key = splitmix64(sequence.seed ⊻ splitmix64(UInt64(k)))
    first_uniform = hash_uniform(splitmix64(key))
    if sequence.distribution == :uniform
        return sequence.minimum + (sequence.maximum - sequence.minimum) * first_uniform
    end
    second_uniform = hash_uniform(splitmix64(key + 0x632be59bd9b4e019))
    # Box–Muller: ξ = √(−2 ln η₁) cos(2π η₂).
    gaussian = sqrt(-2 * log(first_uniform)) * cos(2pi * second_uniform)
    return sequence.mean + sequence.standard_deviation * gaussian
end

"""
    noise_at_time(sequence, t)

시각 t [s]의 잡음 값 n_k, k = ⌊t / T_s⌋를 반환한다 (기준해와 시험용).
"""
noise_at_time(sequence::NoiseSequence, t) = noise_value(sequence, floor(Int, t / sequence.sample_time_s))

"""
    NoiseFlowSource

흐름량 잡음 원천 q = −n_k다. 생성자는 `TorqueNoiseSource`, `ForceNoiseSource`이다.
"""
struct NoiseFlowSource{D<:Domain} <: Component
    sequence::NoiseSequence
end

"""
    NoiseAcrossSource

위치량 잡음 원천 e₁ − e₂ = n_k다. 생성자는 `RotationalVelocityNoiseSource`, `TranslationalVelocityNoiseSource`이다.
구간 경계에서 위치량이 계단으로 바뀌므로 관성에 직접 물리면 충격이 생긴다. 스프링이나 감쇠기를 사이에 둔다.
"""
struct NoiseAcrossSource{D<:Domain} <: Component
    sequence::NoiseSequence
end

"""
    TorqueNoiseSource(; kwargs...)

Simscape Driveline Torque Noise Source. 표본 시간 T_s마다 바뀌는 토크 τ = n_k [N·m]를 (R, C) 사이에 가한다.
키워드는 `NoiseSequence`와 같다 (mean, standard_deviation, minimum, maximum의 단위는 N·m).
"""
TorqueNoiseSource(; kwargs...) = NoiseFlowSource{MechanicalRotational}(NoiseSequence(; kwargs...))

"""
    ForceNoiseSource(; kwargs...)

Simscape Driveline Force Noise Source. 힘 F = n_k [N]를 가한다. 키워드는 `NoiseSequence`와 같다.
"""
ForceNoiseSource(; kwargs...) = NoiseFlowSource{MechanicalTranslational}(NoiseSequence(; kwargs...))

"""
    RotationalVelocityNoiseSource(; kwargs...)

Simscape Driveline Rotational Velocity Noise Source. ω_R − ω_C = n_k [rad/s]다. 키워드는 `NoiseSequence`와 같다.
"""
function RotationalVelocityNoiseSource(; kwargs...)
    return NoiseAcrossSource{MechanicalRotational}(NoiseSequence(; kwargs...))
end

"""
    TranslationalVelocityNoiseSource(; kwargs...)

Simscape Driveline Translational Velocity Noise Source. v_R − v_C = n_k [m/s]다. 키워드는 `NoiseSequence`와 같다.
"""
function TranslationalVelocityNoiseSource(; kwargs...)
    return NoiseAcrossSource{MechanicalTranslational}(NoiseSequence(; kwargs...))
end

const NoiseSource = Union{NoiseFlowSource, NoiseAcrossSource}

port_domains(::NoiseFlowSource{D}) where {D} = (D, D)
port_domains(::NoiseAcrossSource{D}) where {D} = (D, D)
component_internals(::NoiseAcrossSource) = 1
component_guards(::NoiseSource) = 1
guard_directions(::NoiseSource) = (1,)
initial_mode(::NoiseSource) = 0
next_mode(::NoiseSource, mode, guard) = mode + 1

@inline function guards!(values, component::NoiseSource, view, point, mode)
    # 다음 표본 시각 (k+1) T_s에서 0을 지난다.
    values[view.guards[1]] = point.t - (mode + 1) * component.sequence.sample_time_s
    return nothing
end

@inline function evaluate!(residual, jacobian, component::NoiseFlowSource, view, point, mode)
    return evaluate_through_source!(residual, view, -noise_value(component.sequence, mode))
end

@inline function evaluate!(residual, jacobian, component::NoiseAcrossSource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, noise_value(component.sequence, mode))
end
