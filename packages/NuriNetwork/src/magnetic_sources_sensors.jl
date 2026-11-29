# 자기 회로의 기자력과 자속을 지정하거나 측정한다.

"""
    MMFSource(; mmf_A=1)

포트 N과 S 사이에 mmf_N − mmf_S = mmf_A [A]를 건다.
N에서 S로 흐르는 자속 φ [Wb]는 내부 미지수다.
"""
struct MMFSource <: Component
    mmf_A::Float64

    function MMFSource(; mmf_A=1)
        return new(finite_magnetic_parameter(mmf_A, "mmf_A (mmf0) [A]"))
    end
end

port_domains(::MMFSource) = (Magnetic, Magnetic)
component_internals(::MMFSource) = 1

@inline function evaluate!(residual, jacobian, component::MMFSource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, component.mmf_A)
end

"""
    ControlledMMFSource()

포트 N과 S 사이에 mmf_N − mmf_S = u [A]를 건다. u는 입력 신호다.
N에서 S로 흐르는 자속 φ [Wb]는 내부 미지수다.
"""
struct ControlledMMFSource <: Component end

port_domains(::ControlledMMFSource) = (Magnetic, Magnetic)
component_internals(::ControlledMMFSource) = 1
component_inputs(::ControlledMMFSource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledMMFSource, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, input(point, view, 1))
end

"""
    FluxSource(; flux_Wb=1e-3)

포트 N에서 S로 흐르는 자속은 φ = −flux_Wb [Wb]다. 양의 설정값은 N 절점에 자속을 공급한다.
"""
struct FluxSource <: Component
    flux_Wb::Float64

    function FluxSource(; flux_Wb=1e-3)
        return new(finite_magnetic_parameter(flux_Wb, "flux_Wb (PHI) [Wb]"))
    end
end

port_domains(::FluxSource) = (Magnetic, Magnetic)

@inline function evaluate!(residual, jacobian, component::FluxSource, view, point, mode)
    return evaluate_through_source!(residual, view, -component.flux_Wb)
end

"""
    ControlledFluxSource()

포트 N에서 S로 흐르는 자속은 φ = −u [Wb]다. 양의 입력 u는 N 절점에 자속을 공급한다.
"""
struct ControlledFluxSource <: Component end

port_domains(::ControlledFluxSource) = (Magnetic, Magnetic)
component_inputs(::ControlledFluxSource) = 1

@inline function evaluate!(residual, jacobian, ::ControlledFluxSource, view, point, mode)
    return evaluate_through_source!(residual, view, -input(point, view, 1))
end

"""
    FluxSensor()

직렬로 연결한다. mmf_N − mmf_S = 0 [A]이고 출력 y₁ = φ [Wb]는 N에서 S로 흐르는 자속이다.
"""
struct FluxSensor <: Component end

port_domains(::FluxSensor) = (Magnetic, Magnetic)
component_internals(::FluxSensor) = 1
component_outputs(::FluxSensor) = 1

@inline function evaluate!(residual, jacobian, ::FluxSensor, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

@inline function component_outputs!(y, ::FluxSensor, view, point, mode)
    y[view.outputs[1]] = internal(point, view, 1)
    return nothing
end

"""
    MMFSensor()

센서 자속은 0 [Wb]이고 출력은 기자력 차 y₁ = mmf_N − mmf_S [A]다.
"""
struct MMFSensor <: Component end

port_domains(::MMFSensor) = (Magnetic, Magnetic)
component_outputs(::MMFSensor) = 1
evaluate!(residual, jacobian, ::MMFSensor, view, point, mode) = nothing

@inline function component_outputs!(y, ::MMFSensor, view, point, mode)
    y[view.outputs[1]] = across_difference(point, view)
    return nothing
end
