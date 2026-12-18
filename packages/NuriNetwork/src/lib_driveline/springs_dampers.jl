# Driveline의 비선형·가변 스프링과 감쇠기 (회전, 병진) 방정식을 조립한다.
#
# 모든 부품은 두 포트 (회전: B, F / 병진: R, C)를 가진다. 상대 속도는 w = e₁ − e₂다.
# 부품이 전달하는 흐름량 q (토크 [N·m] 또는 힘 [N])는 포트 1에서 부품으로 들어가 포트 2로 나간다.
# 스프링은 변형 δ (dδ/dt = w)를 상태로 저장한다.

"""
    TabulatedSpring

표 함수 q = f(δ)로 흐름량을 주는 스프링이다. D는 `MechanicalRotational` 또는 `MechanicalTranslational`이다.
변형 δ를 상태로 두고 dδ/dt = e₁ − e₂다. 생성자는 `NonlinearRotationalSpring`, `NonlinearTranslationalSpring`이다.
"""
struct TabulatedSpring{D<:Domain} <: Component
    curve::TabulatedCurve
    initial_deformation::Float64
end

"""
    NonlinearRotationalSpring(; deformation_rad=[-1, 0, 1], torque_N_m=[-10, 0, 10],
                              extrapolation=:linear, initial_deformation_rad=0)

Simscape Driveline Nonlinear Rotational Spring. 비틀림 각 φ [rad]를 상태로 저장하고
dφ/dt = ω_B − ω_F [rad/s], 토크 τ = f(φ) [N·m]이다. f는 표 (φᵢ, τᵢ)의 구간 선형 함수다.
"""
function NonlinearRotationalSpring(; deformation_rad=[-1.0, 0.0, 1.0], torque_N_m=[-10.0, 0.0, 10.0],
                                   extrapolation=:linear, initial_deformation_rad=0)
    curve = TabulatedCurve(deformation_rad, torque_N_m; extrapolation=extrapolation)
    initial_deformation_rad = finite_mechanical_parameter(initial_deformation_rad, :initial_deformation_rad)
    return TabulatedSpring{MechanicalRotational}(curve, initial_deformation_rad)
end

"""
    NonlinearTranslationalSpring(; deformation_m=[-0.1, 0, 0.1], force_N=[-100, 0, 100],
                                 extrapolation=:linear, initial_deformation_m=0)

Simscape Driveline Nonlinear Translational Spring. 변형 x [m]를 상태로 저장하고
dx/dt = v_R − v_C [m/s], 힘 F = f(x) [N]이다. f는 표 (xᵢ, Fᵢ)의 구간 선형 함수다.
"""
function NonlinearTranslationalSpring(; deformation_m=[-0.1, 0.0, 0.1], force_N=[-100.0, 0.0, 100.0],
                                      extrapolation=:linear, initial_deformation_m=0)
    curve = TabulatedCurve(deformation_m, force_N; extrapolation=extrapolation)
    initial_deformation_m = finite_mechanical_parameter(initial_deformation_m, :initial_deformation_m)
    return TabulatedSpring{MechanicalTranslational}(curve, initial_deformation_m)
end

port_domains(::TabulatedSpring{D}) where {D} = (D, D)
component_states(::TabulatedSpring) = 1
initial_states(component::TabulatedSpring) = [component.initial_deformation]

@inline function evaluate!(residual, jacobian, component::TabulatedSpring, view, point, mode)
    # 흐름량 q = f(δ)는 상태로만 정해지므로 ∂q/∂z = 0이다.
    flow = curve_value(component.curve, state(point, view, 1))
    return evaluate_dissipator!(residual, jacobian, view, point, 0.0, flow)
end

@inline function state_derivatives!(dx, ::TabulatedSpring, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

"""
    TabulatedDamper

표 함수 q = f(w)로 흐름량을 주는 감쇠기다. w = e₁ − e₂는 상대 속도다.
생성자는 `NonlinearRotationalDamper`, `NonlinearTranslationalDamper`이다.
"""
struct TabulatedDamper{D<:Domain} <: Component
    curve::TabulatedCurve
end

"""
    NonlinearRotationalDamper(; velocity_rad_s=[-1, 0, 1], torque_N_m=[-1, 0, 1], extrapolation=:linear)

Simscape Driveline Nonlinear Rotational Damper. 토크 τ = f(ω) [N·m], ω = ω_B − ω_F [rad/s]다.
f는 표 (ωᵢ, τᵢ)의 구간 선형 함수다.
"""
function NonlinearRotationalDamper(; velocity_rad_s=[-1.0, 0.0, 1.0], torque_N_m=[-1.0, 0.0, 1.0],
                                   extrapolation=:linear)
    curve = TabulatedCurve(velocity_rad_s, torque_N_m; extrapolation=extrapolation)
    return TabulatedDamper{MechanicalRotational}(curve)
end

"""
    NonlinearTranslationalDamper(; velocity_m_s=[-1, 0, 1], force_N=[-100, 0, 100], extrapolation=:linear)

Simscape Driveline Nonlinear Translational Damper. 힘 F = f(v) [N], v = v_R − v_C [m/s]다.
f는 표 (vᵢ, Fᵢ)의 구간 선형 함수다.
"""
function NonlinearTranslationalDamper(; velocity_m_s=[-1.0, 0.0, 1.0], force_N=[-100.0, 0.0, 100.0],
                                      extrapolation=:linear)
    curve = TabulatedCurve(velocity_m_s, force_N; extrapolation=extrapolation)
    return TabulatedDamper{MechanicalTranslational}(curve)
end

port_domains(::TabulatedDamper{D}) where {D} = (D, D)
is_linear(::TabulatedDamper) = false

@inline function evaluate!(residual, jacobian, component::TabulatedDamper, view, point, mode)
    velocity = across_difference(point, view)
    flow, slope = curve_value_slope(component.curve, velocity)
    # q = s w + (f(w) − s w). 기울기 s가 위치량 편미분이다.
    offset = flow - slope * velocity
    return evaluate_dissipator!(residual, jacobian, view, point, slope, offset)
end

"""
    VariableSpring

입력 강성 u₁으로 q = K δ를 주는 스프링이다. K = max(u₁, K_min)이다.
생성자는 `VariableRotationalSpring`, `VariableTranslationalSpring`이다.
"""
struct VariableSpring{D<:Domain} <: Component
    minimum_stiffness::Float64
    initial_deformation::Float64
end

"""
    VariableRotationalSpring(; minimum_stiffness_N_m_rad=0, initial_deformation_rad=0)

Simscape Driveline Variable Rotational Spring. 입력 K [N·m/rad]로 τ = max(K, K_min) φ [N·m]이고
dφ/dt = ω_B − ω_F [rad/s]다. K_min은 0 이상이다.
"""
function VariableRotationalSpring(; minimum_stiffness_N_m_rad=0, initial_deformation_rad=0)
    minimum_stiffness_N_m_rad = finite_mechanical_parameter(minimum_stiffness_N_m_rad, :minimum_stiffness_N_m_rad)
    if minimum_stiffness_N_m_rad < 0
        throw(ArgumentError("minimum_stiffness_N_m_rad must be nonnegative"))
    end
    initial_deformation_rad = finite_mechanical_parameter(initial_deformation_rad, :initial_deformation_rad)
    return VariableSpring{MechanicalRotational}(minimum_stiffness_N_m_rad, initial_deformation_rad)
end

"""
    VariableTranslationalSpring(; minimum_stiffness_N_m=0, initial_deformation_m=0)

Simscape Driveline Variable Translational Spring. 입력 K [N/m]로 F = max(K, K_min) x [N]이고
dx/dt = v_R − v_C [m/s]다. K_min은 0 이상이다.
"""
function VariableTranslationalSpring(; minimum_stiffness_N_m=0, initial_deformation_m=0)
    minimum_stiffness_N_m = finite_mechanical_parameter(minimum_stiffness_N_m, :minimum_stiffness_N_m)
    if minimum_stiffness_N_m < 0
        throw(ArgumentError("minimum_stiffness_N_m must be nonnegative"))
    end
    initial_deformation_m = finite_mechanical_parameter(initial_deformation_m, :initial_deformation_m)
    return VariableSpring{MechanicalTranslational}(minimum_stiffness_N_m, initial_deformation_m)
end

port_domains(::VariableSpring{D}) where {D} = (D, D)
component_states(::VariableSpring) = 1
component_inputs(::VariableSpring) = 1
initial_states(component::VariableSpring) = [component.initial_deformation]

@inline function evaluate!(residual, jacobian, component::VariableSpring, view, point, mode)
    # 입력 강성은 아래에서 K_min으로 자른다.
    stiffness = max(input(point, view, 1), component.minimum_stiffness)
    flow = stiffness * state(point, view, 1)
    return evaluate_dissipator!(residual, jacobian, view, point, 0.0, flow)
end

@inline function state_derivatives!(dx, ::VariableSpring, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

"""
    VariableDamper

입력 감쇠 계수 u₁으로 q = D w를 주는 감쇠기다. D = max(u₁, D_min)이다.
생성자는 `VariableRotationalDamper`, `VariableTranslationalDamper`이다.
"""
struct VariableDamper{D<:Domain} <: Component
    minimum_damping::Float64
end

"""
    VariableRotationalDamper(; minimum_damping_N_m_s_rad=0)

Simscape Driveline Variable Rotational Damper. 입력 D [N·m·s/rad]로 τ = max(D, D_min) ω [N·m],
ω = ω_B − ω_F [rad/s]다. D_min은 0 이상이다.
"""
function VariableRotationalDamper(; minimum_damping_N_m_s_rad=0)
    minimum_damping_N_m_s_rad = finite_mechanical_parameter(minimum_damping_N_m_s_rad, :minimum_damping_N_m_s_rad)
    if minimum_damping_N_m_s_rad < 0
        throw(ArgumentError("minimum_damping_N_m_s_rad must be nonnegative"))
    end
    return VariableDamper{MechanicalRotational}(minimum_damping_N_m_s_rad)
end

"""
    VariableTranslationalDamper(; minimum_damping_N_s_m=0)

Simscape Driveline Variable Translational Damper. 입력 D [N·s/m]로 F = max(D, D_min) v [N],
v = v_R − v_C [m/s]다. D_min은 0 이상이다.
"""
function VariableTranslationalDamper(; minimum_damping_N_s_m=0)
    minimum_damping_N_s_m = finite_mechanical_parameter(minimum_damping_N_s_m, :minimum_damping_N_s_m)
    if minimum_damping_N_s_m < 0
        throw(ArgumentError("minimum_damping_N_s_m must be nonnegative"))
    end
    return VariableDamper{MechanicalTranslational}(minimum_damping_N_s_m)
end

port_domains(::VariableDamper{D}) where {D} = (D, D)
component_inputs(::VariableDamper) = 1
is_linear(::VariableDamper) = false

@inline function evaluate!(residual, jacobian, component::VariableDamper, view, point, mode)
    damping = max(input(point, view, 1), component.minimum_damping)
    return evaluate_dissipator!(residual, jacobian, view, point, damping)
end
