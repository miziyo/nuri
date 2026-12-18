# Driveline의 비선형·가변 스프링과 감쇠기 (회전, 병진) 방정식을 조립한다.
#
# 모든 부품은 두 포트 (회전: B, F / 병진: R, C)를 가진다. 상대 속도는 w = e₁ − e₂다.
# 부품이 전달하는 흐름량 q (토크 [N·m] 또는 힘 [N])는 포트 1에서 부품으로 들어가 포트 2로 나간다.
# 스프링은 변형 δ (dδ/dt = w)를 상태로 저장한다.

"""
    TabulatedSpring

특성 함수 q = f(δ)로 흐름량을 주는 스프링이다 (표 `TabulatedCurve` 또는 다항식 `PolynomialCurve`).
D는 `MechanicalRotational` 또는 `MechanicalTranslational`이다.
변형 δ를 상태로 두고 dδ/dt = e₁ − e₂다. 생성자는 `NonlinearRotationalSpring`, `NonlinearTranslationalSpring`이다.
"""
struct TabulatedSpring{D<:Domain, C} <: Component
    curve::C
    initial_deformation::Float64
end

# 표 기본값의 변형·속도 점 (원점은 생성자가 넣는다).
const NONLINEAR_DEFAULT_BREAKPOINTS = [-1.0, -0.5, -0.3, -0.1, 0.1, 0.3, 0.5, 1.0]
const NONLINEAR_DEFAULT_VALUES = [-10.0, -4.0, -2.0, -0.5, 0.5, 2.0, 4.0, 10.0]

"""
    NonlinearRotationalSpring(; parameterization=:polynomial, coefficients=[1, 0, 0.1, 0, 0.01],
                              compression_coefficients=nothing, deformation_rad, torque_N_m,
                              extrapolation=:linear, initial_deformation_rad=0)

Simscape Driveline Nonlinear Rotational Spring. 비틀림 각 φ [rad]를 상태로 저장하고
dφ/dt = ω_B − ω_F [rad/s], 토크 τ = f(φ) [N·m]이다.
`:polynomial` (기본): f(φ) = Σ cᵢ φⁱ (φ ≥ 0), 압축 쪽 (φ < 0)은 −Σ c′ᵢ |φ|ⁱ. c′를 주지 않으면 c′ = c (대칭).
`:table`: 표 (φᵢ, τᵢ)의 구간 선형 함수 (기본 표 φ = [−1, −0.5, −0.3, −0.1, 0.1, 0.3, 0.5, 1],
τ = [−10, −4, −2, −0.5, 0.5, 2, 4, 10], 원점 추가).
"""
function NonlinearRotationalSpring(; parameterization=:polynomial, coefficients=[1.0, 0.0, 0.1, 0.0, 0.01],
                                   compression_coefficients=nothing, deformation_rad=NONLINEAR_DEFAULT_BREAKPOINTS,
                                   torque_N_m=NONLINEAR_DEFAULT_VALUES, extrapolation=:linear,
                                   initial_deformation_rad=0)
    curve = nonlinear_characteristic(parameterization, coefficients, compression_coefficients, deformation_rad,
        torque_N_m, extrapolation)
    initial_deformation_rad = finite_mechanical_parameter(initial_deformation_rad, :initial_deformation_rad)
    return TabulatedSpring{MechanicalRotational, typeof(curve)}(curve, initial_deformation_rad)
end

"""
    NonlinearTranslationalSpring(; parameterization=:polynomial, coefficients=[100, 0, 10, 0, 1],
                                 compression_coefficients=nothing, deformation_m, force_N, extrapolation=:linear,
                                 initial_deformation_m=0)

Simscape Driveline Nonlinear Translational Spring. 변형 x [m]를 상태로 저장하고
dx/dt = v_R − v_C [m/s], 힘 F = f(x) [N]이다. 식은 `NonlinearRotationalSpring`과 같다
(표 기본값은 x = [−1, …, 1] m, F = 100 × [−10, …, 10] N).
"""
function NonlinearTranslationalSpring(; parameterization=:polynomial, coefficients=[100.0, 0.0, 10.0, 0.0, 1.0],
                                      compression_coefficients=nothing, deformation_m=NONLINEAR_DEFAULT_BREAKPOINTS,
                                      force_N=100 .* NONLINEAR_DEFAULT_VALUES, extrapolation=:linear,
                                      initial_deformation_m=0)
    curve = nonlinear_characteristic(parameterization, coefficients, compression_coefficients, deformation_m,
        force_N, extrapolation)
    initial_deformation_m = finite_mechanical_parameter(initial_deformation_m, :initial_deformation_m)
    return TabulatedSpring{MechanicalTranslational, typeof(curve)}(curve, initial_deformation_m)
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

특성 함수 q = f(w)로 흐름량을 주는 감쇠기다 (표 또는 다항식). w = e₁ − e₂는 상대 속도다.
생성자는 `NonlinearRotationalDamper`, `NonlinearTranslationalDamper`이다.
"""
struct TabulatedDamper{D<:Domain, C} <: Component
    curve::C
end

"""
    NonlinearRotationalDamper(; parameterization=:polynomial, coefficients=[1e-4, 0, 1e-5, 0, 1e-6],
                              negative_coefficients=nothing, velocity_rad_s, torque_N_m, extrapolation=:linear)

Simscape Driveline Nonlinear Rotational Damper. 토크 τ = f(ω) [N·m], ω = ω_B − ω_F [rad/s]다.
`:polynomial` (기본): f(ω) = Σ cᵢ ωⁱ (ω ≥ 0), −Σ c′ᵢ |ω|ⁱ (ω < 0, 주지 않으면 c′ = c).
`:table`: 기본 표 ω = [−1, …, 1], τ = 1e-5 × [−10, …, 10] (원점 추가).
"""
function NonlinearRotationalDamper(; parameterization=:polynomial, coefficients=[1e-4, 0.0, 1e-5, 0.0, 1e-6],
                                   negative_coefficients=nothing, velocity_rad_s=NONLINEAR_DEFAULT_BREAKPOINTS,
                                   torque_N_m=1e-5 .* NONLINEAR_DEFAULT_VALUES, extrapolation=:linear)
    curve = nonlinear_characteristic(parameterization, coefficients, negative_coefficients, velocity_rad_s,
        torque_N_m, extrapolation)
    return TabulatedDamper{MechanicalRotational, typeof(curve)}(curve)
end

"""
    NonlinearTranslationalDamper(; parameterization=:polynomial, coefficients=[10, 0, 1, 0, 0.1],
                                 negative_coefficients=nothing, velocity_m_s, force_N, extrapolation=:linear)

Simscape Driveline Nonlinear Translational Damper. 힘 F = f(v) [N], v = v_R − v_C [m/s]다.
식은 `NonlinearRotationalDamper`와 같다 (표 기본값 F = 10 × [−10, …, 10] N).
"""
function NonlinearTranslationalDamper(; parameterization=:polynomial, coefficients=[10.0, 0.0, 1.0, 0.0, 0.1],
                                      negative_coefficients=nothing, velocity_m_s=NONLINEAR_DEFAULT_BREAKPOINTS,
                                      force_N=10 .* NONLINEAR_DEFAULT_VALUES, extrapolation=:linear)
    curve = nonlinear_characteristic(parameterization, coefficients, negative_coefficients, velocity_m_s, force_N,
        extrapolation)
    return TabulatedDamper{MechanicalTranslational, typeof(curve)}(curve)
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
