# 작업 311b: Solenoid.
#
# 식 출처는 MathWorks 문서 (solenoid)다. 인덕턴스 L(x) = 1/(α + β x)를 두 힘-행정 측정점에서 맞추고, 자속 쇄교 Ψ = L i를
# 상태로 둔다.

"""
    solenoid_inductance_constants(forces_N, strokes_m, current_A)

정격 전류 i₀에서 두 점 (X₁, F₁), (X₂, F₂)를 지나는 힘 F = ½ i₀² β/(α + β X)²의 (α, β)를 구한다 (r = √(F₁/F₂)):

    β = i₀² (1 − r)²/(2 F₁ (X₁ − X₂)²),   α = β (r X₁ − X₂)/(1 − r)

X₂/X₁ > r이어야 α > 0이다.
"""
function solenoid_inductance_constants(forces_N, strokes_m, current_A)
    force_1 = ee_positive_parameter(forces_N[1], :forces_N)
    force_2 = ee_positive_parameter(forces_N[2], :forces_N)
    stroke_1 = ee_positive_parameter(strokes_m[1], :strokes_m)
    stroke_2 = ee_positive_parameter(strokes_m[2], :strokes_m)
    ratio = sqrt(force_1 / force_2)
    if stroke_2 / stroke_1 <= ratio
        throw(ArgumentError("solenoid data needs X2/X1 > sqrt(F1/F2)"))
    end
    beta = current_A^2 * (1 - ratio)^2 / (2 * force_1 * (stroke_1 - stroke_2)^2)
    alpha = beta * (ratio * stroke_1 - stroke_2) / (1 - ratio)
    return alpha, beta
end

"""
    Solenoid(; direction=:towards, forces_N=[7.5, 0.75], strokes_m=[1e-3, 5e-3], rated_voltage_V=50,
             rated_current_A=0.05, spring_constant_N_m=200, spring_zero_stroke_m=5e-3, damping_N_s_m=1,
             plunger_mass_kg=0.05, maximum_stroke_m=Inf, contact_stiffness_N_m=1e6, contact_damping_N_s_m=500,
             initial_stroke_m=5e-3, initial_current_A=0, frozen_stop_inductance=true)

Solenoid다. 포트 (+, −, C, R). 상태 Ψ (자속 쇄교), x (행정), 질량이 있으면 u = dx/dt. R 저항 = V_dc/I_dc,
L(x) = 1/(α + β x) (`solenoid_inductance_constants`):

    i = Ψ (α + β x),   dΨ/dt = v₊ − v₋ − R i,   F_e = ½ i² dL/dx = −½ β Ψ²
    m du/dt = F_e − λ u − k (x − x_s) + F_c + f,   dx/dt = s (v_R − v_C)  (질량 0이면 f = −(F_e − λ u − k (x − x_s) + F_c))

f는 회로망이 행정 방향으로 미는 힘이고, R 포트 흐름은 s f다. s = +1 (`:towards`, 여자 때 R이 C로 다가감)이면
x = x₀ + (위치_R − 위치_C), s = −1 (`:away`)이면 반대다. 멈춤 힘 F_c는 x < 0이면 −k_c x − λ_c u, x > x_max이면
−k_c (x − x_max) − λ_c u다 (문서가 식을 쓰지 않아 가정). 열 포트는 없다.

`frozen_stop_inductance=true` (기본, Simscape, docs/problems/173 20번)면 첫 상태는 전류 i이고 x_c = max(x, 0)에서
L = L(x_c), L' = dL/dx(x_c) = −β L²를 쓴다: L di/dt = v₊ − v₋ − R i − i L' u, F_e = ½ i² L'.
x ≥ 0에서는 위 자속 식과 같고, 멈춤 안 (x < 0)에서 L과 L'를 x = 0 값으로 둔다 (운동 기전력 i L' u는 남는다).
`false`면 예전 식 (상태 Ψ, 음수 간격도 그대로)이다.
"""
struct Solenoid <: Component
    direction_sign::Float64
    alpha::Float64
    beta::Float64
    resistance_Ohm::Float64
    spring_constant_N_m::Float64
    spring_zero_stroke_m::Float64
    damping_N_s_m::Float64
    plunger_mass_kg::Float64
    maximum_stroke_m::Float64
    contact_stiffness_N_m::Float64
    contact_damping_N_s_m::Float64
    initial_stroke_m::Float64
    initial_current_A::Float64
    frozen_stop_inductance::Bool
end

function Solenoid(; direction=:towards, forces_N=[7.5, 0.75], strokes_m=[1e-3, 5e-3], rated_voltage_V=50,
                  rated_current_A=0.05, spring_constant_N_m=200, spring_zero_stroke_m=5e-3, damping_N_s_m=1,
                  plunger_mass_kg=0.05, maximum_stroke_m=Inf, contact_stiffness_N_m=1e6, contact_damping_N_s_m=500,
                  initial_stroke_m=5e-3, initial_current_A=0, frozen_stop_inductance=true)
    if direction === :towards
        direction_sign = 1.0
    elseif direction === :away
        direction_sign = -1.0
    else
        throw(ArgumentError("direction must be :towards or :away"))
    end
    current = ee_positive_parameter(rated_current_A, :rated_current_A)
    alpha, beta = solenoid_inductance_constants(forces_N, strokes_m, current)
    if maximum_stroke_m <= 0
        throw(ArgumentError("maximum_stroke_m must be positive"))
    end
    return Solenoid(direction_sign, alpha, beta, ee_positive_parameter(rated_voltage_V, :rated_voltage_V) / current,
        ee_nonnegative_parameter(spring_constant_N_m, :spring_constant_N_m),
        finite_electrical_parameter(spring_zero_stroke_m, :spring_zero_stroke_m),
        ee_nonnegative_parameter(damping_N_s_m, :damping_N_s_m),
        ee_nonnegative_parameter(plunger_mass_kg, :plunger_mass_kg), Float64(maximum_stroke_m),
        ee_nonnegative_parameter(contact_stiffness_N_m, :contact_stiffness_N_m),
        ee_nonnegative_parameter(contact_damping_N_s_m, :contact_damping_N_s_m),
        ee_nonnegative_parameter(initial_stroke_m, :initial_stroke_m),
        finite_electrical_parameter(initial_current_A, :initial_current_A), Bool(frozen_stop_inductance))
end

port_domains(::Solenoid) = (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
component_states(solenoid::Solenoid) = solenoid.plunger_mass_kg > 0 ? 3 : 2
component_internals(solenoid::Solenoid) = solenoid.plunger_mass_kg > 0 ? 1 : 0
is_linear(solenoid::Solenoid) = solenoid.plunger_mass_kg > 0

function initial_states(solenoid::Solenoid)
    if solenoid.frozen_stop_inductance
        flux = solenoid.initial_current_A
    else
        flux = solenoid.initial_current_A / (solenoid.alpha + solenoid.beta * solenoid.initial_stroke_m)
    end
    if solenoid.plunger_mass_kg > 0
        return [flux, solenoid.initial_stroke_m, 0.0]
    end
    return [flux, solenoid.initial_stroke_m]
end

"""
    solenoid_plunger_force_N(solenoid, flux, stroke_m, velocity_m_s)

행정 방향의 내부 힘 G = F_e − λ u − k (x − x_s) + F_c와 ∂G/∂u를 돌려준다.
"""
function solenoid_plunger_force_N(solenoid::Solenoid, flux, stroke_m, velocity_m_s)
    if solenoid.frozen_stop_inductance
        # 첫 상태가 전류다: F_e = ½ i² L'(x_c).
        electric_N = 0.5 * flux^2 * solenoid_inductance_slope_H_m(solenoid, stroke_m)
    else
        electric_N = -0.5 * solenoid.beta * flux^2
    end
    force = electric_N - solenoid.damping_N_s_m * velocity_m_s -
        solenoid.spring_constant_N_m * (stroke_m - solenoid.spring_zero_stroke_m)
    rate = -solenoid.damping_N_s_m
    if stroke_m < 0
        force += -solenoid.contact_stiffness_N_m * stroke_m - solenoid.contact_damping_N_s_m * velocity_m_s
        rate -= solenoid.contact_damping_N_s_m
    elseif stroke_m > solenoid.maximum_stroke_m
        force += -solenoid.contact_stiffness_N_m * (stroke_m - solenoid.maximum_stroke_m) -
            solenoid.contact_damping_N_s_m * velocity_m_s
        rate -= solenoid.contact_damping_N_s_m
    end
    return force, rate
end

# L(x_c)의 역수와 기울기 L'(x_c) = −β L² (x_c = max(x, 0)).
solenoid_inverse_inductance(solenoid::Solenoid, stroke_m) = solenoid.alpha + solenoid.beta * max(stroke_m, 0.0)
solenoid_inductance_slope_H_m(solenoid::Solenoid, stroke_m) =
    -solenoid.beta / solenoid_inverse_inductance(solenoid, stroke_m)^2

function solenoid_current_A(solenoid::Solenoid, flux, stroke_m)
    if solenoid.frozen_stop_inductance
        return flux
    end
    return flux * (solenoid.alpha + solenoid.beta * stroke_m)
end

@inline function evaluate!(residual, jacobian, solenoid::Solenoid, view, point, mode)
    flux = state(point, view, 1)
    stroke_m = state(point, view, 2)
    current_A = solenoid_current_A(solenoid, flux, stroke_m)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    s = solenoid.direction_sign
    if solenoid.plunger_mass_kg > 0
        force_N = internal(point, view, 1)
        add_flow!(residual, view, 4, s * force_N)
        add_flow!(residual, view, 3, -s * force_N)
        stamp_internal_flow!(jacobian, view, 4, 3, 1, s)
        relative = across(point, view, 4) - across(point, view, 3)
        add_equation!(residual, view, 1, s * relative - state(point, view, 3))
        add_jacobian!(jacobian, view.internals[1], port_node(view, 4), s)
        add_jacobian!(jacobian, view.internals[1], port_node(view, 3), -s)
        return nothing
    end
    velocity_m_s = s * (across(point, view, 4) - across(point, view, 3))
    force, rate = solenoid_plunger_force_N(solenoid, flux, stroke_m, velocity_m_s)
    # 질량이 없으면 회로망 힘 f = −G, R 흐름 s f.
    add_flow!(residual, view, 4, -s * force)
    add_flow!(residual, view, 3, s * force)
    stamp_conductance!(jacobian, view, 4, 3, -rate)
    return nothing
end

@inline function state_derivatives!(dx, solenoid::Solenoid, view, point, mode)
    flux = state(point, view, 1)
    stroke_m = state(point, view, 2)
    current_A = solenoid_current_A(solenoid, flux, stroke_m)
    voltage_V = across(point, view, 1) - across(point, view, 2) - solenoid.resistance_Ohm * current_A
    if solenoid.frozen_stop_inductance
        if solenoid.plunger_mass_kg > 0
            stroke_rate = state(point, view, 3)
        else
            stroke_rate = solenoid.direction_sign * (across(point, view, 4) - across(point, view, 3))
        end
        voltage_V -= current_A * solenoid_inductance_slope_H_m(solenoid, stroke_m) * stroke_rate
        voltage_V *= solenoid_inverse_inductance(solenoid, stroke_m)
    end
    dx[view.states[1]] = voltage_V
    if solenoid.plunger_mass_kg > 0
        velocity_m_s = state(point, view, 3)
        force, _ = solenoid_plunger_force_N(solenoid, flux, stroke_m, velocity_m_s)
        dx[view.states[2]] = velocity_m_s
        dx[view.states[3]] = (force + internal(point, view, 1)) / solenoid.plunger_mass_kg
        return nothing
    end
    dx[view.states[2]] = solenoid.direction_sign * (across(point, view, 4) - across(point, view, 3))
    return nothing
end
