# 작업 311a: Piezo Bender.
#
# 식 출처는 MathWorks 문서 (piezobender)다. 압전 보를 Euler-Bernoulli 유한 요소 N개로 나눈다. 마디마다 처짐 y와 회전 φ가
# 있고, 전압은 요소마다 같은 굽힘 모멘트 w d e₃₁ v를 만든다.

"""
    piezo_bender_material(; parameterization=:datasheet, length_m=3.175e-2, width_m=1.27e-2, thickness_m=5.08e-4,
                          capacitance_F=15e-9, rated_voltage_V=180, free_deflection_m=0.233e-3,
                          blocking_force_N=-0.414, young_modulus_Pa=1.36628e11, stress_coefficient_C_m2=7.5459,
                          permittivity_F_m=1.38965e-8)

재료 값 (E, e₃₁, ε)을 돌려준다. 데이터시트 값 (외팔보, 끝 R)에서

    e₃₁ = −2 L F_b/(3 d w V),   E = −4 F_b L³/(y_f d³ w),   ε = (d/(L w)) (C + (4/3) F_b y_f/V²)

이다. ε 식은 문서의 정방향 식 C = (ε + 12 e₃₁²/E) L w/d를 푼 것이다 (문서의 역산 식은 계수가 4로 적혀 있으나 기본 재료 값
ε = 1.38965e-8과 맞는 것은 4/3이다).
"""
function piezo_bender_material(; parameterization=:datasheet, length_m=3.175e-2, width_m=1.27e-2, thickness_m=5.08e-4,
                               capacitance_F=15e-9, rated_voltage_V=180, free_deflection_m=0.233e-3,
                               blocking_force_N=-0.414, young_modulus_Pa=1.36628e11, stress_coefficient_C_m2=7.5459,
                               permittivity_F_m=1.38965e-8)
    L = ee_positive_parameter(length_m, :length_m)
    width = ee_positive_parameter(width_m, :width_m)
    thickness = ee_positive_parameter(thickness_m, :thickness_m)
    if parameterization === :datasheet
        voltage = finite_electrical_parameter(rated_voltage_V, :rated_voltage_V)
        deflection = finite_electrical_parameter(free_deflection_m, :free_deflection_m)
        force = finite_electrical_parameter(blocking_force_N, :blocking_force_N)
        if voltage == 0 || deflection == 0 || force == 0
            throw(ArgumentError("rated voltage, free deflection and blocking force must be nonzero"))
        end
        if deflection * force >= 0
            throw(ArgumentError("free deflection and blocking force must have opposite signs"))
        end
        stress_coefficient = -2 * L * force / (3 * thickness * width * voltage)
        young_modulus = -4 * force * L^3 / (deflection * thickness^3 * width)
        permittivity = thickness / (L * width) *
            (ee_positive_parameter(capacitance_F, :capacitance_F) + 4 / 3 * force * deflection / voltage^2)
    elseif parameterization === :material
        young_modulus = ee_positive_parameter(young_modulus_Pa, :young_modulus_Pa)
        stress_coefficient = finite_electrical_parameter(stress_coefficient_C_m2, :stress_coefficient_C_m2)
        permittivity = ee_positive_parameter(permittivity_F_m, :permittivity_F_m)
    else
        throw(ArgumentError("parameterization must be :datasheet or :material"))
    end
    if permittivity <= 8.854187817e-12
        throw(ArgumentError("dielectric constant must exceed vacuum permittivity"))
    end
    return (young_modulus_Pa=young_modulus, stress_coefficient_C_m2=stress_coefficient, permittivity_F_m=permittivity)
end

"""
    PiezoBender(; elements=1, length_m=3.175e-2, width_m=1.27e-2, thickness_m=5.08e-4, parameterization=:datasheet,
                capacitance_F=15e-9, rated_voltage_V=180, free_deflection_m=0.233e-3, blocking_force_N=-0.414,
                young_modulus_Pa=1.36628e11, stress_coefficient_C_m2=7.5459, permittivity_F_m=1.38965e-8,
                inertia_parameterization=:datasheet, mass_kg=1.6e-3, natural_frequency_Hz=391,
                stiffness_damping_s=1e-5, mass_damping_1_s=0, initial_voltage_V=0, cantilever_constant=1.875)

Piezo Bender다. 포트 (+, −, Ctr, Cro, Rtr, Rro): 끝 C (x = 0)와 끝 R (x = L)의 병진 (y)·회전 (φ). 마디 자유도
q = [y₀, φ₀, …, y_N, φ_N], 요소 길이 l = L/N, I = w d³/12:

    M q̈ + (b_k K + b_m M) q̇ + K q = F + Γ v,   i = Γᵀ q̇ + C_S dv/dt,   C_S = ε w L/d

K는 EI/l³ 꼴 Euler-Bernoulli 요소 강성, M은 ρA l/420 꼴 일관 질량 (ρA = m/L)의 조립이다. Γ는 요소마다 φ 왼쪽 −w d e₃₁,
오른쪽 +w d e₃₁이다 (끝 모멘트 w d e₃₁ v). F는 포트가 주는 힘·토크다. 질량은 재료 값 m 또는 첫 고유 진동수
2π f₀ = λ² √(EI/(m L³))에서 구한다. λ = `cantilever_constant`는 기본 1.875 (외팔보 첫 모드, Simscape,
docs/problems/173 21번)이고 예전 값은 1.855다. 관성을 끈 준정적 모델은 없다.
"""
struct PiezoBender <: Component
    dofs::Int
    stiffness::Matrix{Float64}
    damping::Matrix{Float64}
    inverse_mass::Matrix{Float64}
    coupling_N_V::Vector{Float64}
    capacitance_F::Float64
    initial_voltage_V::Float64
end

function PiezoBender(; elements=1, length_m=3.175e-2, width_m=1.27e-2, thickness_m=5.08e-4,
                     parameterization=:datasheet, capacitance_F=15e-9, rated_voltage_V=180,
                     free_deflection_m=0.233e-3, blocking_force_N=-0.414, young_modulus_Pa=1.36628e11,
                     stress_coefficient_C_m2=7.5459, permittivity_F_m=1.38965e-8, inertia_parameterization=:datasheet,
                     mass_kg=1.6e-3, natural_frequency_Hz=391, stiffness_damping_s=1e-5, mass_damping_1_s=0,
                     initial_voltage_V=0, cantilever_constant=1.875)
    material = piezo_bender_material(; parameterization, length_m, width_m, thickness_m, capacitance_F,
        rated_voltage_V, free_deflection_m, blocking_force_N, young_modulus_Pa, stress_coefficient_C_m2,
        permittivity_F_m)
    if elements < 1
        throw(ArgumentError("elements must be at least 1"))
    end
    N = Int(elements)
    L = Float64(length_m)
    width = Float64(width_m)
    thickness = Float64(thickness_m)
    bending = material.young_modulus_Pa * width * thickness^3 / 12
    if inertia_parameterization === :datasheet
        omega = 2pi * ee_positive_parameter(natural_frequency_Hz, :natural_frequency_Hz)
        mass = ee_positive_parameter(cantilever_constant, :cantilever_constant)^4 * bending / (omega^2 * L^3)
    elseif inertia_parameterization === :material
        mass = ee_positive_parameter(mass_kg, :mass_kg)
    else
        throw(ArgumentError("inertia_parameterization must be :datasheet or :material"))
    end
    dofs = 2 * (N + 1)
    stiffness = zeros(dofs, dofs)
    mass_matrix = zeros(dofs, dofs)
    coupling = zeros(dofs)
    l = L / N
    element_stiffness = bending / l^3 * [12 6l -12 6l; 6l 4l^2 -6l 2l^2; -12 -6l 12 -6l; 6l 2l^2 -6l 4l^2]
    element_mass = mass / L * l / 420 *
        [156 22l 54 -13l; 22l 4l^2 13l -3l^2; 54 13l 156 -22l; -13l -3l^2 -22l 4l^2]
    moment = width * thickness * material.stress_coefficient_C_m2
    for element in 1:N
        first = 2 * (element - 1)
        stiffness[first + 1:first + 4, first + 1:first + 4] .+= element_stiffness
        mass_matrix[first + 1:first + 4, first + 1:first + 4] .+= element_mass
        coupling[first + 2] -= moment
        coupling[first + 4] += moment
    end
    damping = ee_nonnegative_parameter(stiffness_damping_s, :stiffness_damping_s) * stiffness +
        ee_nonnegative_parameter(mass_damping_1_s, :mass_damping_1_s) * mass_matrix
    capacitance = material.permittivity_F_m * width * L / thickness
    return PiezoBender(dofs, stiffness, damping, inv(mass_matrix), coupling, capacitance,
        finite_electrical_parameter(initial_voltage_V, :initial_voltage_V))
end

port_domains(::PiezoBender) = (Electrical, Electrical, MechanicalTranslational, MechanicalRotational,
    MechanicalTranslational, MechanicalRotational)
# 상태: 위치 q (dofs), 속도 q̇ (dofs), 전압 v. 내부 미지수: 포트 힘·토크 4개, 전류 1개.
component_states(bender::PiezoBender) = 2 * bender.dofs + 1
component_internals(::PiezoBender) = 5
initial_states(bender::PiezoBender) = [zeros(2 * bender.dofs); bender.initial_voltage_V]

# 포트 3~6이 잡는 자유도 번호: Ctr y₀, Cro φ₀, Rtr y_N, Rro φ_N.
piezo_bender_port_dof(bender::PiezoBender, port) = (1, 2, bender.dofs - 1, bender.dofs)[port - 2]

@inline function evaluate!(residual, jacobian, bender::PiezoBender, view, point, mode)
    for port in 3:6
        k = port - 2
        add_flow!(residual, view, port, internal(point, view, k))
        add_jacobian!(jacobian, port_node(view, port), view.internals[k], 1.0)
        velocity_state = bender.dofs + piezo_bender_port_dof(bender, port)
        add_equation!(residual, view, k, across(point, view, port) - state(point, view, velocity_state))
        add_jacobian!(jacobian, view.internals[k], port_node(view, port), 1.0)
    end
    current_A = internal(point, view, 5)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 5, 1.0)
    add_equation!(residual, view, 5,
        across(point, view, 1) - across(point, view, 2) - state(point, view, 2 * bender.dofs + 1))
    stamp_across_difference!(jacobian, view, 5, 1, 2)
    return nothing
end

@inline function state_derivatives!(dx, bender::PiezoBender, view, point, mode)
    n = bender.dofs
    voltage_V = state(point, view, 2 * n + 1)
    load = zeros(n)
    rate = 0.0
    for i in 1:n
        load[i] = bender.coupling_N_V[i] * voltage_V
        rate += bender.coupling_N_V[i] * state(point, view, n + i)
        for j in 1:n
            load[i] -= bender.stiffness[i, j] * state(point, view, j) + bender.damping[i, j] * state(point, view, n + j)
        end
    end
    for port in 3:6
        load[piezo_bender_port_dof(bender, port)] += internal(point, view, port - 2)
    end
    for i in 1:n
        dx[view.states[i]] = state(point, view, n + i)
        acceleration = 0.0
        for j in 1:n
            acceleration += bender.inverse_mass[i, j] * load[j]
        end
        dx[view.states[n + i]] = acceleration
    end
    dx[view.states[2 * n + 1]] = (internal(point, view, 5) - rate) / bender.capacitance_F
    return nothing
end
