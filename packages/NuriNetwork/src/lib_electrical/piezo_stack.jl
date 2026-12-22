# 작업 310z: Piezo Stack.
#
# 식 출처는 MathWorks 문서 (piezostack)다. 1차원 압전 구성식 S = s^E T + d E, D = d T + ε^T E를 층 N개 적층으로 묶어
# 집중 정수 (힘 계수 α, 단락 강성 k, 고정 용량 C_S)로 바꾼다.

"""
    piezo_stack_coefficients(; parameterization=:datasheet, area_m2=100e-6, free_displacement_m=0.038e-3,
                             blocking_force_N=3800, test_voltage_V=120, capacitance_F=13e-6,
                             layer_thickness_m=0.3e-3, layers=50, charge_constant_m_V=500e-12,
                             permittivity_F_m=2.1240e-8, compliance_m2_N=19e-12)

집중 계수 (α [N/V], k [N/m], C_S [F])를 구한다.

    재료 값:    L = N t,  k = A/(s L),  α = A d/(s t),  C_T = N ε A/t
    데이터시트: k = F_b/x₀,  α = F_b/V₀,  C_T = 주어진 용량 (응력 일정, 자유 용량으로 가정)
    공통:       C_S = C_T − α²/k (변형 일정 용량, 양수여야 한다)
"""
function piezo_stack_coefficients(; parameterization=:datasheet, area_m2=100e-6, free_displacement_m=0.038e-3,
                                  blocking_force_N=3800, test_voltage_V=120, capacitance_F=13e-6,
                                  layer_thickness_m=0.3e-3, layers=50, charge_constant_m_V=500e-12,
                                  permittivity_F_m=2.1240e-8, compliance_m2_N=19e-12)
    area = ee_positive_parameter(area_m2, :area_m2)
    if parameterization === :datasheet
        blocking = ee_positive_parameter(blocking_force_N, :blocking_force_N)
        stiffness = blocking / ee_positive_parameter(free_displacement_m, :free_displacement_m)
        force_factor = blocking / ee_positive_parameter(test_voltage_V, :test_voltage_V)
        free_capacitance = ee_positive_parameter(capacitance_F, :capacitance_F)
    elseif parameterization === :material
        thickness = ee_positive_parameter(layer_thickness_m, :layer_thickness_m)
        if layers < 1
            throw(ArgumentError("layers must be at least 1"))
        end
        compliance = ee_positive_parameter(compliance_m2_N, :compliance_m2_N)
        charge_constant = finite_electrical_parameter(charge_constant_m_V, :charge_constant_m_V)
        stiffness = area / (compliance * layers * thickness)
        force_factor = area * charge_constant / (compliance * thickness)
        free_capacitance = layers * ee_positive_parameter(permittivity_F_m, :permittivity_F_m) * area / thickness
    else
        throw(ArgumentError("parameterization must be :datasheet or :material"))
    end
    clamped_capacitance = free_capacitance - force_factor^2 / stiffness
    if clamped_capacitance <= 0
        throw(ArgumentError("piezo coupling too strong: clamped capacitance C_T - α²/k must be positive"))
    end
    return (force_factor_N_V=force_factor, stiffness_N_m=stiffness, clamped_capacitance_F=clamped_capacitance)
end

"""
    PiezoStackCore(force_factor_N_V, stiffness_N_m, clamped_capacitance_F, initial_voltage_V, initial_displacement_m)

압전 적층의 전기·기계 결합 핵심이다. 포트 (+, −, C, R). 상태 (v 전압, x = R − C 변위), 내부 미지수 i (+ → −):

    i = α (v_R − v_C) + C_S dv/dt,   dx/dt = v_R − v_C,   R 쪽 흐름 (부품이 R에서 받는 힘) = k x − α v

양 전압은 C에서 R로 양 변위를 만든다 (문서 부호).
"""
struct PiezoStackCore <: Component
    force_factor_N_V::Float64
    stiffness_N_m::Float64
    clamped_capacitance_F::Float64
    initial_voltage_V::Float64
    initial_displacement_m::Float64
end

port_domains(::PiezoStackCore) = (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
component_states(::PiezoStackCore) = 2
component_internals(::PiezoStackCore) = 1
initial_states(core::PiezoStackCore) = [core.initial_voltage_V, core.initial_displacement_m]

@inline function evaluate!(residual, jacobian, core::PiezoStackCore, view, point, mode)
    current_A = internal(point, view, 1)
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    add_equation!(residual, view, 1, across(point, view, 1) - across(point, view, 2) - state(point, view, 1))
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    force_N = core.stiffness_N_m * state(point, view, 2) - core.force_factor_N_V * state(point, view, 1)
    add_flow!(residual, view, 4, force_N)
    add_flow!(residual, view, 3, -force_N)
    return nothing
end

@inline function state_derivatives!(dx, core::PiezoStackCore, view, point, mode)
    velocity_m_s = across(point, view, 4) - across(point, view, 3)
    dx[view.states[1]] = (internal(point, view, 1) - core.force_factor_N_V * velocity_m_s) / core.clamped_capacitance_F
    dx[view.states[2]] = velocity_m_s
    return nothing
end

"""
    PiezoStack(; parameterization=:datasheet, area_m2=100e-6, free_displacement_m=0.038e-3, blocking_force_N=3800,
               test_voltage_V=120, capacitance_F=13e-6, layer_thickness_m=0.3e-3, layers=50,
               charge_constant_m_V=500e-12, permittivity_F_m=2.1240e-8, compliance_m2_N=19e-12,
               resonant_frequency_Hz=Inf, quality_factor=Inf, damping_N_s_m=0, effective_mass_kg=0,
               initial_voltage_V=0, initial_displacement_m=0)

Piezo Stack다. 포트 (+, −, C, R). 핵심 `PiezoStackCore` (계수는 `piezo_stack_coefficients`)에

    질량 M (R에): 공진 주파수 f_r가 유한하면 M = k/(2π f_r)², 아니면 effective_mass_kg
    감쇠 b (R–C): 품질 계수 Q_m이 유한하면 b = √(M k)/Q_m, 아니면 damping_N_s_m

을 붙인다 (0이면 붙이지 않는다). 히스테리시스는 없다.
"""
struct PiezoStack <: CompositeComponent
    core::PiezoStackCore
    mass_kg::Float64
    damping_N_s_m::Float64
end

function PiezoStack(; parameterization=:datasheet, area_m2=100e-6, free_displacement_m=0.038e-3,
                    blocking_force_N=3800, test_voltage_V=120, capacitance_F=13e-6, layer_thickness_m=0.3e-3,
                    layers=50, charge_constant_m_V=500e-12, permittivity_F_m=2.1240e-8, compliance_m2_N=19e-12,
                    resonant_frequency_Hz=Inf, quality_factor=Inf, damping_N_s_m=0, effective_mass_kg=0,
                    initial_voltage_V=0, initial_displacement_m=0)
    coefficients = piezo_stack_coefficients(; parameterization, area_m2, free_displacement_m, blocking_force_N,
        test_voltage_V, capacitance_F, layer_thickness_m, layers, charge_constant_m_V, permittivity_F_m,
        compliance_m2_N)
    stiffness = coefficients.stiffness_N_m
    if isfinite(resonant_frequency_Hz)
        mass = stiffness / (2pi * ee_positive_parameter(resonant_frequency_Hz, :resonant_frequency_Hz))^2
    else
        mass = ee_nonnegative_parameter(effective_mass_kg, :effective_mass_kg)
    end
    if isfinite(quality_factor)
        damping = sqrt(mass * stiffness) / ee_positive_parameter(quality_factor, :quality_factor)
    else
        damping = ee_nonnegative_parameter(damping_N_s_m, :damping_N_s_m)
    end
    core = PiezoStackCore(coefficients.force_factor_N_V, stiffness, coefficients.clamped_capacitance_F,
        finite_electrical_parameter(initial_voltage_V, :initial_voltage_V),
        finite_electrical_parameter(initial_displacement_m, :initial_displacement_m))
    return PiezoStack(core, mass, damping)
end

composite_port_domains(::PiezoStack) = (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)

function composite_parts(stack::PiezoStack)
    parts = Tuple{String, Component, Tuple}[("core", stack.core, (1, 2, 3, 4))]
    if stack.mass_kg > 0
        push!(parts, ("mass", Mass(; mass_kg=stack.mass_kg), (4,)))
    end
    if stack.damping_N_s_m > 0
        push!(parts, ("damper", TranslationalDamper(; damping_N_s_m=stack.damping_N_s_m), (4, 3)))
    end
    return parts
end
