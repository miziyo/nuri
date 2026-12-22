# 작업 310t: Variable Gap Capacitor.
#
# 식 출처는 MathWorks 문서 (variablegapcapacitor)다. 평행판 축전기의 간격이 기계 포트의 변위로 바뀐다.

const EE_VACUUM_PERMITTIVITY_F_M = 8.854187817e-12

"""
    VariableGapCapacitor(; plate_area_m2=1e-3, thickness_m=1e-4, dielectric=false, relative_permittivity=1,
                         youngs_modulus_Pa=0, initial_voltage_V=0)

간격이 바뀌는 평행판 축전기다. 포트 (+, −, R, C): 전기 두 개, 병진 기계 두 개 (R 따라 움직이는 판, C 바닥 판).
상태는 전하 Q [C]와 판 변위 x = ∫(v_R − v_C) dt [m] (처음 0), 내부 미지수는 전류 i (+ → −)다.

    C(x) = ε₀ ε A/(d + x),   v₊ − v₋ = Q/C(x),   dQ/dt = i
    F = C² V²/(2 A ε₀ ε) = Q²/(2 A ε₀ ε)   (정전 인력)
    F_def = E A x/d                         (유전체 탄성력)
    q = F + F_def                           (R → C로 흐르는 힘, 양수면 두 판을 당긴다)

`dielectric`이 false면 진공 (ε = 1, E = 0)이다. 간격 d + x가 0 이하가 되면 오류다.
"""
struct VariableGapCapacitor <: Component
    plate_area_m2::Float64
    thickness_m::Float64
    permittivity_F_m::Float64
    youngs_modulus_Pa::Float64
    initial_charge_C::Float64
end

function VariableGapCapacitor(; plate_area_m2=1e-3, thickness_m=1e-4, dielectric=false, relative_permittivity=1,
                              youngs_modulus_Pa=0, initial_voltage_V=0)
    area_m2 = ee_positive_parameter(plate_area_m2, :plate_area_m2)
    thickness_m = ee_positive_parameter(thickness_m, :thickness_m)
    if Bool(dielectric)
        permittivity_F_m = EE_VACUUM_PERMITTIVITY_F_M * ee_positive_parameter(relative_permittivity,
            :relative_permittivity)
        modulus_Pa = ee_nonnegative_parameter(youngs_modulus_Pa, :youngs_modulus_Pa)
    else
        permittivity_F_m = EE_VACUUM_PERMITTIVITY_F_M
        modulus_Pa = 0.0
    end
    initial_capacitance_F = permittivity_F_m * area_m2 / thickness_m
    initial_charge_C = initial_capacitance_F * finite_electrical_parameter(initial_voltage_V, :initial_voltage_V)
    return VariableGapCapacitor(area_m2, thickness_m, permittivity_F_m, modulus_Pa, initial_charge_C)
end

port_domains(::VariableGapCapacitor) = (Electrical, Electrical, MechanicalTranslational, MechanicalTranslational)
component_states(::VariableGapCapacitor) = 2
component_internals(::VariableGapCapacitor) = 1
initial_states(component::VariableGapCapacitor) = [component.initial_charge_C, 0.0]
has_state_dependent_coefficients(::VariableGapCapacitor) = true

"""
    variable_gap_capacitance_F(component::VariableGapCapacitor, displacement_m)

변위 x [m]에서 용량 C = ε₀ ε A/(d + x) [F]다. 간격이 0 이하면 `ConvergenceError`를 던진다 (적분기가 걸음을 줄인다).
"""
function variable_gap_capacitance_F(component::VariableGapCapacitor, displacement_m)
    gap_m = component.thickness_m + displacement_m
    if gap_m <= 0
        throw(NuriCore.ConvergenceError("variable gap capacitor: plate gap must stay positive"))
    end
    return component.permittivity_F_m * component.plate_area_m2 / gap_m
end

"""
    variable_gap_force_N(component::VariableGapCapacitor, charge_C, displacement_m)

R → C로 흐르는 힘 q = Q²/(2 A ε₀ ε) + E A x/d [N]다.
"""
function variable_gap_force_N(component::VariableGapCapacitor, charge_C, displacement_m)
    electrostatic_N = charge_C^2 / (2 * component.plate_area_m2 * component.permittivity_F_m)
    elastic_N = component.youngs_modulus_Pa * component.plate_area_m2 * displacement_m / component.thickness_m
    return electrostatic_N + elastic_N
end

@inline function evaluate!(residual, jacobian, component::VariableGapCapacitor, view, point, mode)
    charge_C = state(point, view, 1)
    displacement_m = state(point, view, 2)
    current_A = internal(point, view, 1)
    # 전기: 전류 i가 +에서 −로 흐르고, v₊ − v₋ − Q/C(x) = 0.
    add_flow!(residual, view, 1, current_A)
    add_flow!(residual, view, 2, -current_A)
    stamp_internal_flow!(jacobian, view, 1, 2, 1, 1.0)
    capacitance_F = variable_gap_capacitance_F(component, displacement_m)
    voltage_V = across(point, view, 1) - across(point, view, 2)
    add_equation!(residual, view, 1, voltage_V - charge_C / capacitance_F)
    stamp_across_difference!(jacobian, view, 1, 1, 2)
    # 기계: 힘 q가 R에서 C로 흐른다 (상태만의 함수).
    force_N = variable_gap_force_N(component, charge_C, displacement_m)
    add_flow!(residual, view, 3, force_N)
    add_flow!(residual, view, 4, -force_N)
    return nothing
end

@inline function state_derivatives!(dx, component::VariableGapCapacitor, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    dx[view.states[2]] = across(point, view, 3) - across(point, view, 4)
    return nothing
end
