# 공칭 용량으로 누설 계수를 한 번만 정한다. 실제 용량은 0을 지나 음수까지 갈 수 있다.
struct VariableDisplacementMachineIL{P} <: Component
    nominal::FixedDisplacementMachineIL{P}
end

function VariableDisplacementMachineIL{P}(; nominal_displacement_m3_rad=DEFAULT_MACHINE_DISPLACEMENT_M3_RAD,
        nominal_speed_rad_s=1800 * RPM_TO_RAD_S, nominal_pressure_Pa=10e6,
        volumetric_efficiency=0.92, mechanical_efficiency=0.88, no_load_torque_N_m=0) where {P}
    nominal = FixedDisplacementMachineIL{P}(; displacement_m3_rad=nominal_displacement_m3_rad,
        nominal_speed_rad_s, nominal_pressure_Pa, volumetric_efficiency, mechanical_efficiency, no_load_torque_N_m)
    return VariableDisplacementMachineIL{P}(nominal)
end

"""
    VariableDisplacementPumpIL(; nominal_displacement_m3_rad=30e-6/(2π), ...)

등온 액체 가변 용량 펌프의 해석 손실 모델. 포트 (A, B, R, C), 입력 D [m³/rad].
Δp = p_B − p_A, ω = ω_R − ω_C, ṁ_A = ρ̄(Dω − KΔp), τ_R = DΔp + τ_fr.
누설 계수 K는 공칭값으로 정하고 압력 마찰은 |Δp D/D_nom|에 비례한다.
"""
const VariableDisplacementPumpIL = VariableDisplacementMachineIL{true}

"""
    VariableDisplacementMotorIL(; nominal_displacement_m3_rad=30e-6/(2π), ...)

등온 액체 가변 용량 모터의 해석 손실 모델. 포트 (A, B, R, C), 입력 D [m³/rad].
Δp = p_A − p_B, ω = ω_R − ω_C, ṁ_A = ρ̄(Dω + KΔp), τ_R = −DΔp + τ_fr.
"""
const VariableDisplacementMotorIL = VariableDisplacementMachineIL{false}

port_domains(component::VariableDisplacementMachineIL) = port_domains(component.nominal)
component_inputs(::VariableDisplacementMachineIL) = 1
is_linear(::VariableDisplacementMachineIL) = false

function with_domain_parameters(component::VariableDisplacementMachineIL{P}, parameters) where {P}
    return VariableDisplacementMachineIL{P}(with_domain_parameters(component.nominal, parameters))
end

@inline function evaluate!(residual, jacobian, component::VariableDisplacementMachineIL, view, point, mode)
    displacement = input(point, view, 1)
    ratio = displacement / component.nominal.displacement_m3_rad
    return evaluate_machine!(residual, jacobian, component.nominal, view, point, displacement, ratio)
end

const VARIABLE_IL_MACHINE_KEYS = (displacement_nominal=:nominal_displacement_m3_rad,
    omega_nominal=:nominal_speed_rad_s, p_nominal=:nominal_pressure_Pa,
    vol_eff_nominal=:volumetric_efficiency, mech_eff_nominal=:mechanical_efficiency,
    no_load_torque=:no_load_torque_N_m)
register_network_component!("variable_displacement_pump_il", VariableDisplacementPumpIL, VARIABLE_IL_MACHINE_KEYS)
register_network_component!("variable_displacement_motor_il", VariableDisplacementMotorIL, VARIABLE_IL_MACHINE_KEYS)
