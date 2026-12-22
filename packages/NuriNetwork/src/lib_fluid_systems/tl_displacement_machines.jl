# 열액체 고정·가변 용량 펌프와 모터 (Simscape Fluids Fixed-Displacement Pump (TL), Fixed-Displacement Motor (TL),
# Variable-Displacement Pump (TL), Variable-Displacement Motor (TL)).
# 질량 유량과 토크 식은 등온 액체 기계 (il_displacement_machines.jl, il_variable_displacement_machines.jl)와 같고,
# 해석 누설에 점성 배율 μ_nom/μ̄를 곱한다.
# 에너지 균형은 Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄ = 0이다. 포트 대류는 열액체 공통 식을 쓴다.
# 포트 순서는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다.
# 내부 미지수: (1) A로 들어가는 ṁ, (2) Φ_A, (3) Φ_B, (4) 부품 안 내부 에너지 u_I, (5) T_cA, (6) T_cB.

"""
    FixedDisplacementMachineTL

`FixedDisplacementPumpTL` (P = true)와 `FixedDisplacementMotorTL` (P = false)의 공통 타입이다.
"""
struct FixedDisplacementMachineTL{P} <: Component
    machine::FixedDisplacementMachineIL{P}
    nominal_viscosity_Pa_s::Float64
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function fixed_displacement_machine_tl(is_pump, nominal_viscosity_Pa_s, area_m2, keywords)
    machine = FixedDisplacementMachineIL{is_pump}(; keywords...)
    nominal_viscosity_Pa_s = positive_liquid_parameter(nominal_viscosity_Pa_s, :nominal_viscosity_Pa_s)
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    return FixedDisplacementMachineTL{is_pump}(machine, nominal_viscosity_Pa_s, area_m2, DEFAULT_THERMAL_LIQUID)
end

function FixedDisplacementMachineTL{true}(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, keywords...)
    return fixed_displacement_machine_tl(true, nominal_viscosity_Pa_s, area_m2, keywords)
end

function FixedDisplacementMachineTL{false}(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, keywords...)
    return fixed_displacement_machine_tl(false, nominal_viscosity_Pa_s, area_m2, keywords)
end

"""
    FixedDisplacementPumpTL(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, 나머지는 `FixedDisplacementPumpIL`과 같다)

열액체 고정 용량 펌프다. 포트는 (A, B, R, C)이고 Δp = p_B − p_A, ω = ω_R − ω_C다.
ρ̄는 두 포트 풍상 온도 T_cA, T_cB에서의 밀도 평균, ν̄는 같은 점의 동점성 계수 평균이고 μ̄ = ρ̄ ν̄다.

- 질량 유량과 토크: `displacement_machine_flows`와 같다. 해석 누설만 ṁ_leak = K_HP ρ̄ Δp/μ̄,
  K_HP = D ω_nom μ_nom (1 − η_v,nom)/Δp_nom이다 (= 등온 액체 식 × μ_nom/μ̄).
- 에너지: Φ_A + Φ_B + Δp ṁ/ρ̄ = 0 (유체가 받는 유압 일).
- 포트 대류 면적은 area_m2 (A, B 같음)다. 고장과 운전 범위 경고는 없다.
"""
const FixedDisplacementPumpTL = FixedDisplacementMachineTL{true}

"""
    FixedDisplacementMotorTL(; 매개변수는 `FixedDisplacementPumpTL`과 같다)

열액체 고정 용량 모터다. Δp = p_A − p_B이고 축에 내는 토크 τ는 R에서 C로 흐르는 토크 −τ다.
해석 누설은 K = D ω_nom (1/η_v − 1)/Δp_nom에 μ_nom/μ̄를 곱한다 (문서에 μ가 나오지 않는 추정).
에너지: Φ_A + Φ_B − Δp ṁ/ρ̄ = 0 (유체가 내는 유압 일).
"""
const FixedDisplacementMotorTL = FixedDisplacementMachineTL{false}

"""
    VariableDisplacementMachineTL

`VariableDisplacementPumpTL` (P = true)와 `VariableDisplacementMotorTL` (P = false)의 공통 타입이다.
"""
struct VariableDisplacementMachineTL{P} <: Component
    machine::VariableDisplacementMachineIL{P}
    nominal_viscosity_Pa_s::Float64
    area_m2::Float64
    fluid::ThermalLiquidFluid
end

function variable_displacement_machine_tl(is_pump, nominal_viscosity_Pa_s, area_m2, keywords)
    machine = VariableDisplacementMachineIL{is_pump}(; keywords...)
    nominal_viscosity_Pa_s = positive_liquid_parameter(nominal_viscosity_Pa_s, :nominal_viscosity_Pa_s)
    area_m2 = positive_area_parameter(area_m2, :area_m2)
    return VariableDisplacementMachineTL{is_pump}(machine, nominal_viscosity_Pa_s, area_m2, DEFAULT_THERMAL_LIQUID)
end

function VariableDisplacementMachineTL{true}(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, keywords...)
    return variable_displacement_machine_tl(true, nominal_viscosity_Pa_s, area_m2, keywords)
end

function VariableDisplacementMachineTL{false}(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, keywords...)
    return variable_displacement_machine_tl(false, nominal_viscosity_Pa_s, area_m2, keywords)
end

"""
    VariableDisplacementPumpTL(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, 나머지는 `VariableDisplacementPumpIL`과 같다)

열액체 가변 용량 펌프다. 포트는 (A, B, R, C)이고 첫 입력은 용량 D [m³/rad]다.
질량 유량과 토크는 `variable_displacement_flows`와 같고 해석 누설만 ṁ_leak = K_HP ρ̄ Δp/μ̄,
K_HP = D_nom ω_nom μ_nom (1 − η_v,nom)/Δp_nom이다. ρ̄, μ̄와 에너지 균형은 `FixedDisplacementPumpTL`과 같다.
"""
const VariableDisplacementPumpTL = VariableDisplacementMachineTL{true}

"""
    VariableDisplacementMotorTL(; 매개변수는 `VariableDisplacementPumpTL`과 같다)

열액체 가변 용량 모터다. 식은 `VariableDisplacementMotorIL`과 같고 해석 누설에 μ_nom/μ̄를 곱한다 (추정).
에너지 균형은 `FixedDisplacementMotorTL`과 같다.
"""
const VariableDisplacementMotorTL = VariableDisplacementMachineTL{false}

const DisplacementMachineTL = Union{FixedDisplacementMachineTL, VariableDisplacementMachineTL}

function with_domain_parameters(component::VariableDisplacementMachineTL{P}, port_parameters) where {P}
    return VariableDisplacementMachineTL{P}(component.machine, component.nominal_viscosity_Pa_s, component.area_m2,
        port_parameters[1])
end

function with_domain_parameters(component::FixedDisplacementMachineTL{P}, port_parameters) where {P}
    return FixedDisplacementMachineTL{P}(component.machine, component.nominal_viscosity_Pa_s, component.area_m2,
        port_parameters[1])
end

port_domains(::DisplacementMachineTL) = (TL_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::DisplacementMachineTL) = (TL_TWO_PORT_SUFFIXES..., "", "")
component_internals(::DisplacementMachineTL) = 6
component_inputs(component::DisplacementMachineTL) = component_inputs(component.machine)
is_linear(::DisplacementMachineTL) = false
initial_internals(component::DisplacementMachineTL) = two_port_steady_start(component.fluid)
function limit_newton_step!(component::DisplacementMachineTL, view, p, step)
    limit_two_port_steady_step!(step, component.fluid, view)
    return nothing
end

# 기계 식의 (ṁ, τ). 고정 용량은 입력 (u1, u2), 가변 용량은 입력 (D, u1, u2)다.
@inline function tl_machine_flows(component::FixedDisplacementMachineTL{P}, view, point, density, pressure_difference,
        speed, leakage_scale) where {P}
    machine = component.machine
    u1 = 0.0
    u2 = 0.0
    if component_inputs(component) == 2
        u1 = input(point, view, 1)
        u2 = input(point, view, 2)
    end
    return displacement_machine_flows(machine.losses, P, machine.displacement_m3_rad, density, pressure_difference,
        speed, u1, u2, leakage_scale)
end

@inline function tl_machine_flows(component::VariableDisplacementMachineTL{P}, view, point, density,
        pressure_difference, speed, leakage_scale) where {P}
    displacement = input(point, view, 1)
    u1 = 0.0
    u2 = 0.0
    if component_inputs(component) == 3
        u1 = input(point, view, 2)
        u2 = input(point, view, 3)
    end
    return variable_displacement_flows(component.machine, P, density, pressure_difference, speed, displacement, u1, u2,
        leakage_scale)
end

# 펌프면 true, 모터면 false다.
tl_machine_is_pump(::FixedDisplacementMachineTL{P}) where {P} = P
tl_machine_is_pump(::VariableDisplacementMachineTL{P}) where {P} = P

@inline function evaluate!(residual, jacobian, component::DisplacementMachineTL, view, point, mode)
    is_pump = tl_machine_is_pump(component)
    fluid = component.fluid
    conductance = port_conductance(fluid, component.area_m2)
    evaluate_tl_fitting_ports!(residual, jacobian, fluid, conductance, conductance, view, point)

    pressure_a, pressure_b, mass_flow, temperature_a, temperature_b, speed_r, speed_c = seed_duals((
        across(point, view, 1), across(point, view, 3), internal(point, view, 1), internal(point, view, 5),
        internal(point, view, 6), across(point, view, 5), across(point, view, 6)))
    density_a = tl_valid_property_dual(tl_density, fluid, pressure_a, temperature_a)
    density_b = tl_valid_property_dual(tl_density, fluid, pressure_b, temperature_b)
    viscosity_a = tl_valid_property_dual(tl_kinematic_viscosity, fluid, pressure_a, temperature_a)
    viscosity_b = tl_valid_property_dual(tl_kinematic_viscosity, fluid, pressure_b, temperature_b)
    mean_density = (density_a + density_b) / 2
    # μ̄ = ρ̄ ν̄ (두 포트 동점성 계수의 평균이 아니다. Simscape 대조로 확인).
    mean_viscosity = mean_density * (viscosity_a + viscosity_b) / 2
    pressure_difference = is_pump ? pressure_b - pressure_a : pressure_a - pressure_b
    leakage_scale = component.nominal_viscosity_Pa_s / mean_viscosity
    machine_flow, torque = tl_machine_flows(component, view, point, mean_density, pressure_difference,
        speed_r - speed_c, leakage_scale)

    # 식 1: ṁ − ṁ_기계 = 0. 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄ = 0 (Φ 항은 `evaluate_tl_fitting_ports!`가 더했다).
    flow_law = mass_flow - machine_flow
    power = (pressure_b - pressure_a) * mass_flow / mean_density
    columns = (port_node(view, 1), port_node(view, 3), view.internals[1], view.internals[5], view.internals[6],
        port_node(view, 5), port_node(view, 6))
    stamp_dual_rows!(residual, jacobian, (view.internals[1], view.internals[2]), columns, (flow_law, power))

    # 펌프는 축 토크를 받고 (R로 +τ), 모터는 축에 토크를 낸다 (R로 −τ).
    shaft_flow = is_pump ? torque : -torque
    for (port, flow) in ((5, shaft_flow), (6, -shaft_flow))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end
