# 2상 유체 고정·가변 용량 펌프 (Simscape Fluids Fixed-Displacement Pump (2P), Variable-Displacement Pump (2P)).
# 질량 유량과 토크 식은 등온 액체 기계 (il_displacement_machines.jl, il_variable_displacement_machines.jl)와 같고,
# 해석 누설에 점성 배율 μ_nom/μ̄를 곱한다 (열액체 기계와 같다).
# ρ̄ = 1/v̄, v̄ = (v_A + v_B)/2 (두 포트 절점 비체적 평균), μ̄ = (μ_A + μ_B)/2다. μ는 표 격자점에서 μ = ν/v를 먼저 만들고
# 보간한다 (PC Simscape simlog 누설 유량과 5e-8, PR 242).
# 에너지 균형은 Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄ = 0이다. 포트 대류는 2상 유체 공통 식을 쓴다.
# 포트 순서는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다.
# 내부 미지수: (1) A로 들어가는 ṁ, (2) Φ_A, (3) Φ_B, (4) 부품 안 전엔탈피 ht_I (나가는 흐름의 전엔탈피).

"""
    FixedDisplacementPump2P(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, 나머지는 `FixedDisplacementPumpIL`과 같다)

2상 유체 고정 용량 펌프다. 포트는 (A, B, R, C)이고 Δp = p_B − p_A, ω = ω_R − ω_C다.
ρ̄ = 1/((v_A + v_B)/2) (포트 절점 비체적), μ̄ = (μ_A + μ_B)/2 (μ 표 = 격자점의 ν/v를 보간)다.

- 질량 유량과 토크: `FixedDisplacementPumpIL`과 같다. 해석 누설만 ṁ_leak = K_HP ρ̄ Δp/μ̄,
  K_HP = D ω_nom μ_nom (1 − η_v,nom)/Δp_nom이다.
- 에너지: Φ_A + Φ_B + Δp ṁ/ρ̄ = 0 (유체가 받는 유압 일).
- 포트 대류 면적은 area_m2 (A, B 같음)다. 고장, 액체 검사와 운전 범위 경고는 없다.
"""
struct FixedDisplacementPump2P <: Component
    machine::FixedDisplacementMachineIL{true}
    nominal_viscosity_Pa_s::Float64
    area_m2::Float64
    fluid::TwoPhaseFluid
    viscosity_table_Pa_s::Matrix{Float64}
end

function FixedDisplacementPump2P(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, keywords...)
    machine = FixedDisplacementMachineIL{true}(; keywords...)
    viscosity = positive_liquid_parameter(nominal_viscosity_Pa_s, :nominal_viscosity_Pa_s)
    area = positive_area_parameter(area_m2, :area_m2)
    return FixedDisplacementPump2P(machine, viscosity, area, DEFAULT_TWO_PHASE_FLUID,
        two_phase_dynamic_viscosity_table(DEFAULT_TWO_PHASE_FLUID))
end

"""
    VariableDisplacementPump2P(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, 나머지는 `VariableDisplacementPumpIL`과 같다)

2상 유체 가변 용량 펌프다. 포트는 (A, B, R, C)이고 첫 입력은 용량 D [m³/rad]다.
질량 유량과 토크는 `VariableDisplacementPumpIL`과 같고 해석 누설만 ṁ_leak = K_HP ρ̄ Δp/μ̄,
K_HP = D_nom ω_nom μ_nom (1 − η_v,nom)/Δp_nom이다. ρ̄, μ̄와 에너지 균형은 `FixedDisplacementPump2P`와 같다.
"""
struct VariableDisplacementPump2P <: Component
    machine::VariableDisplacementMachineIL{true}
    nominal_viscosity_Pa_s::Float64
    area_m2::Float64
    fluid::TwoPhaseFluid
    viscosity_table_Pa_s::Matrix{Float64}
end

function VariableDisplacementPump2P(; nominal_viscosity_Pa_s=0.9e-3, area_m2=0.01, keywords...)
    machine = VariableDisplacementMachineIL{true}(; keywords...)
    viscosity = positive_liquid_parameter(nominal_viscosity_Pa_s, :nominal_viscosity_Pa_s)
    area = positive_area_parameter(area_m2, :area_m2)
    return VariableDisplacementPump2P(machine, viscosity, area, DEFAULT_TWO_PHASE_FLUID,
        two_phase_dynamic_viscosity_table(DEFAULT_TWO_PHASE_FLUID))
end

const DisplacementPump2P = Union{FixedDisplacementPump2P, VariableDisplacementPump2P}

function with_domain_parameters(component::FixedDisplacementPump2P, port_parameters)
    return FixedDisplacementPump2P(component.machine, component.nominal_viscosity_Pa_s, component.area_m2,
        port_parameters[1], two_phase_dynamic_viscosity_table(port_parameters[1]))
end

function with_domain_parameters(component::VariableDisplacementPump2P, port_parameters)
    return VariableDisplacementPump2P(component.machine, component.nominal_viscosity_Pa_s, component.area_m2,
        port_parameters[1], two_phase_dynamic_viscosity_table(port_parameters[1]))
end

port_domains(::DisplacementPump2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::DisplacementPump2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::DisplacementPump2P) = 4
component_inputs(component::DisplacementPump2P) = component_inputs(component.machine)
is_linear(::DisplacementPump2P) = false
initial_internals(component::DisplacementPump2P) = two_phase_two_port_start(component.fluid)

# Newton 보정량 한도: 절점 u와 ht_I는 2상 두 포트 공통 한도를 쓴다.
function limit_newton_step!(component::DisplacementPump2P, view, p, step)
    limit_two_phase_two_port_step!(step, view)
    return nothing
end

# 펌프 식의 (ṁ, τ). 고정 용량은 입력 (u1, u2), 가변 용량은 입력 (D, u1, u2)다.
@inline function two_phase_pump_flows(component::FixedDisplacementPump2P, view, point, density, pressure_difference,
        speed, leakage_scale)
    machine = component.machine
    u1 = 0.0
    u2 = 0.0
    if component_inputs(component) == 2
        u1 = input(point, view, 1)
        u2 = input(point, view, 2)
    end
    return displacement_machine_flows(machine.losses, true, machine.displacement_m3_rad, density, pressure_difference,
        speed, u1, u2, leakage_scale)
end

@inline function two_phase_pump_flows(component::VariableDisplacementPump2P, view, point, density, pressure_difference,
        speed, leakage_scale)
    displacement = input(point, view, 1)
    u1 = 0.0
    u2 = 0.0
    if component_inputs(component) == 3
        u1 = input(point, view, 2)
        u2 = input(point, view, 3)
    end
    return variable_displacement_flows(component.machine, true, density, pressure_difference, speed, displacement, u1,
        u2, leakage_scale)
end

# 격자점마다 μ = ν/v인 점성 계수 표 [Pa s] (행 ũ, 열 p).
two_phase_dynamic_viscosity_table(fluid::TwoPhaseFluid) = fluid.kinematic_viscosity_m2_s ./ fluid.specific_volume_m3_kg

# 블록은 액체를 가정한다. ũ를 0 (포화 액체) 이하로 자른다.
@inline function two_phase_liquid_unorm(fluid::TwoPhaseFluid, p, u)
    unorm, _, _ = two_phase_normalized_energy(fluid, u, p)
    if unorm > 0
        unorm = zero(unorm)
    end
    return unorm
end

# 절점 (p, u)의 밀도 ρ [kg/m³]. 이중수를 받는다.
@inline function two_phase_pump_port_properties(fluid::TwoPhaseFluid, p, u)
    unorm = two_phase_liquid_unorm(fluid, p, u)
    return 1 / two_phase_specific_volume(fluid, unorm, p)
end

# 절점 (p, u)의 비체적 v [m³/kg]와 점성 계수 μ [Pa s]. 이중수를 받는다.
@inline function two_phase_pump_volume_viscosity(component::DisplacementPump2P, p, u)
    fluid = component.fluid
    unorm = two_phase_liquid_unorm(fluid, p, u)
    volume = two_phase_specific_volume(fluid, unorm, p)
    viscosity = two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, component.viscosity_table_Pa_s, unorm, p)
    return volume, viscosity
end

@inline function evaluate!(residual, jacobian, component::DisplacementPump2P, view, point, mode)
    fluid = component.fluid
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals[1],
        view.internals[2], view.internals[3], view.internals[4], port_node(view, 5), port_node(view, 6))
    variables = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4), across(point, view, 5), across(point, view, 6)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    volume_a, viscosity_a = two_phase_pump_volume_viscosity(component, pressure_a, variables[2])
    volume_b, viscosity_b = two_phase_pump_volume_viscosity(component, pressure_b, variables[4])
    mean_density = 2 / (volume_a + volume_b)
    mean_viscosity = (viscosity_a + viscosity_b) / 2
    leakage_scale = component.nominal_viscosity_Pa_s / mean_viscosity
    machine_flow, torque = two_phase_pump_flows(component, view, point, mean_density, pressure_b - pressure_a,
        variables[9] - variables[10], leakage_scale)

    # 식 1: ṁ − ṁ_기계 = 0. 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄ = 0. 식 3, 4: 포트 대류 (나가는 흐름은 ht_I).
    flow_law = mass_flow - machine_flow
    power = variables[6] + variables[7] + (pressure_b - pressure_a) * mass_flow / mean_density
    energy_a = two_phase_port_convection(fluid, component.area_m2, pressure_a, variables[2], mass_flow, variables[6],
        variables[8])
    energy_b = two_phase_port_convection(fluid, component.area_m2, pressure_b, variables[4], -mass_flow, variables[7],
        variables[8])
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (flow_law, power, energy_a, energy_b))

    # 펌프는 축 토크를 받는다: R로 +τ, C로 −τ.
    for (port, flow) in ((5, torque), (6, -torque))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end
