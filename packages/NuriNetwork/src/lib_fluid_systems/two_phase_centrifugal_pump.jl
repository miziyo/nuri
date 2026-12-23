# 2상 유체 원심 펌프 (Simscape Fluids Centrifugal Pump (2P)).
# 곡선 식 (해석, 1-D 표, 2-D 표, 상사 법칙)은 원심 펌프 (IL, TL) (centrifugal_pump.jl)와 같다.
# ρ는 포트 A 절점 (p, u)의 밀도다 (TL 펌프에서 확인한 꼴을 따른 추정). 블록은 액체를 가정해 ũ를 0 이하로 잘라 읽는다.
# 에너지 균형은 Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0이다. 포트 대류는 2상 유체 공통 식을 쓴다.
# 포트 순서는 (A 질량, A 에너지, B 질량, B 에너지, R, C)다.
# 내부 미지수: (1) A로 들어가는 ṁ, (2) Φ_A, (3) Φ_B, (4) 부품 안 전엔탈피 ht_I (나가는 흐름의 전엔탈피).

"""
    CentrifugalPump2P(; area_m2=0.01, 나머지는 `centrifugal_pump_curve`와 같다)

2상 유체 원심 펌프다. 포트는 (A, B, R, C)이고 ω = s (ω_R − ω_C) (s는 방향 부호)다.

- 압력: p_B − p_A = Δp(q, ω, ρ_A), q = ṁ/ρ_A (`centrifugal_pump_pressure_torque`).
- 토크: R로 s τ, C로 −s τ.
- 에너지: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0.
- ρ_A는 포트 A 절점의 밀도다 (ũ ≤ 0으로 자른다). 포트 대류 면적은 area_m2 (A, B 같음)다.
"""
struct CentrifugalPump2P <: Component
    curve::CentrifugalPumpCurve
    area_m2::Float64
    fluid::TwoPhaseFluid
end

function CentrifugalPump2P(; area_m2=0.01, keywords...)
    area = positive_area_parameter(area_m2, :area_m2)
    return CentrifugalPump2P(centrifugal_pump_curve(; keywords...), area, DEFAULT_TWO_PHASE_FLUID)
end

function with_domain_parameters(component::CentrifugalPump2P, port_parameters)
    return CentrifugalPump2P(component.curve, component.area_m2, port_parameters[1])
end

port_domains(::CentrifugalPump2P) = (TWO_PHASE_TWO_PORTS..., MechanicalRotational, MechanicalRotational)
port_node_suffixes(::CentrifugalPump2P) = (TWO_PHASE_TWO_PORT_SUFFIXES..., "", "")
component_internals(::CentrifugalPump2P) = 4
is_linear(::CentrifugalPump2P) = false
# 곡선은 q ≤ 0에서 평평해 ṁ = 0에서 시작하면 ∂Δp/∂ṁ = 0이다. 그래서 ṁ은 공칭 유량 (물 1000 kg/m³)에서 시작한다.
function initial_internals(component::CentrifugalPump2P)
    start = two_phase_two_port_start(component.fluid)
    start[1] = 1000 * component.curve.nominal_flow_m3_s
    return start
end

# Newton 보정량 한도: 절점 u와 ht_I는 2상 두 포트 공통 한도를 쓴다.
# 곡선은 q ≤ 0에서 평평해 ṁ이 0을 넘어 음으로 가면 되돌아오지 못한다. 양의 ṁ이 음으로 가는 걸음은 ṁ을 반으로 줄이는 걸음으로 바꾼다.
function limit_newton_step!(component::CentrifugalPump2P, view, p, step)
    limit_two_phase_two_port_step!(step, view)
    index = view.internals[1]
    old_flow = internal(p, view, 1)
    if old_flow > 0 && old_flow - step[index] < 0
        step[index] = old_flow / 2
    end
    return nothing
end

@inline function evaluate!(residual, jacobian, component::CentrifugalPump2P, view, point, mode)
    fluid = component.fluid
    curve = component.curve
    add_two_phase_two_port_flows!(residual, jacobian, view, point)
    columns = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4), view.internals[1],
        view.internals[2], view.internals[3], view.internals[4], port_node(view, 5), port_node(view, 6))
    variables = seed_duals((across(point, view, 1), across(point, view, 2), across(point, view, 3),
        across(point, view, 4), internal(point, view, 1), internal(point, view, 2), internal(point, view, 3),
        internal(point, view, 4), across(point, view, 5), across(point, view, 6)))
    pressure_a = variables[1]
    pressure_b = variables[3]
    mass_flow = variables[5]
    inlet_density, _ = two_phase_pump_port_properties(fluid, pressure_a, variables[2])
    speed = curve.orientation_sign * (variables[9] - variables[10])
    pressure_gain, torque = centrifugal_pump_pressure_torque(curve, mass_flow / inlet_density, speed, inlet_density)

    # 식 1: p_B − p_A − Δp = 0. 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A = 0. 식 3, 4: 포트 대류 (나가는 흐름은 ht_I).
    pressure_law = pressure_b - pressure_a - pressure_gain
    power = variables[6] + variables[7] + (pressure_b - pressure_a) * mass_flow / inlet_density
    energy_a = two_phase_port_convection(fluid, component.area_m2, pressure_a, variables[2], mass_flow, variables[6],
        variables[8])
    energy_b = two_phase_port_convection(fluid, component.area_m2, pressure_b, variables[4], -mass_flow, variables[7],
        variables[8])
    stamp_dual_rows!(residual, jacobian, view.internals, columns, (pressure_law, power, energy_a, energy_b))

    shaft_flow = curve.orientation_sign * torque
    for (port, flow) in ((5, shaft_flow), (6, -shaft_flow))
        row = port_node(view, port)
        if row == 0
            continue
        end
        stamp_dual_rows!(residual, jacobian, (row,), columns, (flow,))
    end
    return nothing
end
