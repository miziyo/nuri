# 작업 507: 열교환기 인터페이스 (TL)와 비소산 열교환기 인터페이스 (TL).
# 원본은 보호된 .sscp라 PC Simscape 블랙박스 탐침 (2026-12-23)으로 식을 맞췄다 (docs/tasks/507-heat-exchanger-fundamentals.md).
#
# 틀은 기체 인터페이스 (heat_exchanger_interface_gas.jl)와 같고 액체 노드 I (상태 p_I, T_I, 부피 V)를 쓴다.
# - 질량·에너지: `chamber_rates` (액체 압축성 있음).
# - 압력 손실은 반씩 각 포트의 자기 유량에 건다: p_X − p_I = Δp(ṁ_X) / 2.
#   열교환기는 ρ_I, μ_I = μ(T_I, p_I)를 쓰고, 비소산은 Δp_tab ρ_ref / ρ_in을 쓴다 (ρ_in은 풍상 포트 절점 밀도).
# - 포트 대류는 `evaluate_port_convection!` (안쪽 내부 에너지 u_I, 열전도 길이 척도 √(4S/π)).
# - 열 포트 온도: T_H = s T_A + (1 − s) T_B, s = (1 + tanh(3 ṁ_A / ṁ_th)) / 2.
#   열교환기의 ṁ_th = 2 μ_I S / D_h (Re = 2, 탐침), 비소산은 매개변수 (기본 1e-3 kg/s).
# - 출력 물성은 열 포트 쪽 (T_H, p_I)과 노드 (T_I, p_I) 두 값의 평균이다: x̄ = (x(T_H, p_I) + x(T_I, p_I)) / 2.
# 내부 미지수: 포트마다 (ṁ_X, Φ_X, T_c,X), 마지막에 Q_H.

"""
    ThermalLiquidHeatExchangerInterface

열교환기 인터페이스 (TL) (`HeatExchangerInterfaceTL`, F = `HeatExchangerFlowModel`)와
비소산 열교환기 인터페이스 (TL) (`SpecificDissipationHeatExchangerInterfaceTL`, F = `SpecificDissipationFlowModel`)다.
포트 (A, A 에너지, B, B 에너지, H 열). 상태는 노드 I의 (p_I, T_I)다.
출력: 열교환기는 (C = ṁ_A c̄_p [W/K], HC [W/(m²·K)], 물성은 μ̄, k̄, Pr̄), 비소산은 (CP = c̄_p / 1000 [kJ/(kg·K)], M = ṁ_A [kg/s])다.
`threshold_kg_s`가 0이면 ṁ_th = 2 μ_I S / D_h를 쓴다. 식은 파일 머리말을 본다.
"""
struct ThermalLiquidHeatExchangerInterface{F} <: Component
    flow::F
    volume_m3::Float64
    threshold_kg_s::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    fluid::ThermalLiquidFluid
end

"""
    HeatExchangerInterfaceTL(; volume_m3=0.01, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        flow_keywords...)

열교환기 인터페이스 (TL)다. `flow_keywords`는 `heat_exchanger_flow_model`의 키워드다.
풍상 무게의 문턱은 ṁ_th = 2 μ_I S / D_h다.
"""
function HeatExchangerInterfaceTL(; volume_m3=0.01, initial_pressure_Pa=101325, initial_temperature_K=293.15,
        flow_keywords...)
    return ThermalLiquidHeatExchangerInterface(heat_exchanger_flow_model(; flow_keywords...),
        positive_liquid_parameter(volume_m3, :volume_m3), 0.0,
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), DEFAULT_THERMAL_LIQUID)
end

"""
    SpecificDissipationHeatExchangerInterfaceTL(; volume_m3=0.01, threshold_kg_s=1e-3, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, flow_keywords...)

비소산 열교환기 인터페이스 (TL)다. `flow_keywords`는 `specific_dissipation_flow_model`의 키워드다.
"""
function SpecificDissipationHeatExchangerInterfaceTL(; volume_m3=0.01, threshold_kg_s=1e-3,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, flow_keywords...)
    return ThermalLiquidHeatExchangerInterface(specific_dissipation_flow_model(; flow_keywords...),
        positive_liquid_parameter(volume_m3, :volume_m3), positive_liquid_parameter(threshold_kg_s, :threshold_kg_s),
        positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa),
        positive_liquid_parameter(initial_temperature_K, :initial_temperature_K), DEFAULT_THERMAL_LIQUID)
end

function with_domain_parameters(component::ThermalLiquidHeatExchangerInterface, port_parameters)
    fluid = port_parameters[1]
    if component.initial_pressure_Pa < fluid.minimum_pressure_Pa
        throw(ArgumentError("heat exchanger interface initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return ThermalLiquidHeatExchangerInterface(component.flow, component.volume_m3, component.threshold_kg_s,
        component.initial_pressure_Pa, component.initial_temperature_K, fluid)
end

port_domains(::ThermalLiquidHeatExchangerInterface) = (TL_TWO_PORTS..., Thermal)
port_node_suffixes(::ThermalLiquidHeatExchangerInterface) = (TL_TWO_PORT_SUFFIXES..., "")
component_states(::ThermalLiquidHeatExchangerInterface) = 2
component_internals(::ThermalLiquidHeatExchangerInterface) = 7
component_outputs(::ThermalLiquidHeatExchangerInterface) = 2
has_state_dependent_coefficients(::ThermalLiquidHeatExchangerInterface) = true
is_linear(::ThermalLiquidHeatExchangerInterface) = false

initial_states(component::ThermalLiquidHeatExchangerInterface) =
    [component.initial_pressure_Pa, component.initial_temperature_K]

function initial_internals(component::ThermalLiquidHeatExchangerInterface)
    temperature_K = component.initial_temperature_K
    return [0.0, 0.0, temperature_K, 0.0, 0.0, temperature_K, 0.0]
end

function limit_newton_step!(component::ThermalLiquidHeatExchangerInterface, view, point, step)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, port_node(view, 5), TL_NEWTON_TEMPERATURE_STEP_K)
    for offset in (3, 6)
        clip_newton_step!(step, view.internals[offset], TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    newton_step_scale(component::ThermalLiquidHeatExchangerInterface, view, p, step)

포트 유량의 Newton 걸음을 |ṁ − s Δṁ| ≤ max(4 |ṁ|, ṁ_ref)로 줄이는 비율 s다.
ṁ_ref는 열교환기가 층류 한계 유량 Re_lam μ_I S / D_h, 비소산은 표의 첫 0 아닌 유량이다.
표 마찰의 꺾인 기울기에서 Newton이 크게 넘어가 되도는 것을 막는다. 해는 바뀌지 않는다.
"""
@inline function newton_step_scale(component::ThermalLiquidHeatExchangerInterface, view, p, step)
    reference_flow = tl_interface_reference_flow(component, view, p)
    scale = 1.0
    for column in (view.internals[1], view.internals[4])
        mass_flow = p.z[column]
        flow_step = step[column]
        limit = max(4 * abs(mass_flow), reference_flow)
        next_flow = mass_flow - flow_step
        if abs(next_flow) > limit
            target = next_flow > 0 ? limit : -limit
            scale = min(scale, (mass_flow - target) / flow_step)
        end
    end
    return scale
end

function tl_interface_reference_flow(component::ThermalLiquidHeatExchangerInterface, view, p)
    model = component.flow
    viscosity = tl_dynamic_viscosity(component.fluid, state(p, view, 2), state(p, view, 1)).value
    return model.laminar_reynolds * viscosity * model.area_m2 / model.hydraulic_diameter_m
end

function tl_interface_reference_flow(component::ThermalLiquidHeatExchangerInterface{SpecificDissipationFlowModel},
        view, p)
    flows = component.flow.mass_flows_kg_s
    return flows[findfirst(>(0), flows)]
end

# 포트 대류의 포트 면적 [m²]. 판 열교환기는 유로 면적과 다른 포트 면적을 쓴다.
heat_exchanger_port_area(model) = model.area_m2

# 풍상 무게의 문턱 ṁ_th [kg/s].
function tl_interface_threshold(component::ThermalLiquidHeatExchangerInterface, viscosity)
    model = component.flow
    return 2 * viscosity * model.area_m2 / model.hydraulic_diameter_m
end

tl_interface_threshold(component::ThermalLiquidHeatExchangerInterface{SpecificDissipationFlowModel}, viscosity) =
    component.threshold_kg_s

# 포트 X의 반쪽 압력 손실 Δp(ṁ_X) / 2를 더한다 (운동량 행 = ṁ_X 열).
# 열교환기: ρ_I, μ_I는 상태라서 ∂/∂ṁ_X만 있다.
function add_tl_interface_momentum!(residual, jacobian, component::ThermalLiquidHeatExchangerInterface,
        view, point, k, mass_flow, density, viscosity, weight, weight_slope)
    row = view.internals[3k - 2]
    loss = heat_exchanger_pressure_loss(component.flow, LocalDual{1}(mass_flow, (1.0,)), density, viscosity) / 2
    residual[row] += across(point, view, 2k - 1) - state(point, view, 1) - loss.value
    add_jacobian!(jacobian, row, port_node(view, 2k - 1), 1.0)
    add_jacobian!(jacobian, row, row, -loss.partials[1])
    return nothing
end

# 비소산: Δp/2 = Δp_tab(ṁ_X) ρ_ref / (2 ρ_in), ρ_in = s ρ(T_A, p_A) + (1 − s) ρ(T_B, p_B).
function add_tl_interface_momentum!(residual, jacobian,
        component::ThermalLiquidHeatExchangerInterface{SpecificDissipationFlowModel}, view, point, k, mass_flow,
        density, viscosity, weight, weight_slope)
    fluid = component.fluid
    model = component.flow
    row = view.internals[3k - 2]
    density_a = tl_density(fluid, across(point, view, 2), across(point, view, 1))
    density_b = tl_density(fluid, across(point, view, 4), across(point, view, 3))
    inlet_density = weight * density_a.value + (1 - weight) * density_b.value
    reference_density = tl_density(fluid, model.reference_temperature_K, model.reference_pressure_Pa).value
    table = specific_dissipation_table_loss(model, LocalDual{1}(mass_flow, (1.0,)))
    scale = reference_density / (2 * inlet_density)
    loss = table.value * scale
    residual[row] += across(point, view, 2k - 1) - state(point, view, 1) - loss
    add_jacobian!(jacobian, row, port_node(view, 2k - 1), 1.0)
    add_jacobian!(jacobian, row, row, -table.partials[1] * scale)
    # ∂(Δp/2)/∂ρ_in = −Δp/2 / ρ_in.
    density_slope = loss / inlet_density
    add_jacobian!(jacobian, row, view.internals[1], density_slope * weight_slope * (density_a.value - density_b.value))
    add_jacobian!(jacobian, row, port_node(view, 1), density_slope * weight * density_a.slope_p)
    add_jacobian!(jacobian, row, port_node(view, 2), density_slope * weight * density_a.slope_T)
    add_jacobian!(jacobian, row, port_node(view, 3), density_slope * (1 - weight) * density_b.slope_p)
    add_jacobian!(jacobian, row, port_node(view, 4), density_slope * (1 - weight) * density_b.slope_T)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::ThermalLiquidHeatExchangerInterface, view, point, mode)
    fluid = component.fluid
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    density = tl_density(fluid, temperature_K, pressure_Pa).value
    viscosity = tl_dynamic_viscosity(fluid, temperature_K, pressure_Pa).value
    inner_energy = tl_internal_energy(fluid, temperature_K, pressure_Pa).value
    conductance = port_conductance(fluid, heat_exchanger_port_area(component.flow))
    columns = view.internals
    flow_a = point.z[columns[1]]
    threshold = tl_interface_threshold(component, viscosity)
    weight_dual = heat_exchanger_upwind_weight(LocalDual{1}(flow_a, (1.0,)), threshold)
    weight = weight_dual.value
    weight_slope = weight_dual.partials[1]

    for k in 1:2
        flow_column = columns[3k - 2]
        energy_column = columns[3k - 1]
        temperature_column = columns[3k]
        mass_flow = point.z[flow_column]
        energy_flow = point.z[energy_column]
        add_flow!(residual, view, 2k - 1, mass_flow)
        add_flow!(residual, view, 2k, energy_flow)
        add_jacobian!(jacobian, port_node(view, 2k - 1), flow_column, 1.0)
        add_jacobian!(jacobian, port_node(view, 2k), energy_column, 1.0)
        add_tl_interface_momentum!(residual, jacobian, component, view, point, k, mass_flow, density, viscosity,
            weight, weight_slope)
        convection = ConvectionColumns(flow_column, energy_column, temperature_column, 0)
        evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, convection, 1.0, mass_flow,
            energy_flow, point.z[temperature_column], inner_energy, energy_column, temperature_column, 2k - 1, 2k)
    end

    # 열 포트: T_H − (s T_A + (1 − s) T_B) = 0, Q_H는 H에서 액체로 들어간다.
    heat_column = columns[7]
    add_flow!(residual, view, 5, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, 5), heat_column, 1.0)
    temperature_a = across(point, view, 2)
    temperature_b = across(point, view, 4)
    residual[heat_column] += across(point, view, 5) - (weight * temperature_a + (1 - weight) * temperature_b)
    add_jacobian!(jacobian, heat_column, port_node(view, 5), 1.0)
    add_jacobian!(jacobian, heat_column, port_node(view, 2), -weight)
    add_jacobian!(jacobian, heat_column, port_node(view, 4), weight - 1)
    add_jacobian!(jacobian, heat_column, columns[1], -weight_slope * (temperature_a - temperature_b))
    return nothing
end

@inline function state_derivatives!(dx, component::ThermalLiquidHeatExchangerInterface, view, point, mode)
    mass_inflow = internal(point, view, 1) + internal(point, view, 4)
    energy_inflow = internal(point, view, 2) + internal(point, view, 5) + internal(point, view, 7)
    pressure_rate, temperature_rate = chamber_rates(component.fluid, component.volume_m3, state(point, view, 1),
        state(point, view, 2), mass_inflow, energy_inflow)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    return nothing
end

# 열 포트 쪽 (T_H, p_I)과 노드 (T_I, p_I) 물성의 평균.
function tl_interface_mean(property, component::ThermalLiquidHeatExchangerInterface, view, point)
    pressure_Pa = state(point, view, 1)
    return (property(component.fluid, across(point, view, 5), pressure_Pa).value +
            property(component.fluid, state(point, view, 2), pressure_Pa).value) / 2
end

@inline function component_outputs!(y, component::ThermalLiquidHeatExchangerInterface, view,
        point, mode)
    mass_flow = internal(point, view, 1)
    specific_heat = tl_interface_mean(tl_specific_heat, component, view, point)
    viscosity = tl_interface_mean(tl_dynamic_viscosity, component, view, point)
    conductivity = tl_interface_mean(tl_conductivity, component, view, point)
    prandtl = tl_interface_mean(tl_prandtl, component, view, point)
    y[view.outputs[1]] = mass_flow * specific_heat
    y[view.outputs[2]] = heat_exchanger_heat_coefficient(component.flow, mass_flow, viscosity, conductivity, prandtl)
    return nothing
end

@inline function component_outputs!(y, component::ThermalLiquidHeatExchangerInterface{SpecificDissipationFlowModel},
        view, point, mode)
    y[view.outputs[1]] = tl_interface_mean(tl_specific_heat, component, view, point) / 1000
    y[view.outputs[2]] = internal(point, view, 1)
    return nothing
end
