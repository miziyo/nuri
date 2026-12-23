# 작업 508a: 열교환기 (G-G, TL-TL, G-TL, G, TL)와 비소산 열교환기 (같은 5종).
# 원본은 보호된 .sscp라 PC Simscape 블랙박스 탐침 (2026-12-23)으로 구조를 맞췄다 (docs/tasks/508-heat-exchangers.md).
#
# 두 유체 블록 = 507 인터페이스 두 개 + 열전달 (E-NTU 또는 비소산) 하나다. PC가 G-G 블록과 507 부품 조립이
# 10자리까지 같음을 확인했다.
# - 인터페이스 i의 열 포트 H_i는 바깥에 나오지 않는다. 그 온도 T_H,i를 부모의 내부 미지수로 두고,
#   인터페이스가 H_i 절점 보존식에 더하는 Q_i (유체 i로 들어가는 열)와 열전달 흐름을 그 행에서 맞춘다:
#   Q_1 + k (T_H,1 − T_H,2) = 0, Q_2 − k (T_H,1 − T_H,2) = 0.
# - k [W/K]는 인터페이스 출력 신호로 정한다. 열교환기: k = ε C̃_min (C_i, HC_i), 비소산: k = 1000 min(SD, C_max).
#   ∂k/∂(ṁ_A,i, T_H,i)는 중앙 차분으로 구한다 (신호가 표·물성 함수를 거쳐 해석 미분이 길다).
# 한 유체 블록 = 인터페이스 하나 + 열전달 하나. 쪽 2는 열 포트 H2 (온도)와 입력 신호 (C2, HC2) 또는 (CP2, M2)다.
# 출력: 두 유체는 (Q1, Q2) [W], 한 유체는 Q1 [W]. Q_i는 유체 i로 들어가는 열이다.

const HEAT_EXCHANGER_SIDE_INTERNALS = 7

"""
    TwoFluidHeatExchanger

두 유체 열교환기다. 포트는 (A1, A1 에너지, B1, B1 에너지, A2, A2 에너지, B2, B2 에너지),
상태는 쪽마다 (p_I, T_I), 출력은 (Q1, Q2) [W]다. 만드는 함수는 `HeatExchangerGG` 등을 본다.
"""
struct TwoFluidHeatExchanger{S1, S2, T} <: Component
    side_1::S1
    side_2::S2
    transfer::T
end

"""
    SingleFluidHeatExchanger

한 유체 열교환기다. 포트는 (A1, A1 에너지, B1, B1 에너지, H2 열), 입력은 쪽 2의 신호
((C2 [W/K], HC2 [W/(m²·K)]) 또는 (CP2 [kJ/(kg·K)], M2 [kg/s])), 출력은 Q1 [W]다.
만드는 함수는 `HeatExchangerG` 등을 본다.
"""
struct SingleFluidHeatExchanger{S, T} <: Component
    side::S
    transfer::T
end

const HeatExchangerAssembly = Union{TwoFluidHeatExchanger, SingleFluidHeatExchanger}

# side_1 = (; ...)와 side_1_<키워드> 꼴 키워드를 모아 쪽 키워드를 만든다. 나머지는 열전달 키워드다.
function heat_exchanger_split_keywords(keywords, sides)
    side_keywords = Dict{Symbol, Vector{Pair{Symbol, Any}}}(side => Pair{Symbol, Any}[] for side in sides)
    transfer_keywords = Pair{Symbol, Any}[]
    for (key, value) in pairs(keywords)
        name = String(key)
        matched = false
        for side in sides
            prefix = String(side) * "_"
            if key === side
                append!(side_keywords[side], [k => v for (k, v) in pairs(value)])
                matched = true
            elseif startswith(name, prefix)
                push!(side_keywords[side], Symbol(name[(length(prefix) + 1):end]) => value)
                matched = true
            end
        end
        if matched
            continue
        end
        push!(transfer_keywords, key => value)
    end
    return Dict(side => (; side_keywords[side]...) for side in sides), (; transfer_keywords...)
end

# 열교환기의 E-NTU 전열 면적 기본값은 쪽마다 0.4 m²다.
entu_heat_exchanger_transfer(side_1; area_1_m2=0.4, area_2_m2=0.4, keywords...) =
    ENTUHeatTransfer(; area_1_m2=area_1_m2, area_2_m2=area_2_m2, keywords...)

# 비소산 열교환기의 열전달 문턱 ṁ_th는 대화 상자에 없고 쪽 1 인터페이스의 문턱과 같다 (PC 탐침: G-G·G-TL 1e-6,
# TL-TL 1e-3 kg/s, 쪽 2의 SD_max에도 같은 값).
specific_dissipation_heat_exchanger_transfer(side_1; threshold_mass_flow_kg_s=side_1.threshold_kg_s, keywords...) =
    SpecificDissipationHeatTransfer(; threshold_mass_flow_kg_s=threshold_mass_flow_kg_s, keywords...)

function two_fluid_heat_exchanger(side_1_constructor, side_2_constructor, transfer_constructor, keywords)
    sides, transfer = heat_exchanger_split_keywords(keywords, (:side_1, :side_2))
    side_1 = side_1_constructor(; sides[:side_1]...)
    side_2 = side_2_constructor(; sides[:side_2]...)
    return TwoFluidHeatExchanger(side_1, side_2, transfer_constructor(side_1; transfer...))
end

function single_fluid_heat_exchanger(side_constructor, transfer_constructor, keywords)
    sides, transfer = heat_exchanger_split_keywords(keywords, (:side_1,))
    side = side_constructor(; sides[:side_1]...)
    return SingleFluidHeatExchanger(side, transfer_constructor(side; transfer...))
end

"""
    HeatExchangerGG(; side_1=(;), side_2=(;), transfer_keywords...)

열교환기 (G-G)다. 쪽마다 `HeatExchangerInterfaceG`의 키워드를 `side_1 = (; area_m2=…)` 또는
`side_1_area_m2=…` 꼴로 준다. 나머지 키워드는 `ENTUHeatTransfer`의 키워드다 (전열 면적 기본 0.4 m²).
"""
HeatExchangerGG(; keywords...) = two_fluid_heat_exchanger(HeatExchangerInterfaceG, HeatExchangerInterfaceG,
    entu_heat_exchanger_transfer, keywords)

"""
    HeatExchangerTLTL(; side_1=(;), side_2=(;), transfer_keywords...)

열교환기 (TL-TL)다. 쪽 키워드는 `HeatExchangerInterfaceTL`의 키워드다. 나머지는 `HeatExchangerGG`와 같다.
"""
HeatExchangerTLTL(; keywords...) = two_fluid_heat_exchanger(HeatExchangerInterfaceTL, HeatExchangerInterfaceTL,
    entu_heat_exchanger_transfer, keywords)

"""
    HeatExchangerGTL(; side_1=(;), side_2=(;), transfer_keywords...)

열교환기 (G-TL)다. 쪽 1은 기체 (`HeatExchangerInterfaceG`), 쪽 2는 열액체 (`HeatExchangerInterfaceTL`)다.
"""
HeatExchangerGTL(; keywords...) = two_fluid_heat_exchanger(HeatExchangerInterfaceG, HeatExchangerInterfaceTL,
    entu_heat_exchanger_transfer, keywords)

"""
    HeatExchangerG(; side_1=(;), transfer_keywords...)

열교환기 (G)다. 쪽 1은 `HeatExchangerInterfaceG`, 쪽 2는 열 포트 H2와 입력 (C2, HC2)다.
"""
HeatExchangerG(; keywords...) = single_fluid_heat_exchanger(HeatExchangerInterfaceG, entu_heat_exchanger_transfer,
    keywords)

"""
    HeatExchangerTL(; side_1=(;), transfer_keywords...)

열교환기 (TL)다. 쪽 1은 `HeatExchangerInterfaceTL`, 쪽 2는 열 포트 H2와 입력 (C2, HC2)다.
"""
HeatExchangerTL(; keywords...) = single_fluid_heat_exchanger(HeatExchangerInterfaceTL, entu_heat_exchanger_transfer,
    keywords)

"""
    SpecificDissipationHeatExchangerGG(; side_1=(;), side_2=(;), transfer_keywords...)

비소산 열교환기 (G-G)다. 쪽 키워드는 `SpecificDissipationHeatExchangerInterfaceG`의 키워드,
나머지는 `SpecificDissipationHeatTransfer`의 키워드다 (표 행은 쪽 1 유량, 문턱 기본값은 쪽 1 인터페이스의 문턱).
"""
SpecificDissipationHeatExchangerGG(; keywords...) = two_fluid_heat_exchanger(
    SpecificDissipationHeatExchangerInterfaceG, SpecificDissipationHeatExchangerInterfaceG,
    specific_dissipation_heat_exchanger_transfer, keywords)

"""
    SpecificDissipationHeatExchangerTLTL(; side_1=(;), side_2=(;), transfer_keywords...)

비소산 열교환기 (TL-TL)다. 쪽 키워드는 `SpecificDissipationHeatExchangerInterfaceTL`의 키워드다.
"""
SpecificDissipationHeatExchangerTLTL(; keywords...) = two_fluid_heat_exchanger(
    SpecificDissipationHeatExchangerInterfaceTL, SpecificDissipationHeatExchangerInterfaceTL,
    specific_dissipation_heat_exchanger_transfer, keywords)

"""
    SpecificDissipationHeatExchangerGTL(; side_1=(;), side_2=(;), transfer_keywords...)

비소산 열교환기 (G-TL)다. 쪽 1은 기체, 쪽 2는 열액체다. 표 행은 기체 유량이다.
"""
SpecificDissipationHeatExchangerGTL(; keywords...) = two_fluid_heat_exchanger(
    SpecificDissipationHeatExchangerInterfaceG, SpecificDissipationHeatExchangerInterfaceTL,
    specific_dissipation_heat_exchanger_transfer, keywords)

"""
    SpecificDissipationHeatExchangerG(; side_1=(;), transfer_keywords...)

비소산 열교환기 (G)다. 쪽 2는 열 포트 H2와 입력 (CP2 [kJ/(kg·K)], M2 [kg/s])다.
"""
SpecificDissipationHeatExchangerG(; keywords...) = single_fluid_heat_exchanger(
    SpecificDissipationHeatExchangerInterfaceG, specific_dissipation_heat_exchanger_transfer, keywords)

"""
    SpecificDissipationHeatExchangerTL(; side_1=(;), transfer_keywords...)

비소산 열교환기 (TL)다. 쪽 2는 열 포트 H2와 입력 (CP2 [kJ/(kg·K)], M2 [kg/s])다.
"""
SpecificDissipationHeatExchangerTL(; keywords...) = single_fluid_heat_exchanger(
    SpecificDissipationHeatExchangerInterfaceTL, specific_dissipation_heat_exchanger_transfer, keywords)

side_port_domains(side) = port_domains(side)[1:4]
side_port_suffixes(side) = port_node_suffixes(side)[1:4]

port_domains(component::TwoFluidHeatExchanger) =
    (side_port_domains(component.side_1)..., side_port_domains(component.side_2)...)
port_node_suffixes(component::TwoFluidHeatExchanger) =
    (side_port_suffixes(component.side_1)..., side_port_suffixes(component.side_2)...)
port_domains(component::SingleFluidHeatExchanger) = (side_port_domains(component.side)..., Thermal)
port_node_suffixes(component::SingleFluidHeatExchanger) = (side_port_suffixes(component.side)..., "")

# 두 유체는 따로 흐른다: 쪽 1 포트 (1–4)와 쪽 2 포트 (5–8)는 물성 묶음이 다르다.
port_parameter_group(::TwoFluidHeatExchanger, port) = port <= 4 ? 1 : 2

component_states(::TwoFluidHeatExchanger) = 4
component_internals(::TwoFluidHeatExchanger) = 2 * HEAT_EXCHANGER_SIDE_INTERNALS + 2
component_outputs(::TwoFluidHeatExchanger) = 2
component_states(::SingleFluidHeatExchanger) = 2
component_internals(::SingleFluidHeatExchanger) = HEAT_EXCHANGER_SIDE_INTERNALS + 1
component_inputs(::SingleFluidHeatExchanger) = 2
component_outputs(::SingleFluidHeatExchanger) = 1
has_state_dependent_coefficients(::HeatExchangerAssembly) = true
is_linear(::HeatExchangerAssembly) = false

function with_domain_parameters(component::TwoFluidHeatExchanger, port_parameters)
    side_1 = with_domain_parameters(component.side_1, (port_parameters[1:4]..., nothing))
    side_2 = with_domain_parameters(component.side_2, (port_parameters[5:8]..., nothing))
    return TwoFluidHeatExchanger(side_1, side_2, component.transfer)
end

function with_domain_parameters(component::SingleFluidHeatExchanger, port_parameters)
    side = with_domain_parameters(component.side, (port_parameters[1:4]..., nothing))
    return SingleFluidHeatExchanger(side, component.transfer)
end

initial_states(component::TwoFluidHeatExchanger) =
    vcat(initial_states(component.side_1), initial_states(component.side_2))
initial_states(component::SingleFluidHeatExchanger) = initial_states(component.side)

function initial_internals(component::TwoFluidHeatExchanger)
    return vcat(initial_internals(component.side_1), initial_internals(component.side_2),
        component.side_1.initial_temperature_K, component.side_2.initial_temperature_K)
end

initial_internals(component::SingleFluidHeatExchanger) =
    vcat(initial_internals(component.side), component.side.initial_temperature_K)

# 열 포트 H_i 칸 (T_H,i의 열 번호)과 내부·상태 범위를 쪽 인터페이스의 LocalView로 만든다.
function heat_exchanger_side_view(view, side)
    n = HEAT_EXCHANGER_SIDE_INTERNALS
    offset = (side - 1) * n
    heat_column = view.internals[2n + side]
    ports = (4 * (side - 1) + 1):(4 * side)
    nodes = [port_node(view, k) for k in ports]
    push!(nodes, heat_column)
    internals = view.internals[(offset + 1):(offset + n)]
    states = view.states[(2side - 1):(2side)]
    return LocalView(nodes, internals, states, 1:0, 1:2, 1:0)
end

function heat_exchanger_side_views(component::TwoFluidHeatExchanger, view)
    return (heat_exchanger_side_view(view, 1), heat_exchanger_side_view(view, 2))
end

function heat_exchanger_single_side_view(view)
    n = HEAT_EXCHANGER_SIDE_INTERNALS
    nodes = [port_node(view, k) for k in 1:4]
    push!(nodes, view.internals[n + 1])
    return LocalView(nodes, view.internals[1:n], view.states, 1:0, 1:2, 1:0)
end

function limit_newton_step!(component::TwoFluidHeatExchanger, view, point, step)
    side_1, side_2 = heat_exchanger_side_views(component, view)
    limit_newton_step!(component.side_1, side_1, point, step)
    limit_newton_step!(component.side_2, side_2, point, step)
    return nothing
end

function limit_newton_step!(component::SingleFluidHeatExchanger, view, point, step)
    limit_newton_step!(component.side, heat_exchanger_single_side_view(view), point, step)
    clip_newton_step!(step, port_node(view, 5), TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end

"""
    newton_step_scale(component::TwoFluidHeatExchanger, view, p, step)

두 인터페이스의 유량 걸음 비율 중 작은 값이다.
"""
function newton_step_scale(component::TwoFluidHeatExchanger, view, p, step)
    side_1, side_2 = heat_exchanger_side_views(component, view)
    return min(newton_step_scale(component.side_1, side_1, p, step),
        newton_step_scale(component.side_2, side_2, p, step))
end

newton_step_scale(component::SingleFluidHeatExchanger, view, p, step) =
    newton_step_scale(component.side, heat_exchanger_single_side_view(view), p, step)

function state_derivatives!(dx, component::TwoFluidHeatExchanger, view, point, mode)
    side_1, side_2 = heat_exchanger_side_views(component, view)
    state_derivatives!(dx, component.side_1, side_1, point, mode)
    state_derivatives!(dx, component.side_2, side_2, point, mode)
    return nothing
end

state_derivatives!(dx, component::SingleFluidHeatExchanger, view, point, mode) =
    state_derivatives!(dx, component.side, heat_exchanger_single_side_view(view), point, mode)

# 인터페이스 출력 신호 두 개 (C, HC) 또는 (CP, M).
function heat_exchanger_side_signals(side, side_view, point, mode)
    signals = zeros(2)
    component_outputs!(signals, side, side_view, point, mode)
    return signals[1], signals[2]
end

heat_exchanger_transfer_conductance(transfer::ENTUHeatTransfer, signals_1, signals_2) =
    entu_conductance(transfer, signals_1..., signals_2...).conductance_W_K
heat_exchanger_transfer_conductance(transfer::SpecificDissipationHeatTransfer, signals_1, signals_2) =
    specific_dissipation_conductance(transfer, signals_1..., signals_2...).conductance_W_K

# 신호가 기대는 쪽 열 (ṁ_A, T_H)에 대한 k의 중앙 차분. 반환은 (열 번호, ∂k/∂z) 묶음이다.
function heat_exchanger_conductance_slopes(conductance, side, side_view, point, mode)
    columns = (side_view.internals[1], side_view.nodes[5])
    z = copy(point.z)
    perturbed = NetworkPoint(z, point.x, point.u, point.t)
    slopes = map(columns) do column
        value = z[column]
        step = 1e-6 * max(abs(value), 1e-3)
        z[column] = value + step
        upper = conductance(heat_exchanger_side_signals(side, side_view, perturbed, mode))
        z[column] = value - step
        lower = conductance(heat_exchanger_side_signals(side, side_view, perturbed, mode))
        z[column] = value
        (upper - lower) / (2 * step)
    end
    return columns, slopes
end

# 행 r₁ (+), r₂ (−)에 Q = k (T₁ − T₂)와 그 편미분을 더한다. r = 0 (기준 절점)은 건너뛴다.
function add_heat_exchanger_transfer!(residual, jacobian, rows, temperature_columns, temperatures, conductance,
        slope_sets)
    difference = temperatures[1] - temperatures[2]
    flow = conductance * difference
    signs = (1.0, -1.0)
    for (row, sign) in zip(rows, signs)
        if row == 0
            continue
        end
        residual[row] += sign * flow
        add_jacobian!(jacobian, row, temperature_columns[1], sign * conductance)
        add_jacobian!(jacobian, row, temperature_columns[2], -sign * conductance)
        for (columns, slopes) in slope_sets
            for (column, slope) in zip(columns, slopes)
                add_jacobian!(jacobian, row, column, sign * slope * difference)
            end
        end
    end
    return nothing
end

function evaluate!(residual, jacobian, component::TwoFluidHeatExchanger, view, point, mode)
    side_1, side_2 = heat_exchanger_side_views(component, view)
    evaluate!(residual, jacobian, component.side_1, side_1, point, mode)
    evaluate!(residual, jacobian, component.side_2, side_2, point, mode)
    signals_1 = heat_exchanger_side_signals(component.side_1, side_1, point, mode)
    signals_2 = heat_exchanger_side_signals(component.side_2, side_2, point, mode)
    transfer = component.transfer
    conductance = heat_exchanger_transfer_conductance(transfer, signals_1, signals_2)
    slopes_1 = heat_exchanger_conductance_slopes(
        signals -> heat_exchanger_transfer_conductance(transfer, signals, signals_2), component.side_1, side_1, point,
        mode)
    slopes_2 = heat_exchanger_conductance_slopes(
        signals -> heat_exchanger_transfer_conductance(transfer, signals_1, signals), component.side_2, side_2, point,
        mode)
    columns = (side_1.nodes[5], side_2.nodes[5])
    add_heat_exchanger_transfer!(residual, jacobian, columns, columns, (point.z[columns[1]], point.z[columns[2]]),
        conductance, (slopes_1, slopes_2))
    add_heat_exchanger_conduction!(residual, jacobian, transfer, component, (side_1, side_2), point)
    return nothing
end

# 노드 사이 전도 같은 추가 열전달. 판 열교환기 (`PlateHeatTransfer`)만 쓴다.
add_heat_exchanger_conduction!(residual, jacobian, transfer, component, side_views, point) = nothing

function evaluate!(residual, jacobian, component::SingleFluidHeatExchanger, view, point, mode)
    side = heat_exchanger_single_side_view(view)
    evaluate!(residual, jacobian, component.side, side, point, mode)
    signals_1 = heat_exchanger_side_signals(component.side, side, point, mode)
    signals_2 = (input(point, view, 1), input(point, view, 2))
    transfer = component.transfer
    conductance = heat_exchanger_transfer_conductance(transfer, signals_1, signals_2)
    slopes = heat_exchanger_conductance_slopes(
        signals -> heat_exchanger_transfer_conductance(transfer, signals, signals_2), component.side, side, point,
        mode)
    rows = (side.nodes[5], port_node(view, 5))
    temperatures = (point.z[rows[1]], across(point, view, 5))
    add_heat_exchanger_transfer!(residual, jacobian, rows, rows, temperatures, conductance, (slopes,))
    return nothing
end

function component_outputs!(y, component::TwoFluidHeatExchanger, view, point, mode)
    n = HEAT_EXCHANGER_SIDE_INTERNALS
    y[view.outputs[1]] = internal(point, view, n)
    y[view.outputs[2]] = internal(point, view, 2n)
    return nothing
end

function component_outputs!(y, component::SingleFluidHeatExchanger, view, point, mode)
    y[view.outputs[1]] = internal(point, view, HEAT_EXCHANGER_SIDE_INTERNALS)
    return nothing
end
