# 작업 508e: Condenser Evaporator (2P-G, TL-2P). 원본은 보호된 .sscp라 공개 문서 식과 PC Simscape 블랙박스 기록
# (2026-12-24, benchmarks/data/simscape_lib_fluid_systems_508e_ce_{2pg,tl2p}.csv)으로 맞췄다
# (docs/reports/508e-condenser-evaporator.md).
#
# 2상 쪽은 2상 인터페이스 (`TwoPhaseHeatExchangerInterface`), 다른 쪽은 507 열교환기 인터페이스 (G 또는 TL)다.
# 두 쪽 모두 쪽 기하 (`HeatExchangerGeometry`, 508d)를 쓰고, 이 부품이 부분 LocalView로 부른다.
# 두 쪽의 열 포트 온도 T_H는 이 부품의 내부 미지수다. 이 부품은 열 Q (2상 → 다른 쪽)를 정하고,
# 2상 인터페이스의 열 포트 절점에 −Q, 다른 쪽 인터페이스의 열 포트 절점에 +Q를 흘린다.
# 2P-G는 2상이 쪽 1 (포트 A1, B1), TL-2P는 열액체가 쪽 1이고 2상이 쪽 2다.
#
# 열 Q = Σ_영역 ε C_min (T_in,2P − T_in,O) + Q_cond (식은 `ce_2p_heat`, 아래 첨자 O는 다른 쪽).
# - 2상 쪽을 입구부터 영역 (액 L, 2상 M, 기체 V)으로 나눈다. 영역 길이 비 z는 그 영역 출구가 영역 경계에 닿는 길이다
#   (경계에 닿지 않으면 남은 길이 전부).
# - 영역 NTU = z / (C_min R), R = 1/(U_2P A_2P) + F_2P/A_2P + R_W + F_O/A_O + 1/(U_O A_O), A = A_W + η A_F.
# - 2상 영역: C_2P = ∞, ε = 1 − e^(−NTU). Nu = a Re_SL^b Pr_SL^c [(A x_o + 1)^(1+b) − (A x_i + 1)^(1+b)]/((1+b) A (x_o − x_i)),
#   A = √(ρ_SL/ρ_SV) − 1 (Cavallini–Zecchin 건도 평균, 기록에서 찾은 √).
# - 단상 영역: C_2P = ṁ c_p (c_p = Pr k/μ), 배치 식 ε (병행, 대향, 교차 4종). Nu는 쪽 기하의 식 (Gnielinski 또는 Colburn).
# - 2상 물성은 영역의 입구 상태와 체적 상태 (영역으로 자름)의 평균이다. 다른 쪽 물성은 입구와 체적 온도에서의 평균이다.
# - 전도 Q_cond = (T_I,2P − T_I,O)/R_cond, R_cond = D_h,2P/(k_SV A_W,2P) + F_2P/A_2P + R_W + F_O/A_O + L_O/(k_O A_W,O).
#   k_SV는 포화 증기 전도도다 (기록: 영역과 무관하게 이 값이 맞는다).

const CONDENSER_EVAPORATOR_ARRANGEMENTS = (:parallel, :counter, :cross)

# 쪽 기하 (508d `HeatExchangerGeometry`)를 쓰는 기체 인터페이스의 반쪽 압력 손실 Δp(ṁ_X)/2.
function gas_interface_half_loss(component::GasHeatExchangerInterface{HeatExchangerGeometry}, mass_flow, density,
        variables)
    viscosity = gas_dynamic_viscosity(component.gas)
    return heat_exchanger_pressure_loss(component.flow, mass_flow, density, viscosity) / 2
end

"""
    CondenserEvaporator2P

Condenser Evaporator (2상과 다른 매질)의 공통 타입이다. other는 다른 쪽 인터페이스 (기체 또는 열액체)다.
`CondenserEvaporator2PG(; ...)`, `CondenserEvaporatorTL2P(; ...)`로 만든다. 출력은 (Q1 [W], Q2 [W], z_L, z_M, z_V)이고
Q1, Q2는 쪽 1, 쪽 2로 들어가는 열이다. 식은 파일 머리말을 본다.
"""
struct CondenserEvaporator2P{O} <: Component
    two_phase::TwoPhaseHeatExchangerInterface
    other::O
    two_phase_first::Bool
    flow_arrangement::Symbol
    cross_flow_arrangement::Symbol
    wall_resistance_K_W::Float64
    mixture_coefficients::NTuple{3,Float64}
end

const CondenserEvaporator2PG = CondenserEvaporator2P{GasHeatExchangerInterface{HeatExchangerGeometry}}
const CondenserEvaporatorTL2P = CondenserEvaporator2P{ThermalLiquidHeatExchangerInterface{HeatExchangerGeometry}}

# 2상 쪽 인터페이스와 공통 매개변수를 검사해 만든다.
function condenser_evaporator_2p(other, two_phase_first, flow_arrangement, cross_flow_arrangement,
        wall_resistance_K_W, two_phase, mixture_coefficients, energy_spec, initial_pressure_Pa, initial_temperature_K,
        initial_quality, initial_enthalpy_J_kg)
    two_phase_geometry = heat_exchanger_geometry(; two_phase...)
    if two_phase_geometry.kind !== :tubes
        throw(ArgumentError("the two-phase side of a condenser evaporator must be tubes"))
    end
    two_phase_side = two_phase_heat_exchanger_interface(two_phase_geometry; energy_spec=energy_spec,
        initial_pressure_Pa=initial_pressure_Pa, initial_temperature_K=initial_temperature_K,
        initial_quality=initial_quality, initial_enthalpy_J_kg=initial_enthalpy_J_kg)
    resistance = Float64(wall_resistance_K_W)
    if resistance < 0
        throw(ArgumentError("wall_resistance_K_W must be nonnegative"))
    end
    coefficients = Tuple(Float64.(mixture_coefficients))
    if length(coefficients) != 3 || coefficients[1] <= 0
        throw(ArgumentError("mixture_coefficients must be (a > 0, b, c)"))
    end
    return CondenserEvaporator2P(two_phase_side, other, two_phase_first,
        heat_exchanger_choice(flow_arrangement, CONDENSER_EVAPORATOR_ARRANGEMENTS, "flow_arrangement"),
        heat_exchanger_choice(cross_flow_arrangement, ENTU_CROSS_ARRANGEMENTS, "cross_flow_arrangement"), resistance,
        coefficients)
end

"""
    CondenserEvaporator2PG(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed, wall_resistance_K_W=0,
        two_phase=(;), gas=(;), mixture_coefficients=(0.05, 0.8, 0.33), energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6,
        gas_initial_pressure_Pa=101325, gas_initial_temperature_K=293.15)

Condenser Evaporator (2P-G)다. 포트는 (A1, A1 에너지, B1, B1 에너지, A2, A2 온도, B2, B2 온도), 상태는 2상 체적
(p, u, ρ_c)과 기체 (p, T)다. Q1은 2상으로, Q2는 기체로 들어가는 열이다.
`two_phase`, `gas`는 쪽마다 `heat_exchanger_geometry`의 키워드다.
기본값은 Simscape 블록과 같다: 두 쪽 모두 관 안 흐름 (25관, 지름 0.05 m, 길이 1 m, Haaland, Gnielinski).
2상 쪽은 관 흐름 (`flow_geometry=:tubes`)만 받는다. `heat_spec=:colburn`이면 단상 영역은 Colburn
(`colburn_coefficients`), 2상 영역은 언제나 `mixture_coefficients`의 Cavallini–Zecchin 식이다.
`cross_flow_arrangement`의 첫 글자는 2상 쪽, 둘째는 기체 쪽이다.
"""
function CondenserEvaporator2PG(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed,
        wall_resistance_K_W=0, two_phase=(;), gas=(;), mixture_coefficients=(0.05, 0.8, 0.33),
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_enthalpy_J_kg=1.5e6, gas_initial_pressure_Pa=101325, gas_initial_temperature_K=293.15)
    gas_geometry = heat_exchanger_geometry(; gas...)
    interface = GasHeatExchangerInterface(gas_geometry, gas_geometry.volume_m3, 1e-4,
        positive_liquid_parameter(gas_initial_pressure_Pa, :gas_initial_pressure_Pa),
        positive_liquid_parameter(gas_initial_temperature_K, :gas_initial_temperature_K), DEFAULT_GAS)
    return condenser_evaporator_2p(interface, true, flow_arrangement, cross_flow_arrangement, wall_resistance_K_W,
        two_phase, mixture_coefficients, energy_spec, initial_pressure_Pa, initial_temperature_K, initial_quality,
        initial_enthalpy_J_kg)
end

"""
    CondenserEvaporatorTL2P(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed, wall_resistance_K_W=0,
        liquid=(;), two_phase=(;), mixture_coefficients=(0.05, 0.8, 0.33), liquid_initial_pressure_Pa=101325,
        liquid_initial_temperature_K=293.15, energy_spec=:temperature, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6)

Condenser Evaporator (TL-2P)다. 포트는 (A1, A1 온도, B1, B1 온도, A2, A2 에너지, B2, B2 에너지), 상태는 열액체
(p, T)와 2상 체적 (p, u, ρ_c)다. Q1은 열액체로, Q2는 2상으로 들어가는 열이다.
`liquid`, `two_phase`는 쪽마다 `heat_exchanger_geometry`의 키워드다 (기본값은 `CondenserEvaporator2PG`와 같다).
`cross_flow_arrangement`의 첫 글자는 열액체 쪽, 둘째는 2상 쪽이다.
"""
function CondenserEvaporatorTL2P(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed,
        wall_resistance_K_W=0, liquid=(;), two_phase=(;), mixture_coefficients=(0.05, 0.8, 0.33),
        liquid_initial_pressure_Pa=101325, liquid_initial_temperature_K=293.15, energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6)
    liquid_geometry = heat_exchanger_geometry(; liquid...)
    interface = ThermalLiquidHeatExchangerInterface(liquid_geometry, liquid_geometry.volume_m3, 0.0,
        positive_liquid_parameter(liquid_initial_pressure_Pa, :liquid_initial_pressure_Pa),
        positive_liquid_parameter(liquid_initial_temperature_K, :liquid_initial_temperature_K), DEFAULT_THERMAL_LIQUID)
    return condenser_evaporator_2p(interface, false, flow_arrangement, cross_flow_arrangement, wall_resistance_K_W,
        two_phase, mixture_coefficients, energy_spec, initial_pressure_Pa, initial_temperature_K, initial_quality,
        initial_enthalpy_J_kg)
end

# 쪽 번호 (1, 2)에서 2상 쪽과 다른 쪽의 포트 시작 (0 또는 4).
ce_two_phase_port_offset(component::CondenserEvaporator2P) = component.two_phase_first ? 0 : 4
ce_other_port_offset(component::CondenserEvaporator2P) = component.two_phase_first ? 4 : 0

function with_domain_parameters(component::CondenserEvaporator2P, port_parameters)
    two_phase_ports = ce_two_phase_port_offset(component) .+ (1:4)
    other_ports = ce_other_port_offset(component) .+ (1:4)
    two_phase_side = with_domain_parameters(component.two_phase, (port_parameters[two_phase_ports]..., nothing))
    other = with_domain_parameters(component.other, (port_parameters[other_ports]..., nothing))
    return CondenserEvaporator2P(two_phase_side, other, component.two_phase_first, component.flow_arrangement,
        component.cross_flow_arrangement, component.wall_resistance_K_W, component.mixture_coefficients)
end

function port_domains(component::CondenserEvaporator2P)
    two_phase_ports = port_domains(component.two_phase)[1:4]
    other_ports = port_domains(component.other)[1:4]
    return component.two_phase_first ? (two_phase_ports..., other_ports...) : (other_ports..., two_phase_ports...)
end

function port_node_suffixes(component::CondenserEvaporator2P)
    two_phase_ports = port_node_suffixes(component.two_phase)[1:4]
    other_ports = port_node_suffixes(component.other)[1:4]
    return component.two_phase_first ? (two_phase_ports..., other_ports...) : (other_ports..., two_phase_ports...)
end

port_parameter_group(::CondenserEvaporator2P, port) = port <= 4 ? 1 : 2
component_states(::CondenserEvaporator2P) = 5
component_internals(::CondenserEvaporator2P) = 14
component_outputs(::CondenserEvaporator2P) = 5
has_state_dependent_coefficients(::CondenserEvaporator2P) = true
is_linear(::CondenserEvaporator2P) = false

function initial_states(component::CondenserEvaporator2P)
    two_phase_states = initial_states(component.two_phase)
    other_states = initial_states(component.other)
    return component.two_phase_first ? vcat(two_phase_states, other_states) : vcat(other_states, two_phase_states)
end

function initial_internals(component::CondenserEvaporator2P)
    temperature = component.other.initial_temperature_K
    two_phase_internals = vcat(initial_internals(component.two_phase), temperature)
    other_internals = vcat(initial_internals(component.other), temperature)
    if component.two_phase_first
        return vcat(two_phase_internals, other_internals)
    end
    return vcat(other_internals, two_phase_internals)
end

# 부품 안 번호: 2상 쪽은 내부 6개 (인터페이스 5 + T_H), 상태 3개, 다른 쪽은 내부 8개 (7 + T_H), 상태 2개.
# 쪽 1이 앞에 온다. 반환: (2상 내부, 2상 T_H, 다른 쪽 내부, 다른 쪽 T_H, 2상 상태, 다른 쪽 상태) [부품 안 번호].
function ce_layout(component::CondenserEvaporator2P)
    if component.two_phase_first
        return (1:5, 6, 7:13, 14, 1:3, 4:5)
    end
    return (9:13, 14, 1:7, 8, 3:5, 1:2)
end

# 2상 인터페이스의 LocalView: 2상 포트 4개와 T_H, 인터페이스 내부 5개, 상태 3개.
function ce_2p_side_view(component::CondenserEvaporator2P, view)
    internals, heat, _, _, states, _ = ce_layout(component)
    offset = ce_two_phase_port_offset(component)
    nodes = [port_node(view, offset + k) for k in 1:4]
    push!(nodes, view.internals[heat])
    return LocalView(nodes, view.internals[internals], view.states[states], 1:0, 1:0, 1:0)
end

# 다른 쪽 인터페이스의 LocalView: 포트 4개와 T_H, 인터페이스 내부 7개, 상태 2개.
function ce_other_view(component::CondenserEvaporator2P, view)
    _, _, internals, heat, _, states = ce_layout(component)
    offset = ce_other_port_offset(component)
    nodes = [port_node(view, offset + k) for k in 1:4]
    push!(nodes, view.internals[heat])
    return LocalView(nodes, view.internals[internals], view.states[states], 1:0, 1:0, 1:0)
end

function limit_newton_step!(component::CondenserEvaporator2P, view, point, step)
    limit_newton_step!(component.two_phase, ce_2p_side_view(component, view), point, step)
    limit_newton_step!(component.other, ce_other_view(component, view), point, step)
    return nothing
end

newton_step_scale(component::CondenserEvaporator2P, view, p, step) =
    newton_step_scale(component.other, ce_other_view(component, view), p, step)

"""
    ce_other_properties(other, pressure_Pa, inlet_K, volume_K) -> (μ, k, Pr, c_p)

다른 쪽 물성 [Pa·s, W/(m·K), 1, J/(kg·K)]이다. 기체는 일정 물성, 열액체는 입구와 체적 온도에서의 평균이다.
"""
function ce_other_properties(other::GasHeatExchangerInterface, pressure_Pa, inlet_K, volume_K)
    gas = other.gas
    viscosity = gas_dynamic_viscosity(gas)
    conductivity = gas_conductivity(gas)
    specific_heat = gas_specific_heat(gas)
    return viscosity, conductivity, specific_heat * viscosity / conductivity, specific_heat
end

function ce_other_properties(other::ThermalLiquidHeatExchangerInterface, pressure_Pa, inlet_K, volume_K)
    fluid = other.fluid
    average(property) = (property(fluid, inlet_K, pressure_Pa).value + property(fluid, volume_K, pressure_Pa).value) / 2
    return average(tl_dynamic_viscosity), average(tl_conductivity), average(tl_prandtl), average(tl_specific_heat)
end

# 2상 상태 (u, p)의 비엔탈피 [J/kg]와 온도 [K].
function ce_2p_enthalpy(fluid, u, p)
    unorm = first(two_phase_normalized_energy(fluid, u, p))
    return u + p * two_phase_specific_volume(fluid, unorm, p)
end

ce_2p_temperature(fluid, u, p) = two_phase_temperature(fluid, first(two_phase_normalized_energy(fluid, u, p)), p)

# 2상 상태 u의 (μ, k, Pr) [Pa·s, W/(m·K), 1]. μ는 동점성 × 밀도 표에서 읽는다.
function ce_2p_transport(component::CondenserEvaporator2P, u, p)
    fluid = component.two_phase.fluid
    unorm = first(two_phase_normalized_energy(fluid, u, p))
    viscosity = three_zone_lookup(fluid, component.two_phase.viscosity_table, unorm, p)
    return viscosity, three_zone_lookup(fluid, fluid.conductivity_W_mK, unorm, p),
        three_zone_lookup(fluid, fluid.prandtl, unorm, p)
end

# 영역 effectiveness. capacity_1 = Inf이면 2상 영역 (ε = 1 − e^(−NTU)).
function ce_2p_effectiveness(component::CondenserEvaporator2P, ntu, capacity_1, capacity_2)
    if isinf(capacity_1)
        return 1 - exp(-ntu)
    end
    ratio = min(capacity_1, capacity_2) / max(capacity_1, capacity_2)
    arrangement = component.flow_arrangement
    if arrangement === :parallel
        return entu_parallel_flow(ntu, ratio)
    elseif arrangement === :counter
        return entu_counter_flow(ntu, min(ratio, 0.999999))
    end
    # 교차류 배치 이름은 (쪽 1, 쪽 2) 순서다. capacity_1은 2상 쪽이다.
    two_phase_smaller = capacity_1 < capacity_2
    minimum_first = component.two_phase_first ? two_phase_smaller : !two_phase_smaller
    return entu_cross_flow(ntu, ratio, component.cross_flow_arrangement, minimum_first)
end

"""
    ce_2p_zone(component, fluid, kind, flow_1, inlet_u, volume_u, pressure, rest_resistance) -> (C_1 [W/K], R [K/W])

영역 하나 (kind = :liquid, :mixture, :vapor)의 2상 쪽 열용량률과 전체 열저항 (길이 전부)이다.
물성은 영역으로 자른 입구 상태와 체적 상태의 평균이다.
"""
function ce_2p_zone(component::CondenserEvaporator2P, fluid, kind, flow_1, inlet_u, volume_u, pressure,
        rest_resistance)
    geometry = component.two_phase.flow
    liquid_u, vapor_u = two_phase_saturation_energies(fluid, pressure)
    area = heat_exchanger_geometry_area(geometry)
    if kind === :mixture
        a, b, c = component.mixture_coefficients
        liquid_volume = two_phase_specific_volume(fluid, 0.0, pressure)
        vapor_volume = two_phase_specific_volume(fluid, 1.0, pressure)
        liquid_h = liquid_u + pressure * liquid_volume
        vapor_h = vapor_u + pressure * vapor_volume
        quality(u) = clamp((ce_2p_enthalpy(fluid, u, pressure) - liquid_h) / (vapor_h - liquid_h), 0.0, 1.0)
        quality_in = quality(inlet_u)
        quality_out = quality(volume_u)
        growth = sqrt(vapor_volume / liquid_volume) - 1
        # 건도 폭이 작으면 빼기의 반올림 잡음이 커서 (폭 1e-9에서 상대 1e-7) 시작 Newton이 두 점을 오간다.
        # 그때는 가운데 건도 x_m의 전개 g(x_m) + g''(x_m) Δx²/24, g(x) = (A x + 1)^b를 쓴다 (나머지 Δx⁴).
        if abs(quality_out - quality_in) < 1e-3
            middle = growth * (quality_in + quality_out) / 2 + 1
            width = quality_out - quality_in
            factor = middle^b + b * (b - 1) * growth^2 * middle^(b - 2) * width^2 / 24
        else
            factor = ((growth * quality_out + 1)^(1 + b) - (growth * quality_in + 1)^(1 + b)) /
                ((1 + b) * growth * (quality_out - quality_in))
        end
        viscosity, conductivity, prandtl = ce_2p_transport(component, liquid_u, pressure)
        reynolds = heat_exchanger_reynolds(geometry, flow_1, viscosity)
        coefficient = max(a * reynolds^b * prandtl^c * factor * conductivity / geometry.hydraulic_diameter_m, 1.0)
        return Inf, 1 / (coefficient * area) + rest_resistance
    end
    clip(u) = kind === :liquid ? min(u, liquid_u) : max(u, vapor_u)
    inlet = ce_2p_transport(component, clip(inlet_u), pressure)
    volume = ce_2p_transport(component, clip(volume_u), pressure)
    viscosity, conductivity, prandtl = map((x, y) -> (x + y) / 2, inlet, volume)
    coefficient = heat_exchanger_heat_coefficient(geometry, flow_1, viscosity, conductivity, prandtl)
    return abs(flow_1) * prandtl * conductivity / viscosity, 1 / (coefficient * area) + rest_resistance
end

ce_2p_zone_kind(u, liquid_u, vapor_u) = u < liquid_u ? :liquid : u > vapor_u ? :vapor : :mixture

"""
    ce_2p_heat(component, flow_1, inlet_u, pressure_1, volume_u, flow_2, other_inlet_K, other_K, other_pressure_Pa)
        -> NamedTuple

2상에서 다른 쪽으로 가는 열 Q [W]와 영역 길이 비 (z_L, z_M, z_V)다. 아래 첨자 1은 2상 쪽, 2는 다른 쪽이다.
식은 파일 머리말을 본다.
"""
function ce_2p_heat(component::CondenserEvaporator2P, flow_1, inlet_u, pressure_1, volume_u, flow_2, other_inlet_K,
        other_K, other_pressure_Pa)
    fluid = component.two_phase.fluid
    geometry_1 = component.two_phase.flow
    geometry_2 = component.other.flow
    area_1 = heat_exchanger_geometry_area(geometry_1)
    area_2 = heat_exchanger_geometry_area(geometry_2)
    viscosity_2, conductivity_2, prandtl_2, specific_heat_2 = ce_other_properties(component.other,
        other_pressure_Pa, other_inlet_K, other_K)
    other_U = heat_exchanger_heat_coefficient(geometry_2, flow_2, viscosity_2, conductivity_2, prandtl_2)
    fouling = geometry_1.fouling_m2K_W / area_1 + component.wall_resistance_K_W + geometry_2.fouling_m2K_W / area_2
    rest_resistance = fouling + 1 / (other_U * area_2)
    capacity_2 = abs(flow_2) * specific_heat_2
    liquid_u, vapor_u = two_phase_saturation_energies(fluid, pressure_1)
    liquid_h = liquid_u + pressure_1 * two_phase_specific_volume(fluid, 0.0, pressure_1)
    vapor_h = vapor_u + pressure_1 * two_phase_specific_volume(fluid, 1.0, pressure_1)
    fractions = Dict(:liquid => 0.0, :mixture => 0.0, :vapor => 0.0)
    heat = 0.0
    remaining = 1.0
    zone_u = inlet_u
    zone_h = ce_2p_enthalpy(fluid, inlet_u, pressure_1)
    for _ in 1:3
        # 한 쪽이라도 흐르지 않으면 대류 열은 없다 (전도만 남는다).
        if remaining <= 0 || flow_1 == 0 || capacity_2 == 0
            break
        end
        kind = ce_2p_zone_kind(zone_u, liquid_u, vapor_u)
        capacity_1, resistance = ce_2p_zone(component, fluid, kind, flow_1, zone_u, volume_u, pressure_1,
            rest_resistance)
        smaller = min(capacity_1, capacity_2)
        zone_K = ce_2p_temperature(fluid, zone_u, pressure_1)
        difference = zone_K - other_inlet_K
        zone_heat(z) = ce_2p_effectiveness(component, z / (smaller * resistance), capacity_1, capacity_2) * smaller *
            difference
        full = zone_heat(remaining)
        # 영역 경계: 냉각이면 아래 경계, 가열이면 위 경계.
        if difference > 0
            boundary_h = kind === :vapor ? vapor_h : kind === :mixture ? liquid_h : -Inf
        else
            boundary_h = kind === :liquid ? liquid_h : kind === :mixture ? vapor_h : Inf
        end
        outlet_h = zone_h - full / abs(flow_1)
        crosses = difference > 0 ? outlet_h < boundary_h : outlet_h > boundary_h
        if !crosses
            fractions[kind] += remaining
            heat += full
            break
        end
        # 경계까지의 길이 z: zone_heat(z) = ṁ (h_zone − h_boundary), 이분법.
        target = abs(flow_1) * (zone_h - boundary_h)
        lower = 0.0
        upper = remaining
        for _ in 1:60
            middle = (lower + upper) / 2
            if abs(zone_heat(middle)) < abs(target)
                lower = middle
            else
                upper = middle
            end
        end
        length = (lower + upper) / 2
        fractions[kind] += length
        heat += target
        remaining -= length
        zone_h = boundary_h
        zone_u = boundary_h == liquid_h ? liquid_u - 1.0 * sign(difference) : vapor_u - 1.0 * sign(difference)
    end
    # 두 체적 사이 전도 (k_SV).
    vapor_conductivity = three_zone_lookup(fluid, fluid.conductivity_W_mK, 1.0, pressure_1)
    conduction_resistance = geometry_1.conduction_length_m / (vapor_conductivity * geometry_1.wall_area_m2) + fouling +
        geometry_2.conduction_length_m / (conductivity_2 * geometry_2.wall_area_m2)
    volume_K = ce_2p_temperature(fluid, volume_u, pressure_1)
    total = heat + (volume_K - other_K) / conduction_resistance
    return (heat_W=total, fractions=(fractions[:liquid], fractions[:mixture], fractions[:vapor]))
end

# 열 계산에 쓰는 z 열: 2상 ṁ_A, u_A, u_B, 다른 쪽 ṁ_A, T_H (다른 쪽 입구 온도).
function ce_2p_heat_columns(component::CondenserEvaporator2P, view)
    two_phase_internals, _, other_internals, other_heat, _, _ = ce_layout(component)
    offset = ce_two_phase_port_offset(component)
    return (view.internals[first(two_phase_internals)], port_node(view, offset + 2), port_node(view, offset + 4),
        view.internals[first(other_internals)], view.internals[other_heat])
end

function ce_2p_heat_at(component::CondenserEvaporator2P, view, point, values)
    fluid = component.two_phase.fluid
    _, _, _, _, two_phase_states, other_states = ce_layout(component)
    flow_1 = values[1]
    pressure_1 = point.x[view.states[first(two_phase_states)]]
    volume_u = point.x[view.states[first(two_phase_states) + 1]]
    other_pressure = point.x[view.states[first(other_states)]]
    other_K = point.x[view.states[first(other_states) + 1]]
    # 2상 입구: 풍상 무게 (문턱 2 μ_SV S/D_h).
    viscosity = first(ce_2p_transport(component, two_phase_saturation_energies(fluid, pressure_1)[2], pressure_1))
    geometry = component.two_phase.flow
    threshold = 2 * viscosity * geometry.area_m2 / geometry.hydraulic_diameter_m
    weight = heat_exchanger_upwind_weight(flow_1, threshold)
    inlet_u = weight * values[2] + (1 - weight) * values[3]
    return ce_2p_heat(component, flow_1, inlet_u, pressure_1, volume_u, values[4], values[5], other_K, other_pressure)
end

function ce_2p_heat_result(component::CondenserEvaporator2P, view, point)
    columns = ce_2p_heat_columns(component, view)
    return ce_2p_heat_at(component, view, point, map(column -> point.z[column], columns))
end

function evaluate!(residual, jacobian, component::CondenserEvaporator2P, view, point, mode)
    evaluate!(residual, jacobian, component.two_phase, ce_2p_side_view(component, view), point, mode)
    evaluate!(residual, jacobian, component.other, ce_other_view(component, view), point, mode)
    # 열: 2상 열 포트 절점 행에 +Q (인터페이스로 −Q), 다른 쪽 열 포트 절점 행에 −Q (인터페이스로 +Q).
    # 기울기는 중앙 차분.
    columns = ce_2p_heat_columns(component, view)
    values = collect(map(column -> point.z[column], columns))
    heat = ce_2p_heat_at(component, view, point, values).heat_W
    _, two_phase_heat, _, other_heat, _, _ = ce_layout(component)
    side_row = view.internals[two_phase_heat]
    other_row = view.internals[other_heat]
    residual[side_row] += heat
    residual[other_row] -= heat
    for (j, column) in enumerate(columns)
        value = values[j]
        delta = 1e-6 * max(abs(value), j == 1 || j == 4 ? 1e-3 : 1.0)
        values[j] = value + delta
        upper = ce_2p_heat_at(component, view, point, values).heat_W
        values[j] = value - delta
        lower = ce_2p_heat_at(component, view, point, values).heat_W
        values[j] = value
        slope = (upper - lower) / (2 * delta)
        add_jacobian!(jacobian, side_row, column, slope)
        add_jacobian!(jacobian, other_row, column, -slope)
    end
    return nothing
end

function state_derivatives!(dx, component::CondenserEvaporator2P, view, point, mode)
    state_derivatives!(dx, component.two_phase, ce_2p_side_view(component, view), point, mode)
    state_derivatives!(dx, component.other, ce_other_view(component, view), point, mode)
    return nothing
end

function component_outputs!(y, component::CondenserEvaporator2P, view, point, mode)
    result = ce_2p_heat_result(component, view, point)
    # Q는 2상에서 다른 쪽으로 간다. 출력은 쪽 1, 쪽 2로 들어가는 열이다.
    sign_1 = component.two_phase_first ? -1 : 1
    y[view.outputs[1]] = sign_1 * result.heat_W
    y[view.outputs[2]] = -sign_1 * result.heat_W
    for k in 1:3
        y[view.outputs[2 + k]] = result.fractions[k]
    end
    return nothing
end
