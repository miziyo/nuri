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
# - 영역 NTU = z / ((C_min + c₀) R), C_r = (C_min + c₀)/(C_max + c₀), c₀ = (k_SV S/D + k_O S_O/D_O)/2, R = 1/(U_2P A_2P) + F_2P/A_2P + R_W + F_O/A_O + 1/(U_O A_O), A = A_W + η A_F.
# - 2상 영역: C_2P = ∞, ε = 1 − e^(−NTU). Nu = a Re_SL^b Pr_SL^c [(A x_o + 1)^(1+b) − (A x_i + 1)^(1+b)]/((1+b) A (x_o − x_i)),
#   A = √(ρ_SL/ρ_SV) − 1 (Cavallini–Zecchin 건도 평균, 기록에서 찾은 √).
# - 단상 영역: C_2P = ṁ c_p (c_p = Pr k/μ), 배치 식 ε (병행, 대향, 교차 4종). Nu는 쪽 기하의 식 (Gnielinski 또는 Colburn).
# - 2상 물성은 영역의 입구 상태와 체적 상태 (영역으로 자름)의 비내부에너지 평균에서 읽는다. 다른 쪽 물성은 입구와 체적 온도에서의 평균이다.
# - 전도 Q_cond = (T_I,2P − T_I,O)/R_cond, R_cond = D_h,2P/(k_SV A_W,2P) + F_2P/A_2P + R_W + F_O/A_O + L_O/(k_O A_W,O).
#   k_SV는 포화 증기 전도도다 (기록: 영역과 무관하게 이 값이 맞는다).

const CONDENSER_EVAPORATOR_ARRANGEMENTS = (:parallel, :counter, :cross)

# 쪽 기하 (508d `HeatExchangerGeometry`)를 쓰는 기체 인터페이스의 반쪽 압력 손실 Δp(ṁ_X)/2.
function gas_interface_half_loss(component::GasHeatExchangerInterface{HeatExchangerGeometry}, mass_flow, density,
        variables)
    viscosity = gas_dynamic_viscosity(component.gas)
    return heat_exchanger_pressure_loss(component.flow, mass_flow, density, viscosity) / 2
end

# Condenser Evaporator 블록 공통 상위 타입. 필드 two_phase, flow_arrangement, cross_flow_arrangement, two_phase_first,
# wall_resistance_K_W, mixture_coefficients를 가진다 (2상 영역 걷기 함수가 쓴다).
abstract type AbstractCondenserEvaporator2P <: Component end

"""
    CondenserEvaporator2P

Condenser Evaporator (2상과 다른 매질)의 공통 타입이다. other는 다른 쪽 인터페이스 (기체 또는 열액체)다.
`CondenserEvaporator2PG(; ...)`, `CondenserEvaporatorTL2P(; ...)`로 만든다. 출력은 (Q1 [W], Q2 [W], z_L, z_M, z_V)이고
Q1, Q2는 쪽 1, 쪽 2로 들어가는 열이다. 식은 파일 머리말을 본다.
"""
struct CondenserEvaporator2P{O} <: AbstractCondenserEvaporator2P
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

# 2상 쪽 인터페이스와 공통 매개변수를 검사해 만든다. two_phase는 관 쪽 기하 키워드 (NamedTuple) 또는 이미 만든
# 2상 인터페이스 (판)다.
function condenser_evaporator_2p(other, two_phase_first, flow_arrangement, cross_flow_arrangement,
        wall_resistance_K_W, two_phase, mixture_coefficients, energy_spec, initial_pressure_Pa, initial_temperature_K,
        initial_quality, initial_enthalpy_J_kg)
    if two_phase isa TwoPhaseHeatExchangerInterface
        two_phase_side = two_phase
    else
        two_phase_geometry = heat_exchanger_geometry(; two_phase...)
        if two_phase_geometry.kind !== :tubes
            throw(ArgumentError("the two-phase side of a condenser evaporator must be tubes"))
        end
        two_phase_side = two_phase_heat_exchanger_interface(two_phase_geometry; energy_spec=energy_spec,
            initial_pressure_Pa=initial_pressure_Pa, initial_temperature_K=initial_temperature_K,
            initial_quality=initial_quality, initial_enthalpy_J_kg=initial_enthalpy_J_kg)
    end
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

const PlateCondenserEvaporatorTL2P = CondenserEvaporator2P{ThermalLiquidHeatExchangerInterface{PlateFlowModel}}

"""
    PlateCondenserEvaporatorTL2P(; flow_arrangement=:counter, plate_count=25, plate_length_m=1, plate_width_m=0.5,
        plate_spacing_m=5e-3, corrugation=:enlargement_factor, enlargement_factor=1.17, chevron_angle_deg=60,
        depth_pitch_ratio=0.28, plate_resistance=false, plate_thickness_m=5e-4, plate_conductivity_W_mK=15,
        port_area_m2=0.01, liquid=(;), two_phase=(;), mixture_coefficients=(1.875, 0.445, 0.333),
        liquid_initial_pressure_Pa=101325, liquid_initial_temperature_K=293.15, energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6)

Plate Condenser Evaporator (TL-2P)다. 포트·상태·출력은 `CondenserEvaporatorTL2P`와 같다 (열액체가 쪽 1).
판 기하는 508c `PlateHeatExchangerTLTL`과 같다 (`plate_geometry`). `liquid`, `two_phase`는 쪽마다 판 유동 키워드다:
`loss_spec` (:martin, :friction_factor), `friction_factor`, `manifold_loss_coefficient`, `heat_spec` (:martin, :colburn),
`colburn_coefficients`, `martin_coefficients`, `fouling_m2K_W`. 2상 혼합 영역은 Longo 꼴
Nu = a φ Re_SL^b Pr_SL^c (건도 평균)이고 계수는 `mixture_coefficients`다. 배치는 `:counter`, `:parallel`이다.
"""
function PlateCondenserEvaporatorTL2P(; flow_arrangement=:counter, plate_count=25, plate_length_m=1,
        plate_width_m=0.5, plate_spacing_m=5e-3, corrugation=:enlargement_factor, enlargement_factor=1.17,
        chevron_angle_deg=60, depth_pitch_ratio=0.28, plate_resistance=false, plate_thickness_m=5e-4,
        plate_conductivity_W_mK=15, port_area_m2=0.01, liquid=(;), two_phase=(;),
        mixture_coefficients=(1.875, 0.445, 0.333), liquid_initial_pressure_Pa=101325,
        liquid_initial_temperature_K=293.15, energy_spec=:temperature, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6)
    arrangement = liquid_choice(flow_arrangement, :flow_arrangement, (:counter, :parallel))
    geometry = plate_geometry(; plate_count=plate_count, plate_length_m=plate_length_m, plate_width_m=plate_width_m,
        plate_spacing_m=plate_spacing_m, corrugation=corrugation, enlargement_factor=enlargement_factor,
        depth_pitch_ratio=depth_pitch_ratio)
    angle = deg2rad(positive_liquid_parameter(chevron_angle_deg, :chevron_angle_deg))
    port_area = positive_liquid_parameter(port_area_m2, :port_area_m2)
    liquid_side, _ = plate_side(geometry, angle, port_area; initial_pressure_Pa=liquid_initial_pressure_Pa,
        initial_temperature_K=liquid_initial_temperature_K, liquid...)
    two_phase_model = plate_flow_model(geometry, angle, port_area; two_phase...)
    two_phase_side = two_phase_heat_exchanger_interface(two_phase_model; volume_m3=geometry.volume_m3,
        energy_spec=energy_spec, initial_pressure_Pa=initial_pressure_Pa, initial_temperature_K=initial_temperature_K,
        initial_quality=initial_quality, initial_enthalpy_J_kg=initial_enthalpy_J_kg)
    wall = 0.0
    if plate_resistance
        wall = positive_liquid_parameter(plate_thickness_m, :plate_thickness_m) /
               (geometry.plate_count * geometry.length_m * geometry.width_m *
                positive_liquid_parameter(plate_conductivity_W_mK, :plate_conductivity_W_mK))
    end
    return condenser_evaporator_2p(liquid_side, false, arrangement, :unmixed_unmixed, wall, two_phase_side,
        mixture_coefficients, energy_spec, initial_pressure_Pa, initial_temperature_K, initial_quality,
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
function ce_2p_transport(component::AbstractCondenserEvaporator2P, u, p)
    fluid = component.two_phase.fluid
    unorm = first(two_phase_normalized_energy(fluid, u, p))
    viscosity = three_zone_lookup(fluid, component.two_phase.viscosity_table, unorm, p)
    return viscosity, three_zone_lookup(fluid, fluid.conductivity_W_mK, unorm, p),
        three_zone_lookup(fluid, fluid.prandtl, unorm, p)
end

# 영역 effectiveness. capacity_1 = Inf이면 2상 영역 (ε = 1 − e^(−NTU)).
function ce_2p_effectiveness(component::AbstractCondenserEvaporator2P, ntu, capacity_1, capacity_2)
    if isinf(capacity_1)
        return 1 - exp(-ntu)
    end
    ratio = min(capacity_1, capacity_2) / max(capacity_1, capacity_2)
    arrangement = component.flow_arrangement
    if arrangement === :parallel
        return entu_parallel_flow(ntu, ratio)
    elseif arrangement === :counter
        return entu_counter_flow(ntu, min(ratio, CE_COUNTER_RATIO_LIMIT))
    end
    # 교차류 배치 이름은 (쪽 1, 쪽 2) 순서다. capacity_1은 2상 쪽이다.
    two_phase_smaller = capacity_1 < capacity_2
    minimum_first = component.two_phase_first ? two_phase_smaller : !two_phase_smaller
    return entu_cross_flow(ntu, ratio, component.cross_flow_arrangement, minimum_first)
end

"""
    ce_2p_zone(component, fluid, kind, flow_1, inlet_u, volume_u, pressure, rest_resistance) -> (C_1 [W/K], R [K/W])

영역 하나 (kind = :liquid, :mixture, :vapor)의 2상 쪽 열용량률과 전체 열저항 (길이 전부)이다.
물성은 영역으로 자른 입구 상태와 체적 상태의 비내부에너지 평균에서 읽는다.
"""
function ce_2p_zone(component::AbstractCondenserEvaporator2P, fluid, kind, flow_1, inlet_u, volume_u, pressure,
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
        multiplier = two_phase_mixture_multiplier(geometry)
        coefficient = max(multiplier * a * reynolds^b * prandtl^c * factor * conductivity / geometry.hydraulic_diameter_m,
            1.0)
        return Inf, 1 / (coefficient * area) + rest_resistance
    end
    clip(u) = kind === :liquid ? min(u, liquid_u) : max(u, vapor_u)
    viscosity, conductivity, prandtl = ce_2p_transport(component, (clip(inlet_u) + clip(volume_u)) / 2, pressure)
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
    area_2 = heat_exchanger_geometry_area(geometry_2)
    viscosity_2, conductivity_2, prandtl_2, specific_heat_2 = ce_other_properties(component.other,
        other_pressure_Pa, other_inlet_K, other_K)
    other_U = heat_exchanger_heat_coefficient(geometry_2, flow_2, viscosity_2, conductivity_2, prandtl_2)
    fouling = ce_2p_fouling(component, geometry_2)
    vapor_conductivity = three_zone_lookup(fluid, fluid.conductivity_W_mK, 1.0, pressure_1)
    floor = heat_exchanger_capacity_floor(geometry_1, vapor_conductivity, geometry_2, conductivity_2)
    convection = ce_2p_convection(component, flow_1, inlet_u, pressure_1, volume_u, abs(flow_2) * specific_heat_2,
        floor, fouling + 1 / (other_U * area_2), other_inlet_K)
    # 두 체적 사이 전도 (k_SV).
    conduction_resistance = heat_exchanger_conduction_resistance(geometry_1, vapor_conductivity) + fouling +
        heat_exchanger_conduction_resistance(geometry_2, conductivity_2)
    volume_K = ce_2p_temperature(fluid, volume_u, pressure_1)
    total = convection.heat_W + (volume_K - other_K) / conduction_resistance
    return (heat_W=total, fractions=convection.fractions)
end

# 벽과 오염 저항 F_2P/A_2P + R_W + F_O/A_O [K/W].
function ce_2p_fouling(component::AbstractCondenserEvaporator2P, geometry_2)
    geometry_1 = component.two_phase.flow
    return geometry_1.fouling_m2K_W / heat_exchanger_geometry_area(geometry_1) + component.wall_resistance_K_W +
        geometry_2.fouling_m2K_W / heat_exchanger_geometry_area(geometry_2)
end

"""
    ce_2p_convection(component, flow_1, inlet_u, pressure_1, volume_u, capacity_2, floor, rest_resistance,
        other_inlet_K) -> NamedTuple

2상 쪽 대류 열 Q [W], 영역 길이 비, 영역마다의 열이다. capacity_2는 다른 쪽 열용량률 [W/K], floor는 NTU와 C_r의
열용량률에 더하는 바닥값 c₀ [W/K], rest_resistance는 2상 대류를 뺀 열저항 (오염, 벽, 다른 쪽 대류) [K/W],
other_inlet_K는 다른 쪽 입구 온도다. 관 블록은 영역을 입구부터 걷고 (`ce_2p_zone_walk`), 판 블록은 영역 열의 비를
엔탈피 변화의 비로 정한다 (`ce_2p_share_heat`).
"""
ce_2p_convection(component::AbstractCondenserEvaporator2P, arguments...) = ce_2p_zone_walk(component, arguments...)
ce_2p_convection(component::PlateCondenserEvaporatorTL2P, arguments...) = ce_2p_share_heat(component, arguments...)

"""
    ce_2p_zone_walk(component, flow_1, inlet_u, pressure_1, volume_u, capacity_2, floor, rest_resistance,
        other_inlet_K) -> NamedTuple

관 블록의 영역 걷기다. 모든 영역이 다른 쪽 입구 온도를 본다 (Simscape 기록). 돌려주는 값은 `ce_2p_convection`과 같다.
"""
function ce_2p_zone_walk(component::AbstractCondenserEvaporator2P, flow_1, inlet_u, pressure_1, volume_u, capacity_2,
        floor, rest_resistance, other_inlet_K)
    fluid = component.two_phase.fluid
    zone_heats = [0.0, 0.0, 0.0]
    liquid_u, vapor_u = two_phase_saturation_energies(fluid, pressure_1)
    liquid_h = liquid_u + pressure_1 * two_phase_specific_volume(fluid, 0.0, pressure_1)
    vapor_h = vapor_u + pressure_1 * two_phase_specific_volume(fluid, 1.0, pressure_1)
    fractions = Dict(:liquid => 0.0, :mixture => 0.0, :vapor => 0.0)
    heat = 0.0
    remaining = 1.0
    zone_u = inlet_u
    zone_h = ce_2p_enthalpy(fluid, inlet_u, pressure_1)
    for step in 1:3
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
        zone_heat(z) = ce_2p_effectiveness(component, z / ((smaller + floor) * resistance), capacity_1 + floor,
            capacity_2 + floor) * smaller * difference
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
            zone_heats[step] = full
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
        zone_heats[step] = target
        remaining -= length
        zone_h = boundary_h
        zone_u = boundary_h == liquid_h ? liquid_u - 1.0 * sign(difference) : vapor_u - 1.0 * sign(difference)
    end
    return (heat_W=heat, fractions=(fractions[:liquid], fractions[:mixture], fractions[:vapor]), zone_heats=zone_heats)
end

"""
    ce_2p_share_heat(component, flow_1, inlet_u, pressure_1, volume_u, capacity_2, floor, rest_resistance,
        other_inlet_K) -> NamedTuple

판 블록의 영역 열이다. 입구 상태에서 체적 상태까지 엔탈피가 지나는 영역을 차례로 놓고, 영역 열의 비를 그 영역의
엔탈피 변화의 비로 둔다: Q_k = Q |Δh_k| / |h_in − h_I|. 영역 k가 보는 다른 쪽 온도는 T_in,O에 그보다 다른 쪽 상류에
있는 영역 열을 더한 값이다 (병행류는 앞 영역들, 대향류는 뒤 영역들). 전체 열 Q는 필요한 길이의 합 Σ z_k = 1로 정한다.
한 영역만 지나면 z = 1이다. Q가 ṁ (h_in − h_I)와 같을 필요는 없다: 체적 에너지 식이 포트 섞임과 전도까지 맞춘다
(Simscape 기록의 액, 2상 영역과 1e-4 안, docs/reports/256-condenser-evaporator-accuracy.md).
돌려주는 값은 `ce_2p_convection`과 같다.
"""
function ce_2p_share_heat(component::AbstractCondenserEvaporator2P, flow_1, inlet_u, pressure_1, volume_u, capacity_2,
        floor, rest_resistance, other_inlet_K)
    fluid = component.two_phase.fluid
    zone_heats = [0.0, 0.0, 0.0]
    fractions = [0.0, 0.0, 0.0]
    if flow_1 == 0 || capacity_2 == 0
        return (heat_W=0.0, fractions=Tuple(fractions), zone_heats=zone_heats)
    end
    liquid_u, vapor_u = two_phase_saturation_energies(fluid, pressure_1)
    kinds = (:liquid, :mixture, :vapor)
    first_zone = findfirst(==(ce_2p_zone_kind(inlet_u, liquid_u, vapor_u)), kinds)
    last_zone = findfirst(==(ce_2p_zone_kind(volume_u, liquid_u, vapor_u)), kinds)
    path = first_zone <= last_zone ? (first_zone:last_zone) : (first_zone:-1:last_zone)
    # 영역마다 2상 입구 비내부에너지, 온도, 엔탈피 변화의 비.
    count = length(path)
    inlets = zeros(count)
    outlets = zeros(count)
    for (k, zone) in enumerate(path)
        rising = first_zone <= last_zone
        inlets[k] = k == 1 ? inlet_u : (zone == 2) == rising ? liquid_u : vapor_u
        outlets[k] = k == count ? volume_u : (zone == 2) == rising ? vapor_u : liquid_u
    end
    changes = [abs(ce_2p_enthalpy(fluid, inlets[k], pressure_1) - ce_2p_enthalpy(fluid, outlets[k], pressure_1))
               for k in 1:count]
    shares = count == 1 ? [1.0] : changes ./ sum(changes)
    differences = [ce_2p_temperature(fluid, inlets[k], pressure_1) - other_inlet_K for k in 1:count]
    zones = [ce_2p_zone(component, fluid, kinds[zone], flow_1, inlets[k], volume_u, pressure_1, rest_resistance)
             for (k, zone) in enumerate(path)]
    # 다른 쪽이 영역을 지나는 차례 (병행류는 2상과 같고 대향류는 반대).
    order = component.flow_arrangement === :parallel ? (1:count) : (count:-1:1)
    lengths = [1.0]
    if count > 1
        # 부호: 영역 온도가 모두 다른 쪽 입구 온도의 한쪽에 있어야 열이 흐른다.
        if minimum(differences) * maximum(differences) <= 0
            return (heat_W=0.0, fractions=Tuple(fractions), zone_heats=zone_heats)
        end
        needed(total) = ce_2p_zone_lengths(component, total, order, shares, differences, zones, capacity_2, floor)
        lower = 0.0
        upper = 2 * (capacity_2 + floor) * maximum(abs, differences)
        for _ in 1:CE_SHARE_ITERATIONS
            middle = (lower + upper) / 2
            if sum(needed(middle)) < 1
                lower = middle
            else
                upper = middle
            end
        end
        lengths = needed(lower)
    end
    # 정한 길이에서 영역 열 ε C_min (T_k − T_k,O).
    upstream = 0.0
    for k in order
        capacity_1, resistance = zones[k]
        smaller = min(capacity_1, capacity_2)
        effectiveness = ce_2p_effectiveness(component, lengths[k] / ((smaller + floor) * resistance),
            capacity_1 + floor, capacity_2 + floor)
        zone_heats[k] = effectiveness * smaller * (differences[k] - upstream / capacity_2)
        upstream += zone_heats[k]
        fractions[path[k]] = lengths[k]
    end
    return (heat_W=upstream, fractions=Tuple(fractions), zone_heats=zone_heats)
end

# 전체 열 Q를 정하는 이분법 횟수 (폭의 2⁻⁵⁰배).
const CE_SHARE_ITERATIONS = 50

# 전체 열 크기 total [W]를 영역 비로 나를 때 영역마다 필요한 길이 비. 나를 수 없으면 Inf다.
function ce_2p_zone_lengths(component, total, order, shares, differences, zones, capacity_2, floor)
    lengths = zeros(length(shares))
    upstream = 0.0
    for k in order
        capacity_1, resistance = zones[k]
        smaller = min(capacity_1, capacity_2) + floor
        zone_heat = shares[k] * total
        available = smaller * (abs(differences[k]) - upstream / (capacity_2 + floor))
        ratio = isinf(capacity_1) ? 0.0 : smaller / (max(capacity_1, capacity_2) + floor)
        lengths[k] = zone_heat >= available ? Inf :
            smaller * resistance * ce_2p_transfer_units(component, zone_heat / available, ratio)
        upstream += zone_heat
    end
    return lengths
end

# ε에서 NTU를 구하는 식 (대향류와 병행류, 열용량률 비 0이면 1 − e^(−NTU)의 역). 닿을 수 없는 ε이면 Inf다.
function ce_2p_transfer_units(component, effectiveness, ratio)
    if component.flow_arrangement === :parallel
        rest = 1 - effectiveness * (1 + ratio)
        return rest <= 0 ? Inf : -log(rest) / (1 + ratio)
    end
    limited = min(ratio, CE_COUNTER_RATIO_LIMIT)
    return log((1 - limited * effectiveness) / (1 - effectiveness)) / (1 - limited)
end

# 대향류 식의 0/0을 피하는 열용량률 비의 상한.
const CE_COUNTER_RATIO_LIMIT = 0.999999

# 열 계산에 쓰는 z 열: 2상 ṁ_A, u_A, u_B, 다른 쪽 ṁ_A, T_H (다른 쪽 입구 온도).
function ce_2p_heat_columns(component::CondenserEvaporator2P, view)
    two_phase_internals, _, other_internals, other_heat, _, _ = ce_layout(component)
    offset = ce_two_phase_port_offset(component)
    return (view.internals[first(two_phase_internals)], port_node(view, offset + 2), port_node(view, offset + 4),
        view.internals[first(other_internals)], view.internals[other_heat])
end

# 2상 입구의 풍상 무게 (문턱 2 μ_SV S/D_h).
function ce_2p_inlet_weight(component::AbstractCondenserEvaporator2P, flow_1, pressure_1)
    fluid = component.two_phase.fluid
    viscosity = first(ce_2p_transport(component, two_phase_saturation_energies(fluid, pressure_1)[2], pressure_1))
    geometry = component.two_phase.flow
    threshold = 2 * viscosity * geometry.area_m2 / geometry.hydraulic_diameter_m
    return heat_exchanger_upwind_weight(flow_1, threshold)
end

function ce_2p_heat_at(component::CondenserEvaporator2P, view, point, values)
    fluid = component.two_phase.fluid
    _, _, _, _, two_phase_states, other_states = ce_layout(component)
    flow_1 = values[1]
    pressure_1 = point.x[view.states[first(two_phase_states)]]
    volume_u = point.x[view.states[first(two_phase_states) + 1]]
    other_pressure = point.x[view.states[first(other_states)]]
    other_K = point.x[view.states[first(other_states) + 1]]
    weight = ce_2p_inlet_weight(component, flow_1, pressure_1)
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

# ---------------------------------------------------------------------------------------------------------------------
# Condenser Evaporator (2P-MA). 2상이 쪽 1 (A1, B1), 습공기가 쪽 2 (A2, B2)다.
# 습공기 쪽은 HX (TL-MA)와 같은 부품 안 체적 (p, T, x_w)과 포트 두 개다 (ma_side_* 함수).
# 열은 2P-G와 같은 영역 걷기를 건조·습윤 두 번 한다 (HX (TL-MA)와 같은 규칙).
# - 건조: 다른 쪽 입구 온도 T_in,MA, 열용량률 ṁ c_p, 대류 U_MA.
# - 습윤: 입구 온도 = T_wb, 열용량률 ṁ c_eq, 대류 U_MA c_eq/c_p (T_wb와 c_eq는 `tl_ma_wet_state`, c_eq는 입구와
#   체적의 평균).
# - 습공기 냉각이 큰 쪽 (습공기로 가는 Q가 작은 쪽)을 쓴다.
# - 벽 응결 (습윤일 때): T_wall = T̄_MA + Q (1/(U_MA A_MA) + F_MA/A_MA), T̄_MA는 입구와 체적 온도의 평균,
#   ṁ_cond = ṁ_dry,in (W_in − W_wall)(1 − e^(−NTU_MA)), NTU_MA = U_MA A_MA/(|ṁ| c_p).
# ---------------------------------------------------------------------------------------------------------------------

"""
    CondenserEvaporator2PMA

Condenser Evaporator (2P-MA)다. `CondenserEvaporator2PMA(; ...)`로 만든다.
"""
struct CondenserEvaporator2PMA <: AbstractCondenserEvaporator2P
    two_phase::TwoPhaseHeatExchangerInterface
    air_geometry::HeatExchangerGeometry
    two_phase_first::Bool
    flow_arrangement::Symbol
    cross_flow_arrangement::Symbol
    wall_resistance_K_W::Float64
    mixture_coefficients::NTuple{3,Float64}
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    air_initial_pressure_Pa::Float64
    air_initial_temperature_K::Float64
    humidity_spec::Symbol
    initial_humidity::Float64
    air::MoistAirProperties
end

"""
    CondenserEvaporator2PMA(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_mixed, wall_resistance_K_W=0,
        two_phase=(;), air=(;), mixture_coefficients=(0.05, 0.8, 0.33), energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6,
        air_initial_pressure_Pa=101325, air_initial_temperature_K=293.15, humidity_spec=:relative_humidity,
        initial_humidity=0.5, saturation_humidity=1, condensation_time_constant_s=1e-3)

Condenser Evaporator (2P-MA)다. 포트는 (A1, A1 에너지, B1, B1 에너지, A2 (p, T, x_w), B2 (p, T, x_w)), 상태는 2상 체적
(p, u, ρ_c)과 습공기 체적 (p, T, x_w)이다. 출력은 (Q1 [W], Q2 [W], z_L, z_M, z_V, 응결 [kg/s])이고 Q1은 2상으로,
Q2는 습공기로 들어가는 열이다. `two_phase`, `air`는 쪽마다 `heat_exchanger_geometry`의 키워드다.
기본값은 Simscape 블록과 같다: 2상은 관 안 흐름 (25관, 지름 0.05 m, 길이 1 m), 습공기는 정렬 관군 (5 × 5).
`cross_flow_arrangement`의 첫 글자는 2상 쪽, 둘째는 습공기 쪽이다.
"""
function CondenserEvaporator2PMA(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_mixed,
        wall_resistance_K_W=0, two_phase=(;), air=(;), mixture_coefficients=(0.05, 0.8, 0.33),
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_enthalpy_J_kg=1.5e6, air_initial_pressure_Pa=101325, air_initial_temperature_K=293.15,
        humidity_spec=:relative_humidity, initial_humidity=0.5, saturation_humidity=1,
        condensation_time_constant_s=1e-3)
    # 2상 쪽 검사는 공통 생성 함수를 쓴다 (다른 쪽 자리는 비움).
    common = condenser_evaporator_2p(nothing, true, flow_arrangement, cross_flow_arrangement, wall_resistance_K_W,
        two_phase, mixture_coefficients, energy_spec, initial_pressure_Pa, initial_temperature_K, initial_quality,
        initial_enthalpy_J_kg)
    air_geometry = heat_exchanger_geometry(; flow_geometry=:bank, air...)
    return CondenserEvaporator2PMA(common.two_phase, air_geometry, true, common.flow_arrangement,
        common.cross_flow_arrangement, common.wall_resistance_K_W, common.mixture_coefficients,
        positive_liquid_parameter(saturation_humidity, :saturation_humidity),
        positive_liquid_parameter(condensation_time_constant_s, :condensation_time_constant_s),
        positive_liquid_parameter(air_initial_pressure_Pa, :air_initial_pressure_Pa),
        positive_liquid_parameter(air_initial_temperature_K, :air_initial_temperature_K), Symbol(humidity_spec),
        Float64(initial_humidity), DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::CondenserEvaporator2PMA, port_parameters)
    two_phase_side = with_domain_parameters(component.two_phase, (port_parameters[1:4]..., nothing))
    air = port_parameters[5]
    if component.air_initial_pressure_Pa < air.minimum_pressure_Pa
        throw(ArgumentError(
            "CondenserEvaporator2PMA air_initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return CondenserEvaporator2PMA(two_phase_side, component.air_geometry, true, component.flow_arrangement,
        component.cross_flow_arrangement, component.wall_resistance_K_W, component.mixture_coefficients,
        component.saturation_humidity, component.condensation_time_constant_s, component.air_initial_pressure_Pa,
        component.air_initial_temperature_K, component.humidity_spec, component.initial_humidity, air)
end

port_domains(component::CondenserEvaporator2PMA) = (port_domains(component.two_phase)[1:4]..., MOIST_AIR_TWO_PORTS...)
port_node_suffixes(component::CondenserEvaporator2PMA) =
    (port_node_suffixes(component.two_phase)[1:4]..., MOIST_AIR_TWO_PORT_SUFFIXES...)
port_parameter_group(::CondenserEvaporator2PMA, port) = port <= 4 ? 1 : 2
component_states(::CondenserEvaporator2PMA) = 6
component_internals(::CondenserEvaporator2PMA) = 13
component_outputs(::CondenserEvaporator2PMA) = 6
has_state_dependent_coefficients(::CondenserEvaporator2PMA) = true
is_linear(::CondenserEvaporator2PMA) = false

function initial_states(component::CondenserEvaporator2PMA)
    humidity = moist_air_specific_humidity(component.air, component.air_initial_pressure_Pa,
        component.air_initial_temperature_K, component.humidity_spec, component.initial_humidity;
        saturation_humidity=component.saturation_humidity)
    return vcat(initial_states(component.two_phase),
        [component.air_initial_pressure_Pa, component.air_initial_temperature_K, humidity])
end

initial_internals(component::CondenserEvaporator2PMA) =
    vcat(initial_internals(component.two_phase), component.air_initial_temperature_K, zeros(7))

# 부품 안 번호: 2상 포트 1–4, 습공기 포트 5–10. 내부 2상 인터페이스 1–5, T_H 6, 습공기 7–13. 상태 2상 1–3, 습공기 4–6.
function ce_2pma_two_phase_view(view)
    nodes = [port_node(view, k) for k in 1:4]
    push!(nodes, view.internals[6])
    return LocalView(nodes, view.internals[1:5], view.states[1:3], 1:0, 1:0, 1:0)
end

function ce_2pma_air_view(view)
    nodes = [port_node(view, 4 + k) for k in 1:6]
    return LocalView(nodes, view.internals[7:13], view.states[4:6], 1:0, 1:0, 1:0)
end

function limit_newton_step!(component::CondenserEvaporator2PMA, view, point, step)
    limit_newton_step!(component.two_phase, ce_2pma_two_phase_view(view), point, step)
    ma_side_limit_step!(ce_2pma_air_view(view), step)
    return nothing
end

newton_step_scale(component::CondenserEvaporator2PMA, view, p, step) =
    ma_side_step_scale(component.air, component.air_geometry, ce_2pma_air_view(view), p, step)

"""
    ce_2pma_heat(component, flow_1, inlet_u, pressure_1, volume_u, air_flow, air_inlet_K, air_inlet_x, air_K, air_x,
        air_Pa) -> NamedTuple

2상에서 습공기로 가는 열 Q [W], 영역 길이 비, 벽 응결 [kg/s], 벽 온도 [K], 습윤 여부다. 식은 위 머리말을 본다.
"""
function ce_2pma_heat(component::CondenserEvaporator2PMA, flow_1, inlet_u, pressure_1, volume_u, air_flow,
        air_inlet_K, air_inlet_x, air_K, air_x, air_Pa)
    fluid = component.two_phase.fluid
    air = component.air
    geometry_1 = component.two_phase.flow
    geometry_2 = component.air_geometry
    saturation = component.saturation_humidity
    inlet_2 = tl_ma_air_properties(air, air_inlet_K, air_inlet_x)
    volume_2 = tl_ma_air_properties(air, air_K, air_x)
    specific_heat_2, viscosity_2, conductivity_2, prandtl_2 = map((u, v) -> (u + v) / 2, inlet_2, volume_2)
    area_2 = heat_exchanger_geometry_area(geometry_2)
    air_U = heat_exchanger_heat_coefficient(geometry_2, air_flow, viscosity_2, conductivity_2, prandtl_2)
    fouling = ce_2p_fouling(component, geometry_2)
    capacity_2 = abs(air_flow) * specific_heat_2
    vapor_conductivity = three_zone_lookup(fluid, fluid.conductivity_W_mK, 1.0, pressure_1)
    floor = heat_exchanger_capacity_floor(geometry_1, vapor_conductivity, geometry_2, conductivity_2)
    dry = ce_2p_convection(component, flow_1, inlet_u, pressure_1, volume_u, capacity_2, floor,
        fouling + 1 / (air_U * area_2), air_inlet_K)
    # 습윤: 입구 T_wb와 등가 비열 (입구와 체적의 평균).
    wet_bulb, inlet_equivalent = tl_ma_wet_state(air, air_Pa, air_inlet_K, air_inlet_x, saturation)
    _, volume_equivalent = tl_ma_wet_state(air, air_Pa, air_K, air_x, saturation)
    equivalent = (inlet_equivalent + volume_equivalent) / 2
    wet = ce_2p_convection(component, flow_1, inlet_u, pressure_1, volume_u, abs(air_flow) * equivalent, floor,
        fouling + specific_heat_2 / (air_U * equivalent * area_2), wet_bulb)
    is_wet = wet.heat_W < dry.heat_W
    convection = is_wet ? wet : dry
    # 두 체적 사이 전도 (k_SV).
    conduction_resistance = heat_exchanger_conduction_resistance(geometry_1, vapor_conductivity) + fouling +
        heat_exchanger_conduction_resistance(geometry_2, conductivity_2)
    volume_K = ce_2p_temperature(fluid, volume_u, pressure_1)
    total = convection.heat_W + (volume_K - air_K) / conduction_resistance
    # 벽 응결 (습윤일 때만).
    air_resistance = 1 / (air_U * area_2) + geometry_2.fouling_m2K_W / area_2
    wall_K = (air_inlet_K + air_K) / 2 + convection.heat_W * air_resistance
    condensation = 0.0
    if is_wet && abs(air_flow) > 0
        inlet_ratio = moist_air_humidity_ratio(air_inlet_x)
        wall_ratio = moist_air_humidity_ratio(chamber_saturation_humidity(air, air_Pa, wall_K, saturation))
        if wall_ratio < inlet_ratio
            air_ntu = air_U * area_2 / capacity_2
            condensation = dry_air_mass_fraction(air_inlet_x) * abs(air_flow) * (inlet_ratio - wall_ratio) *
                (1 - exp(-air_ntu))
        end
    end
    return (heat_W=total, fractions=convection.fractions, condensation_kg_s=condensation, wall_temperature_K=wall_K,
        wet=is_wet)
end

# 열 계산에 쓰는 z 열: 2상 ṁ_A, u_A, u_B, 습공기 ṁ_A, T_A, x_A, T_B, x_B.
ce_2pma_heat_columns(view) = (view.internals[1], port_node(view, 2), port_node(view, 4),
    ma_side_heat_columns(ce_2pma_air_view(view))...)

function ce_2pma_heat_at(component::CondenserEvaporator2PMA, view, point, values)
    flow_1 = values[1]
    pressure_1 = state(point, view, 1)
    volume_u = state(point, view, 2)
    weight = ce_2p_inlet_weight(component, flow_1, pressure_1)
    inlet_u = weight * values[2] + (1 - weight) * values[3]
    air_K = state(point, view, 5)
    air_x = state(point, view, 6)
    air_inlet_K, air_inlet_x = ma_side_inlet(component.air, component.air_geometry, values[4], values[5], values[6],
        values[7], values[8], air_K, air_x)
    return ce_2pma_heat(component, flow_1, inlet_u, pressure_1, volume_u, values[4], air_inlet_K, air_inlet_x, air_K,
        air_x, state(point, view, 4))
end

function ce_2pma_heat_result(component::CondenserEvaporator2PMA, view, point)
    return ce_2pma_heat_at(component, view, point, map(column -> point.z[column], ce_2pma_heat_columns(view)))
end

function evaluate!(residual, jacobian, component::CondenserEvaporator2PMA, view, point, mode)
    evaluate!(residual, jacobian, component.two_phase, ce_2pma_two_phase_view(view), point, mode)
    air_view = ce_2pma_air_view(view)
    ma_side_ports!(residual, jacobian, component.air, component.air_geometry, air_view, point)
    # 열: 2상 열 포트 절점 행에 +Q (인터페이스로 −Q), Q 행 (Q_MA − Q = 0). 기울기는 중앙 차분.
    columns = ce_2pma_heat_columns(view)
    values = collect(map(column -> point.z[column], columns))
    heat = ce_2pma_heat_at(component, view, point, values).heat_W
    side_row = view.internals[6]
    heat_row = ma_side_heat_column(air_view)
    residual[side_row] += heat
    residual[heat_row] += point.z[heat_row] - heat
    add_jacobian!(jacobian, heat_row, heat_row, 1.0)
    for (j, column) in enumerate(columns)
        value = values[j]
        delta = 1e-6 * max(abs(value), j == 1 || j == 4 ? 1e-3 : 1.0)
        values[j] = value + delta
        upper = ce_2pma_heat_at(component, view, point, values).heat_W
        values[j] = value - delta
        lower = ce_2pma_heat_at(component, view, point, values).heat_W
        values[j] = value
        slope = (upper - lower) / (2 * delta)
        add_jacobian!(jacobian, side_row, column, slope)
        add_jacobian!(jacobian, heat_row, column, -slope)
    end
    return nothing
end

function ce_2pma_condensation(component::CondenserEvaporator2PMA, view, point)
    result = ce_2pma_heat_result(component, view, point)
    return ma_side_condensation(component.air, component.air_geometry, component.saturation_humidity,
        component.condensation_time_constant_s, ce_2pma_air_view(view), point, result.condensation_kg_s,
        result.wall_temperature_K)
end

function state_derivatives!(dx, component::CondenserEvaporator2PMA, view, point, mode)
    state_derivatives!(dx, component.two_phase, ce_2pma_two_phase_view(view), point, mode)
    ma_side_derivatives!(dx, component.air, component.air_geometry, ce_2pma_air_view(view), point,
        ce_2pma_condensation(component, view, point))
    return nothing
end

function component_outputs!(y, component::CondenserEvaporator2PMA, view, point, mode)
    result = ce_2pma_heat_result(component, view, point)
    volume_condensation, wall_condensation, _ = ce_2pma_condensation(component, view, point)
    y[view.outputs[1]] = -result.heat_W
    y[view.outputs[2]] = result.heat_W
    for k in 1:3
        y[view.outputs[2 + k]] = result.fractions[k]
    end
    y[view.outputs[6]] = volume_condensation + wall_condensation
    return nothing
end
