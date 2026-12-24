# 작업 508e: Condenser Evaporator (2P-G). 원본은 보호된 .sscp라 공개 문서 식과 PC Simscape 블랙박스 기록
# (2026-12-24, benchmarks/data/simscape_lib_fluid_systems_508e_ce_2pg.csv)으로 맞췄다 (docs/reports/508e-condenser-evaporator.md).
#
# 쪽 1 (2상)은 2상 인터페이스 (`TwoPhaseHeatExchangerInterface`), 쪽 2 (기체)는 507 열교환기 인터페이스 (G)다.
# 두 쪽 모두 쪽 기하 (`HeatExchangerGeometry`, 508d)를 쓰고, 이 부품이 부분 LocalView로 부른다.
# 두 쪽의 열 포트 온도 T_H는 이 부품의 내부 미지수다. 이 부품은 열 Q (2상 → 기체)를 정하고,
# 2상 인터페이스의 열 포트 절점에 −Q, 기체 인터페이스의 열 포트 절점에 +Q를 흘린다.
#
# 열 Q = Σ_영역 ε C_min (T_in,1 − T_in,2) + Q_cond (식은 `ce_2p_heat`).
# - 2상 쪽을 입구부터 영역 (액 L, 2상 M, 기체 V)으로 나눈다. 영역 길이 비 z는 그 영역 출구가 영역 경계에 닿는 길이다
#   (경계에 닿지 않으면 남은 길이 전부).
# - 영역 NTU = z / (C_min R), R = 1/(U_1 A_1) + F_1/A_1 + R_W + F_2/A_2 + 1/(U_2 A_2), A_i = A_W,i + η_i A_F,i.
# - 2상 영역: C_1 = ∞, ε = 1 − e^(−NTU). Nu = a Re_SL^b Pr_SL^c [(A x_o + 1)^(1+b) − (A x_i + 1)^(1+b)]/((1+b) A (x_o − x_i)),
#   A = √(ρ_SL/ρ_SV) − 1 (Cavallini–Zecchin 건도 평균, 기록에서 찾은 √).
# - 단상 영역: C_1 = ṁ_1 c_p (c_p = Pr k/μ), 배치 식 ε (병행, 대향, 직교 4종). Nu는 쪽 기하의 식 (Gnielinski 또는 Colburn).
# - 물성은 영역의 입구 상태와 체적 상태 (영역으로 자름)의 평균이다. 기체는 입구와 체적 온도 평균.
# - 전도 Q_cond = (T_I,1 − T_I,2)/R_cond, R_cond = D_h,1/(k_SV A_W,1) + F_1/A_1 + R_W + F_2/A_2 + L_2/(k_2 A_W,2).
#   k_SV는 포화 증기 전도도다 (기록: 영역과 무관하게 이 값이 맞는다).

const CONDENSER_EVAPORATOR_ARRANGEMENTS = (:parallel, :counter, :cross)

# 쪽 기하 (508d `HeatExchangerGeometry`)를 쓰는 기체 인터페이스의 반쪽 압력 손실 Δp(ṁ_X)/2.
function gas_interface_half_loss(component::GasHeatExchangerInterface{HeatExchangerGeometry}, mass_flow, density,
        variables)
    viscosity = gas_dynamic_viscosity(component.gas)
    return heat_exchanger_pressure_loss(component.flow, mass_flow, density, viscosity) / 2
end

"""
    CondenserEvaporator2PG

Condenser Evaporator (2P-G)다 (`CondenserEvaporator2PG(; ...)`로 만든다). 포트는 (A1, A1 에너지, B1, B1 에너지,
A2, A2 온도, B2, B2 온도), 상태는 2상 체적 (p, u, ρ_c)과 기체 (p, T), 출력은 (Q1 [W], Q2 [W], z_L, z_M, z_V)다.
Q1은 2상으로, Q2는 기체로 들어가는 열이다. 식은 파일 머리말을 본다.
"""
struct CondenserEvaporator2PG <: Component
    two_phase::TwoPhaseHeatExchangerInterface
    gas::GasHeatExchangerInterface{HeatExchangerGeometry}
    flow_arrangement::Symbol
    cross_flow_arrangement::Symbol
    wall_resistance_K_W::Float64
    mixture_coefficients::NTuple{3,Float64}
end

"""
    CondenserEvaporator2PG(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed, wall_resistance_K_W=0,
        two_phase=(;), gas=(;), mixture_coefficients=(0.05, 0.8, 0.33), energy_spec=:temperature,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5, initial_enthalpy_J_kg=1.5e6,
        gas_initial_pressure_Pa=101325, gas_initial_temperature_K=293.15)

Condenser Evaporator (2P-G)다. `two_phase`, `gas`는 쪽마다 `heat_exchanger_geometry`의 키워드다.
기본값은 Simscape 블록과 같다: 두 쪽 모두 관 안 흐름 (25관, 지름 0.05 m, 길이 1 m, Haaland, Gnielinski).
2상 쪽은 관 흐름 (`flow_geometry=:tubes`)만 받는다. `heat_spec=:colburn`이면 단상 영역은 Colburn
(`colburn_coefficients`), 2상 영역은 언제나 `mixture_coefficients`의 Cavallini–Zecchin 식이다.
`cross_flow_arrangement`의 첫 글자는 2상 쪽, 둘째는 기체 쪽이다.
"""
function CondenserEvaporator2PG(; flow_arrangement=:cross, cross_flow_arrangement=:unmixed_unmixed,
        wall_resistance_K_W=0, two_phase=(;), gas=(;), mixture_coefficients=(0.05, 0.8, 0.33),
        energy_spec=:temperature, initial_pressure_Pa=101325, initial_temperature_K=293.15, initial_quality=0.5,
        initial_enthalpy_J_kg=1.5e6, gas_initial_pressure_Pa=101325, gas_initial_temperature_K=293.15)
    two_phase_geometry = heat_exchanger_geometry(; two_phase...)
    if two_phase_geometry.kind !== :tubes
        throw(ArgumentError("the two-phase side of CondenserEvaporator2PG must be tubes"))
    end
    gas_geometry = heat_exchanger_geometry(; gas...)
    two_phase_side = two_phase_heat_exchanger_interface(two_phase_geometry; energy_spec=energy_spec,
        initial_pressure_Pa=initial_pressure_Pa, initial_temperature_K=initial_temperature_K,
        initial_quality=initial_quality, initial_enthalpy_J_kg=initial_enthalpy_J_kg)
    interface = GasHeatExchangerInterface(gas_geometry, gas_geometry.volume_m3, 1e-4,
        positive_liquid_parameter(gas_initial_pressure_Pa, :gas_initial_pressure_Pa),
        positive_liquid_parameter(gas_initial_temperature_K, :gas_initial_temperature_K), DEFAULT_GAS)
    resistance = Float64(wall_resistance_K_W)
    if resistance < 0
        throw(ArgumentError("wall_resistance_K_W must be nonnegative"))
    end
    coefficients = Tuple(Float64.(mixture_coefficients))
    if length(coefficients) != 3 || coefficients[1] <= 0
        throw(ArgumentError("mixture_coefficients must be (a > 0, b, c)"))
    end
    return CondenserEvaporator2PG(two_phase_side, interface,
        heat_exchanger_choice(flow_arrangement, CONDENSER_EVAPORATOR_ARRANGEMENTS, "flow_arrangement"),
        heat_exchanger_choice(cross_flow_arrangement, ENTU_CROSS_ARRANGEMENTS, "cross_flow_arrangement"), resistance,
        coefficients)
end

function with_domain_parameters(component::CondenserEvaporator2PG, port_parameters)
    two_phase_side = with_domain_parameters(component.two_phase, (port_parameters[1:4]..., nothing))
    gas = with_domain_parameters(component.gas, (port_parameters[5:8]..., nothing))
    return CondenserEvaporator2PG(two_phase_side, gas, component.flow_arrangement,
        component.cross_flow_arrangement, component.wall_resistance_K_W, component.mixture_coefficients)
end

port_domains(::CondenserEvaporator2PG) = (TWO_PHASE_TWO_PORTS..., GAS_TWO_PORTS...)
port_node_suffixes(::CondenserEvaporator2PG) = (TWO_PHASE_TWO_PORT_SUFFIXES..., GAS_TWO_PORT_SUFFIXES...)
port_parameter_group(::CondenserEvaporator2PG, port) = port <= 4 ? 1 : 2
component_states(::CondenserEvaporator2PG) = 5
component_internals(::CondenserEvaporator2PG) = 14
component_outputs(::CondenserEvaporator2PG) = 5
has_state_dependent_coefficients(::CondenserEvaporator2PG) = true
is_linear(::CondenserEvaporator2PG) = false

initial_states(component::CondenserEvaporator2PG) = vcat(initial_states(component.two_phase),
    initial_states(component.gas))

function initial_internals(component::CondenserEvaporator2PG)
    temperature = component.gas.initial_temperature_K
    return vcat(initial_internals(component.two_phase), temperature, initial_internals(component.gas), temperature)
end

# 2상 인터페이스의 LocalView: 포트 1–4와 T_H1 (내부 6), 내부 1–5, 상태 1–3.
function ce_2p_side_view(view)
    nodes = [port_node(view, k) for k in 1:4]
    push!(nodes, view.internals[6])
    return LocalView(nodes, view.internals[1:5], view.states[1:3], 1:0, 1:0, 1:0)
end

# 기체 인터페이스의 LocalView: 포트 5–8과 T_H2 (내부 14), 내부 7–13, 상태 4–5.
function ce_2p_gas_view(view)
    nodes = [port_node(view, k) for k in 5:8]
    push!(nodes, view.internals[14])
    return LocalView(nodes, view.internals[7:13], view.states[4:5], 1:0, 1:0, 1:0)
end

function limit_newton_step!(component::CondenserEvaporator2PG, view, point, step)
    limit_newton_step!(component.two_phase, ce_2p_side_view(view), point, step)
    limit_newton_step!(component.gas, ce_2p_gas_view(view), point, step)
    return nothing
end

newton_step_scale(component::CondenserEvaporator2PG, view, p, step) =
    newton_step_scale(component.gas, ce_2p_gas_view(view), p, step)

# 2상 상태 (u, p)의 비엔탈피 [J/kg]와 온도 [K].
function ce_2p_enthalpy(fluid, u, p)
    unorm = first(two_phase_normalized_energy(fluid, u, p))
    return u + p * two_phase_specific_volume(fluid, unorm, p)
end

ce_2p_temperature(fluid, u, p) = two_phase_temperature(fluid, first(two_phase_normalized_energy(fluid, u, p)), p)

# 2상 상태 u의 (μ, k, Pr) [Pa·s, W/(m·K), 1]. μ는 동점성 × 밀도 표에서 읽는다.
function ce_2p_transport(component::CondenserEvaporator2PG, u, p)
    fluid = component.two_phase.fluid
    unorm = first(two_phase_normalized_energy(fluid, u, p))
    viscosity = three_zone_lookup(fluid, component.two_phase.viscosity_table, unorm, p)
    return viscosity, three_zone_lookup(fluid, fluid.conductivity_W_mK, unorm, p),
        three_zone_lookup(fluid, fluid.prandtl, unorm, p)
end

# 영역 effectiveness. capacity_1 = Inf이면 2상 영역 (ε = 1 − e^(−NTU)).
function ce_2p_effectiveness(component::CondenserEvaporator2PG, ntu, capacity_1, capacity_2)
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
    return entu_cross_flow(ntu, ratio, component.cross_flow_arrangement, capacity_1 < capacity_2)
end

"""
    ce_2p_zone(component, fluid, kind, flow_1, inlet_u, volume_u, pressure, rest_resistance) -> (C_1 [W/K], R [K/W])

영역 하나 (kind = :liquid, :mixture, :vapor)의 2상 쪽 열용량률과 전체 열저항 (길이 전부)이다.
물성은 영역으로 자른 입구 상태와 체적 상태의 평균이다.
"""
function ce_2p_zone(component::CondenserEvaporator2PG, fluid, kind, flow_1, inlet_u, volume_u, pressure,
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
    ce_2p_heat(component, flow_1, inlet_u, pressure_1, volume_u, flow_2, gas_inlet_K, gas_K) -> NamedTuple

2상에서 기체로 가는 열 Q [W]와 영역 길이 비 (z_L, z_M, z_V)다. 식은 파일 머리말을 본다.
"""
function ce_2p_heat(component::CondenserEvaporator2PG, flow_1, inlet_u, pressure_1, volume_u, flow_2, gas_inlet_K,
        gas_K)
    fluid = component.two_phase.fluid
    gas = component.gas.gas
    geometry_1 = component.two_phase.flow
    geometry_2 = component.gas.flow
    area_1 = heat_exchanger_geometry_area(geometry_1)
    area_2 = heat_exchanger_geometry_area(geometry_2)
    viscosity_2 = gas_dynamic_viscosity(gas)
    conductivity_2 = gas_conductivity(gas)
    specific_heat_2 = gas_specific_heat(gas)
    gas_U = heat_exchanger_heat_coefficient(geometry_2, flow_2, viscosity_2, conductivity_2,
        specific_heat_2 * viscosity_2 / conductivity_2)
    fouling = geometry_1.fouling_m2K_W / area_1 + component.wall_resistance_K_W + geometry_2.fouling_m2K_W / area_2
    rest_resistance = fouling + 1 / (gas_U * area_2)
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
        difference = zone_K - gas_inlet_K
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
    total = heat + (volume_K - gas_K) / conduction_resistance
    return (heat_W=total, fractions=(fractions[:liquid], fractions[:mixture], fractions[:vapor]))
end

# 열 계산에 쓰는 z 열: ṁ_A1, u_A1, u_B1, ṁ_A2, T_H2 (기체 입구 온도).
ce_2p_heat_columns(view) = (view.internals[1], port_node(view, 2), port_node(view, 4), view.internals[7],
    view.internals[14])

function ce_2p_heat_at(component::CondenserEvaporator2PG, view, point, values)
    fluid = component.two_phase.fluid
    flow_1 = values[1]
    pressure_1 = state(point, view, 1)
    volume_u = state(point, view, 2)
    # 2상 입구: 풍상 무게 (문턱 2 μ_SV S/D_h).
    viscosity = first(ce_2p_transport(component, two_phase_saturation_energies(fluid, pressure_1)[2], pressure_1))
    geometry = component.two_phase.flow
    threshold = 2 * viscosity * geometry.area_m2 / geometry.hydraulic_diameter_m
    weight = heat_exchanger_upwind_weight(flow_1, threshold)
    inlet_u = weight * values[2] + (1 - weight) * values[3]
    return ce_2p_heat(component, flow_1, inlet_u, pressure_1, volume_u, values[4], values[5], state(point, view, 5))
end

function ce_2p_heat_result(component::CondenserEvaporator2PG, view, point)
    return ce_2p_heat_at(component, view, point, map(column -> point.z[column], ce_2p_heat_columns(view)))
end

function evaluate!(residual, jacobian, component::CondenserEvaporator2PG, view, point, mode)
    evaluate!(residual, jacobian, component.two_phase, ce_2p_side_view(view), point, mode)
    evaluate!(residual, jacobian, component.gas, ce_2p_gas_view(view), point, mode)
    # 열: 2상 열 포트 절점 행에 +Q (관으로 −Q), 기체 열 포트 절점 행에 −Q (인터페이스로 +Q). 기울기는 중앙 차분.
    columns = ce_2p_heat_columns(view)
    values = collect(map(column -> point.z[column], columns))
    heat = ce_2p_heat_at(component, view, point, values).heat_W
    side_row = view.internals[6]
    gas_row = view.internals[14]
    residual[side_row] += heat
    residual[gas_row] -= heat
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
        add_jacobian!(jacobian, gas_row, column, -slope)
    end
    return nothing
end

function state_derivatives!(dx, component::CondenserEvaporator2PG, view, point, mode)
    state_derivatives!(dx, component.two_phase, ce_2p_side_view(view), point, mode)
    state_derivatives!(dx, component.gas, ce_2p_gas_view(view), point, mode)
    return nothing
end

function component_outputs!(y, component::CondenserEvaporator2PG, view, point, mode)
    result = ce_2p_heat_result(component, view, point)
    y[view.outputs[1]] = -result.heat_W
    y[view.outputs[2]] = result.heat_W
    for k in 1:3
        y[view.outputs[2 + k]] = result.fractions[k]
    end
    return nothing
end
