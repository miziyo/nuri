# 작업 508c: System-Level Heat Exchanger (MA-MA, TL-MA). 508b 부품 (`SystemLevelHeatExchanger`)에 습공기 쪽을 더한다.
# 원본은 보호된 .sscp라 공개 문서 식과 PC Simscape 블랙박스 기록 (2026-12-23)으로 맞췄다
# (docs/tasks/508c-system-level-moist-air.md).
#
# 습공기 쪽: 내부 압력 p 하나, 구간 온도 T_j와 비습도 x_j (N = 3 구간, 구간 부피 V/N). 미량 기체와 물방울은 없다
# (Nuri 습공기 영역에 없음). 응결수는 모두 빠진다 (물방울로 실려 가는 몫 λ = 0, 정상 상태에서는 λ와 상관없음).
# 구간 j (W = x/(1 − x)는 건공기 1 kg당 수증기, h̄(T, W) = h(T, x)(1 + W)는 건공기 1 kg당 엔탈피):
# - 풍상 구간 입구 상태 (T_u, x_u), 구간 상태 (T_j, x_j), 벽 온도 T_w.
# - c̄_p = (c_p(T_u, x_u)(1 + W_u) + c_p(T_j, x_j)(1 + W_j)) / 2 (건공기 기준), μ̄, k̄, Pr̄는 두 상태의 평균.
# - UA = G Nu k̄ / N (Nu와 Re는 508b와 같은 식).
# - 벽 비습도 W_wall = min(W_u, W_s(p, T_w, RH_ws)), 벽 응결 ṁ_c = (UA/c̄_p)(W_u − W_wall).
# - 구간 열 Q_j = (UA/c̄_p)(h̄(T_w, W_wall) − h̄(T̄, W_u)) + ṁ_c h_l(T_w), T̄ = (T_u + T_j)/2.
#   응결수는 엔탈피 h_l(T_w)를 가지고 빠진다. 벽 식은 Q₁,j + Q₂,j = 0이다.
# - 구간 체적 응결: 체적실과 같은 식 (RH_ws, 시간 상수 τ).
# 포트: 손실은 508b 꼴 (ρ̄ = 포트 안쪽 두 상태의 밀도 평균), 대류는 습공기 포트 대류, 포트 안쪽 상태는
# ht_X = s ht_node + (1 − s) ht_end, x_X = s x_node + (1 − s) x_end, s = (M + ṁ)/(2M), M = √(ṁ² + 4 G_th²).

"""
    SystemLevelMoistAir

System-Level 열교환기 습공기 쪽의 매질이다: 습공기 물성, 포화 상대 습도 RH_ws (벽과 체적 응결),
체적 응결 시간 상수 τ [s], 시작 비습도 x_w (질량 분율).
"""
struct SystemLevelMoistAir
    air::MoistAirProperties
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    initial_humidity::Float64
end

const SystemLevelSideMA = SystemLevelSide{SystemLevelMoistAir}
# 습공기 쪽 내부 미지수: (ṁ_A, Φ_A, ṁ_w,A, ṁ_B, Φ_B, ṁ_w,B, T_A, x_A, T_B, x_B).
const SYSTEM_LEVEL_MA_INTERNALS = 10

system_level_side_nodes(::SystemLevelSideMA) = 6
system_level_side_internals(::SystemLevelSideMA) = SYSTEM_LEVEL_MA_INTERNALS
system_level_side_states(::SystemLevelSideMA) = 2 * SYSTEM_LEVEL_SEGMENTS + 1
system_level_side_outputs(::SystemLevelSideMA) = 1
system_level_port_domains(::SystemLevelSideMA) = MOIST_AIR_TWO_PORTS
system_level_port_suffixes(::SystemLevelSideMA) = MOIST_AIR_TWO_PORT_SUFFIXES

with_side_fluid(side::SystemLevelSideMA, air::MoistAirProperties) = SystemLevelSide(side.volume_m3, side.area_A_m2,
    side.area_B_m2, side.nominal_mass_flow_kg_s, side.loss_coefficient, side.nusselt_a, side.nusselt_b,
    side.nusselt_c, side.laminar_nusselt, side.blend_exponent, side.geometry_factor, side.initial_pressure_Pa,
    side.initial_temperature_K, SystemLevelMoistAir(air, side.fluid.saturation_humidity,
        side.fluid.condensation_time_constant_s, side.fluid.initial_humidity))

# 건공기 1 kg당 수증기 W = x/(1 − x)와 건공기 1 kg당 엔탈피 h̄ = h(T, x)(1 + W).
system_level_ratio(x) = x / (1 - x)
system_level_dry_enthalpy(air, T, ratio) = moist_air_enthalpy(air, T, ratio / (1 + ratio)) * (1 + ratio)
system_level_ma_density(air, T, x, pressure) = pressure / (moist_air_gas_constant(air, x) * T)

"""
    system_level_ma_segment(side, mass_flow, T_u, x_u, T_j, x_j, T_w, pressure) -> (Q_j [W], ṁ_c [kg/s])

습공기 구간 하나의 열 (유체로 들어가는 열, 응결수 엔탈피 포함)과 벽 응결 유량이다. 식은 파일 머리말을 본다.
"""
function system_level_ma_segment(side::SystemLevelSideMA, mass_flow, T_u, x_u, T_j, x_j, T_w, pressure)
    air = side.fluid.air
    ratio_u = system_level_ratio(x_u)
    ratio_j = system_level_ratio(x_j)
    cp_u, viscosity_u, conductivity_u, prandtl_u = moist_air_pipe_properties(air, T_u, x_u)
    cp_j, viscosity_j, conductivity_j, prandtl_j = moist_air_pipe_properties(air, T_j, x_j)
    specific_heat = (cp_u * (1 + ratio_u) + cp_j * (1 + ratio_j)) / 2
    viscosity = (viscosity_u + viscosity_j) / 2
    conductivity = (conductivity_u + conductivity_j) / 2
    prandtl = (prandtl_u + prandtl_j) / 2
    nusselt = system_level_nusselt(side, system_level_reynolds(side, mass_flow, viscosity), prandtl)
    coefficient = side.geometry_factor * nusselt * conductivity / SYSTEM_LEVEL_SEGMENTS / specific_heat
    # 벽 비습도 min(W_u, W_s): 포화 질량 분율 x_s가 x_u보다 작을 때만 벽에서 응결한다.
    saturation = chamber_saturation_humidity(air, pressure, T_w, side.fluid.saturation_humidity)
    wall_ratio = saturation < x_u ? system_level_ratio(saturation) : ratio_u
    condensation = coefficient * (ratio_u - wall_ratio)
    mean_K = (T_u + T_j) / 2
    heat = coefficient * (system_level_dry_enthalpy(air, T_w, wall_ratio) -
                          system_level_dry_enthalpy(air, mean_K, ratio_u)) +
           condensation * condensed_water_enthalpy(air, T_w)
    return heat, condensation
end

# 습공기 쪽 구간 입구 상태 ((T_u, x_u) 묶음): 풍상 쪽 값 (508b와 같은 매끈한 무게, 구간 평균 유량 기준).
function system_level_ma_inlets(side::SystemLevelSideMA, flow_A, flow_B, T_A, x_A, T_B, x_B, temperatures,
        fractions)
    n = SYSTEM_LEVEL_SEGMENTS
    boundary(k) = flow_A - (k / n) * (flow_A + flow_B)
    return ntuple(Val(SYSTEM_LEVEL_SEGMENTS)) do segment
        mean_flow = (boundary(segment - 1) + boundary(segment)) / 2
        weight = system_level_weight(side, mean_flow)
        upstream_A_K = segment == 1 ? T_A : zero(T_A) + temperatures[segment - 1]
        upstream_A_x = segment == 1 ? x_A : zero(x_A) + fractions[segment - 1]
        upstream_B_K = segment == n ? T_B : zero(T_B) + temperatures[segment + 1]
        upstream_B_x = segment == n ? x_B : zero(x_B) + fractions[segment + 1]
        (mean_flow, weight * upstream_A_K + (1 - weight) * upstream_B_K,
            weight * upstream_A_x + (1 - weight) * upstream_B_x)
    end
end

# 습공기 쪽의 구간 값 ((Q_j, ṁ_c,j) 묶음).
function system_level_ma_segments(side::SystemLevelSideMA, flow_A, flow_B, T_A, x_A, T_B, x_B, temperatures,
        fractions, pressure, walls)
    inlets = system_level_ma_inlets(side, flow_A, flow_B, T_A, x_A, T_B, x_B, temperatures, fractions)
    return ntuple(Val(SYSTEM_LEVEL_SEGMENTS)) do segment
        mean_flow, inlet_K, inlet_x = inlets[segment]
        system_level_ma_segment(side, mean_flow, inlet_K, inlet_x, temperatures[segment], fractions[segment],
            walls[segment], pressure)
    end
end

"""
    system_level_limit_walls!(side::SystemLevelSideMA, view, point, step, offsets, wall_offset)

벽 온도 보정량이 이슬점 (벽 응결이 시작하는 T_w, x_s(p, T_w) = x_u)을 크게 건너지 못하게 자른다:
건너간 점은 이슬점에서 지금 거리의 절반만큼 떨어진 점이다.
벽 식은 이슬점에서 기울기가 꺾이고 (응결 잠열) 그 아래는 볼록이라, 자르지 않으면 Newton이 이슬점 양쪽을
오가며 멈추지 않는다. 해는 바뀌지 않는다.
"""
function system_level_limit_walls!(side::SystemLevelSideMA, view, point, step, offsets, wall_offset)
    air = side.fluid.air
    _, internal_offset, state_offset, _ = offsets
    pressure, temperatures, fractions = system_level_ma_states(view, point, state_offset)
    value(k) = internal(point, view, internal_offset + k)
    inlets = system_level_ma_inlets(side, value(1), value(4), value(7), value(8), value(9), value(10),
        temperatures, fractions)
    wet(T, x_u) = chamber_saturation_humidity(air, pressure, T, side.fluid.saturation_humidity) < x_u
    for segment in 1:SYSTEM_LEVEL_SEGMENTS
        column = view.internals[wall_offset + segment]
        _, _, inlet_x = inlets[segment]
        current_K = point.z[column]
        next_K = current_K - step[column]
        current_wet = wet(current_K, inlet_x)
        if current_wet == wet(next_K, inlet_x)
            continue
        end
        # 이분법으로 이슬점을 찾는다.
        low = min(current_K, next_K)
        high = max(current_K, next_K)
        for _ in 1:40
            middle = (low + high) / 2
            if wet(middle, inlet_x)
                low = middle
            else
                high = middle
            end
        end
        dew_K = (low + high) / 2
        # 건너간 쪽에서 이슬점까지 거리를 지금 거리의 절반으로 둔다. 두 쪽 선형화가 서로 반대쪽을 가리키면
        # 해는 그 사이에 있으므로 오가는 폭이 반씩 줄어 이슬점 근처의 해로 모인다.
        distance = abs(current_K - dew_K) / 2
        target = current_wet ? dew_K + distance : dew_K - distance
        step[column] = current_K - target
    end
    return nothing
end

# ---- 회로망

function system_level_initial_states(side::SystemLevelSideMA)
    n = SYSTEM_LEVEL_SEGMENTS
    return [side.initial_pressure_Pa; fill(side.initial_temperature_K, n); fill(side.fluid.initial_humidity, n)]
end

function system_level_initial_internals(side::SystemLevelSideMA)
    T = side.initial_temperature_K
    x = side.fluid.initial_humidity
    return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, T, x, T, x]
end

function system_level_limit_side!(side::SystemLevelSideMA, view, step, node_offset, internal_offset)
    for k in 1:2
        clip_newton_step!(step, port_node(view, node_offset + 3k - 1), TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, port_node(view, node_offset + 3k), MOIST_AIR_NEWTON_HUMIDITY_STEP)
        clip_newton_step!(step, view.internals[internal_offset + 5 + 2k], TL_NEWTON_TEMPERATURE_STEP_K)
        clip_newton_step!(step, view.internals[internal_offset + 6 + 2k], MOIST_AIR_NEWTON_HUMIDITY_STEP)
    end
    return nothing
end

# 포트 유량 걸음 한도: 쪽 상태 (p, T₁, x₁)의 음속 유량의 2배.
function system_level_flow_limit(side::SystemLevelSideMA, view, point, state_offset)
    air = side.fluid.air
    pressure = max(state(point, view, state_offset + 1), air.minimum_pressure_Pa)
    temperature = clamp(state(point, view, state_offset + 2), air.minimum_temperature_K, air.maximum_temperature_K)
    humidity = clamp(state(point, view, state_offset + 2 + SYSTEM_LEVEL_SEGMENTS), 0.0, 1.0)
    gas_constant = moist_air_gas_constant(air, humidity)
    specific_heat = moist_air_specific_heat(air, temperature, humidity)
    heat_ratio = specific_heat / (specific_heat - gas_constant)
    sound_speed = sqrt(heat_ratio * gas_constant * temperature)
    density = pressure / (gas_constant * temperature)
    return 2 * density * sound_speed * max(side.area_A_m2, side.area_B_m2)
end

# 포트 절점 압력은 한 걸음에 절반까지만 줄인다 (음의 압력 시험점을 막는다, 해는 바뀌지 않는다).
function system_level_pressure_step_scale(side::SystemLevelSideMA, view, p, step, node_offset)
    scale = 1.0
    for k in 1:2
        column = port_node(view, node_offset + 3k - 2)
        pressure = p.z[column]
        pressure_step = step[column]
        if pressure > 0 && pressure_step > 0.5 * pressure
            scale = min(scale, 0.5 * pressure / pressure_step)
        end
    end
    return scale
end

# 습공기 쪽 상태 (p, T_j, x_j).
function system_level_ma_states(view, point, state_offset)
    n = SYSTEM_LEVEL_SEGMENTS
    pressure = state(point, view, state_offset + 1)
    temperatures = ntuple(segment -> state(point, view, state_offset + 1 + segment), Val(SYSTEM_LEVEL_SEGMENTS))
    fractions = ntuple(segment -> state(point, view, state_offset + 1 + n + segment), Val(SYSTEM_LEVEL_SEGMENTS))
    return pressure, temperatures, fractions
end

function system_level_side_rows!(residual, jacobian, side::SystemLevelSideMA, view, point, columns, variables,
        offsets, walls)
    n = SYSTEM_LEVEL_SEGMENTS
    air = side.fluid.air
    node_offset, internal_offset, state_offset, _ = offsets
    pressure, temperatures, fractions = system_level_ma_states(view, point, state_offset)
    local_offset = length(columns) - length(view.internals) + internal_offset
    values = ntuple(k -> variables[local_offset + k], Val(SYSTEM_LEVEL_MA_INTERNALS))
    # 손실 밀도 ρ̄ = (ρ(T_A, x_A, p) + ρ(T_B, x_B, p)) / 2 (포트 안쪽 상태).
    mean_density = (system_level_ma_density(air, values[7], values[8], pressure) +
                    system_level_ma_density(air, values[9], values[10], pressure)) / 2
    threshold = 1e-4 * side.nominal_mass_flow_kg_s
    rows = Vector{eltype(variables)}(undef, SYSTEM_LEVEL_MA_INTERNALS)
    for (k, area, end_segment) in ((1, side.area_A_m2, 1), (2, side.area_B_m2, n))
        mass_flow = values[3k - 2]
        energy_flow = values[3k - 1]
        vapor_flow = values[3k]
        port_K = values[5 + 2k]
        port_x = values[6 + 2k]
        base = node_offset + 3 * (k - 1)
        add_dual_port_flow!(residual, jacobian, view, base + 1, columns, mass_flow)
        add_dual_port_flow!(residual, jacobian, view, base + 2, columns, energy_flow)
        add_dual_port_flow!(residual, jacobian, view, base + 3, columns, vapor_flow)
        node_pressure = variables[base + 1]
        node_K = variables[base + 2]
        node_x = variables[base + 3]
        # 반쪽 손실: p_X − p = K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄).
        loss = side.loss_coefficient * mass_flow * sqrt(mass_flow^2 + threshold^2) / (4 * mean_density)
        rows[3k - 2] = node_pressure - pressure - loss
        inner_total = moist_air_inner_total_enthalpy(air, pressure, port_K, port_x, mass_flow, area)
        energy, vapor = moist_air_port_convection(air, area, node_pressure, node_K, node_x, mass_flow, energy_flow,
            vapor_flow, inner_total, port_x)
        rows[3k - 1] = energy
        rows[3k] = vapor
        # 포트 안쪽 상태: 들어오는 몫 s로 절점과 끝 구간 상태를 섞는다.
        conductance = air.atmospheric_air_conductivity_W_mK / air.atmospheric_air_specific_heat_J_kgK * area /
                      sqrt(4 * area / π)
        magnitude = sqrt(mass_flow^2 + 4 * conductance^2)
        share = (magnitude + mass_flow) / (2 * magnitude)
        node_total = moist_air_inner_total_enthalpy(air, node_pressure, node_K, node_x, mass_flow, area)
        end_total = moist_air_inner_total_enthalpy(air, pressure, temperatures[end_segment], fractions[end_segment],
            mass_flow, area)
        rows[5 + 2k] = (inner_total - (share * node_total + (1 - share) * end_total)) / moist_air_enthalpy_scale(air)
        rows[6 + 2k] = port_x - (share * node_x + (1 - share) * fractions[end_segment])
    end
    internal_rows = ntuple(k -> view.internals[internal_offset + k], Val(SYSTEM_LEVEL_MA_INTERNALS))
    stamp_dual_rows!(residual, jacobian, internal_rows, columns, Tuple(rows))
    segments = system_level_ma_segments(side, values[1], values[4], values[7], values[8], values[9], values[10],
        temperatures, fractions, pressure, walls)
    return map(first, segments)
end

# 습공기 쪽의 구간 값 (실수).
function system_level_ma_side_segments(side::SystemLevelSideMA, view, point, offsets, walls)
    _, internal_offset, state_offset, _ = offsets
    pressure, temperatures, fractions = system_level_ma_states(view, point, state_offset)
    value(k) = internal(point, view, internal_offset + k)
    return system_level_ma_segments(side, value(1), value(4), value(7), value(8), value(9), value(10), temperatures,
        fractions, pressure, walls)
end

system_level_side_heats(side::SystemLevelSideMA, view, point, offsets, walls) =
    map(first, system_level_ma_side_segments(side, view, point, offsets, walls))

# 구간 체적 응결 유량 [kg/s].
function system_level_ma_volume_condensation(side::SystemLevelSideMA, pressure, temperatures, fractions)
    fluid = side.fluid
    segment_volume = side.volume_m3 / SYSTEM_LEVEL_SEGMENTS
    return ntuple(segment -> moist_air_condensation_rate(fluid.air, segment_volume, fluid.saturation_humidity,
        fluid.condensation_time_constant_s, pressure, temperatures[segment], fractions[segment]),
        Val(SYSTEM_LEVEL_SEGMENTS))
end

"""
    system_level_side_derivatives!(dx, side::SystemLevelSideMA, view, point, offsets, walls)

습공기 쪽의 (ṗ, Ṫ_j, ẋ_j)다. 응결 (벽 ṁ_c,j + 체적 ṁ_v,j)을 뺀 알짜 질량 변화를 구간마다 같게
D = (ṁ_A + ṁ_B − Σ(ṁ_c + ṁ_v)) / N로 두고, 구간 경계 유량 ṁ_k = ṁ_(k−1) − ṁ_c,k − ṁ_v,k − D (ṁ_0 = ṁ_A)가
풍상 구간의 전엔탈피와 비습도를 나른다. 구간마다 체적실 식 (`moist_air_volume_rates`)으로 Ṫ_j, ẋ_j를 풀고,
ṗ는 구간 질량 식의 합 (무게 V/(R_j T_j))에서 정한다.
"""
function system_level_side_derivatives!(dx, side::SystemLevelSideMA, view, point, offsets, walls)
    n = SYSTEM_LEVEL_SEGMENTS
    air = side.fluid.air
    _, internal_offset, state_offset, _ = offsets
    pressure, temperatures, fractions = system_level_ma_states(view, point, state_offset)
    value(k) = internal(point, view, internal_offset + k)
    segments = system_level_ma_side_segments(side, view, point, offsets, walls)
    volume_condensation = system_level_ma_volume_condensation(side, pressure, temperatures, fractions)
    removed = ntuple(segment -> segments[segment][2] + volume_condensation[segment], Val(SYSTEM_LEVEL_SEGMENTS))
    net_flow = (value(1) + value(4) - sum(removed)) / n
    area = (side.area_A_m2 + side.area_B_m2) / 2
    # 구간 경계 k의 (에너지 유량, 수증기 유량) (A → B가 양).
    interfaces = ntuple(Val(SYSTEM_LEVEL_SEGMENTS - 1)) do k
        flow = value(1) - k * net_flow - sum(segment -> removed[segment], 1:k)
        weight = system_level_weight(side, flow)
        function total(segment)
            density = system_level_ma_density(air, temperatures[segment], fractions[segment], pressure)
            return moist_air_enthalpy(air, temperatures[segment], fractions[segment]) + (flow / (area * density))^2 / 2
        end
        (flow * (weight * total(k) + (1 - weight) * total(k + 1)),
            flow * (weight * fractions[k] + (1 - weight) * fractions[k + 1]))
    end
    segment_volume = side.volume_m3 / n
    pressure_sum = 0.0
    weight_sum = 0.0
    for segment in 1:n
        energy_in = segment == 1 ? value(2) : interfaces[segment - 1][1]
        energy_out = segment == n ? -value(5) : interfaces[segment][1]
        vapor_in = segment == 1 ? value(3) : interfaces[segment - 1][2]
        vapor_out = segment == n ? -value(6) : interfaces[segment][2]
        heat, condensation = segments[segment]
        energy = energy_in - energy_out + heat - condensation * condensed_water_enthalpy(air, walls[segment]) -
                 volume_condensation[segment] * condensed_water_enthalpy(air, temperatures[segment])
        vapor = vapor_in - vapor_out - removed[segment]
        pressure_rate, temperature_rate, humidity_rate = moist_air_volume_rates(air, segment_volume, pressure,
            temperatures[segment], fractions[segment], net_flow, energy, vapor)
        weight = 1 / (moist_air_gas_constant(air, fractions[segment]) * temperatures[segment])
        pressure_sum += weight * pressure_rate
        weight_sum += weight
        dx[view.states[state_offset + 1 + segment]] = temperature_rate
        dx[view.states[state_offset + 1 + n + segment]] = humidity_rate
    end
    dx[view.states[state_offset + 1]] = pressure_sum / weight_sum
    return nothing
end

# 응결 유량 (벽 + 체적) [kg/s].
function system_level_side_outputs!(y, side::SystemLevelSideMA, view, point, offsets, walls, column)
    pressure, temperatures, fractions = system_level_ma_states(view, point, offsets[3])
    segments = system_level_ma_side_segments(side, view, point, offsets, walls)
    volume_condensation = system_level_ma_volume_condensation(side, pressure, temperatures, fractions)
    y[view.outputs[column]] = sum(segment -> segments[segment][2] + volume_condensation[segment],
        1:SYSTEM_LEVEL_SEGMENTS)
    return nothing
end

# ---- 정상 3구간 모델 (명목점 맞춤). 습공기 쪽이 있으면 Newton으로 푼다.

# 정상 모델 쪽 하나의 미지수 수 (구간 온도, 습공기는 비습도도).
system_level_steady_count(::SystemLevelSide) = SYSTEM_LEVEL_SEGMENTS
system_level_steady_count(::SystemLevelSideMA) = 2 * SYSTEM_LEVEL_SEGMENTS

"""
    system_level_steady_side!(rows, heats, side, unknowns, walls, flow, inlet, pressure, order)

정상 모델 쪽 하나의 구간 식을 `rows`에 쓰고 구간 열을 `heats`에 쓴다. 유량 ṁ > 0이 `order` 순서의 구간을 지난다.
`inlet`은 (T_in, x_in)이다. 기체·열액체: ṁ (h(T_u) − h(T_j)) + UA (T_w − T̄) = 0. 습공기 (건공기 유량
ṁ_a = ṁ/(1 + W_in)): ṁ_a (h̄_u − h̄_j) + Q_j − ṁ_c h_l(T_w) = 0, ṁ_a (W_u − W_j) − ṁ_c = 0.
"""
function system_level_steady_side!(rows, heats, side::SystemLevelSide, unknowns, walls, flow, inlet, pressure, order)
    upstream_K = inlet[1]
    for segment in order
        segment_K = unknowns[segment]
        conductance = system_level_segment_conductance(side, flow, upstream_K, segment_K, pressure)
        heat = conductance * (walls[segment] - (upstream_K + segment_K) / 2)
        heats[segment] = heat
        rows[segment] = (flow * (side_enthalpy(side, upstream_K, pressure) - side_enthalpy(side, segment_K, pressure)) +
                         heat) / 1000
        upstream_K = segment_K
    end
    return rows
end

function system_level_steady_side!(rows, heats, side::SystemLevelSideMA, unknowns, walls, flow, inlet, pressure, order)
    n = SYSTEM_LEVEL_SEGMENTS
    air = side.fluid.air
    dry_flow = flow / (1 + system_level_ratio(inlet[2]))
    upstream_K, upstream_x = inlet
    for segment in order
        segment_K = unknowns[segment]
        segment_x = unknowns[n + segment]
        ratio_u = system_level_ratio(upstream_x)
        ratio_j = system_level_ratio(segment_x)
        mean_flow = dry_flow * (1 + (ratio_u + ratio_j) / 2)
        heat, condensation = system_level_ma_segment(side, mean_flow, upstream_K, upstream_x, segment_K, segment_x,
            walls[segment], pressure)
        heats[segment] = heat
        rows[segment] = (dry_flow * (system_level_dry_enthalpy(air, upstream_K, ratio_u) -
                                     system_level_dry_enthalpy(air, segment_K, ratio_j)) + heat -
                         condensation * condensed_water_enthalpy(air, walls[segment])) / 1000
        rows[n + segment] = (dry_flow * (ratio_u - ratio_j) - condensation) * 1000
        upstream_K = segment_K
        upstream_x = segment_x
    end
    return rows
end

"""
    system_level_moist_steady_solution(sides, flows, inlets, pressures, orders; start=nothing)

습공기 쪽이 있는 정상 3구간 모델을 감쇠 Newton (차분 야코비안)으로 푼다. 미지수는 쪽 1, 쪽 2, 벽 온도 순서다.
(Q₁ [W], 미지수 벡터)를 돌려준다.
"""
function system_level_moist_steady_solution(sides, flows, inlets, pressures, orders; start=nothing)
    n = SYSTEM_LEVEL_SEGMENTS
    counts = map(system_level_steady_count, sides)
    size = counts[1] + counts[2] + n
    ranges = (1:counts[1], counts[1] .+ (1:counts[2]))
    wall_range = counts[1] + counts[2] .+ (1:n)
    function residuals(unknowns)
        rows = zeros(size)
        heats = zeros(2, n)
        walls = unknowns[wall_range]
        for index in 1:2
            side_rows = zeros(counts[index])
            side_heats = zeros(n)
            system_level_steady_side!(side_rows, side_heats, sides[index], unknowns[ranges[index]], walls,
                flows[index], inlets[index], pressures[index], orders[index])
            rows[ranges[index]] = side_rows
            heats[index, :] = side_heats
        end
        rows[wall_range] = (heats[1, :] .+ heats[2, :]) ./ 10
        return rows, heats
    end
    unknowns = start === nothing ? system_level_steady_start(sides, inlets) : copy(start)
    for _ in 1:200
        rows, _ = residuals(unknowns)
        jacobian = zeros(size, size)
        for k in 1:size
            step = abs(unknowns[k]) < 1 ? 1e-9 : 1e-6
            shifted = copy(unknowns)
            shifted[k] += step
            jacobian[:, k] = (first(residuals(shifted)) - rows) / step
        end
        change = jacobian \ rows
        # 쪽마다 한 걸음의 보정량 한도 (2상 내부 에너지). 넘으면 걸음 전체를 줄인다.
        limits = vcat(system_level_steady_step_limits(sides[1]), system_level_steady_step_limits(sides[2]),
            fill(Inf, n))
        ratio = maximum(abs.(change) ./ limits)
        if ratio > 1
            change ./= ratio
        end
        norm0 = sum(abs2, rows)
        damping = 1.0
        decreased = false
        while damping > 1e-4
            if sum(abs2, first(residuals(unknowns - damping * change))) < norm0
                decreased = true
                break
            end
            damping /= 2
        end
        # 2상 쪽 (걸음 한도가 있는 쪽)은 영역 경계에서 잔차가 꺾여 줄어드는 걸음이 없을 수 있다.
        # 그때는 한도 안의 온 걸음을 간다 (꺾인 점에 멈춘 가짜 해를 피한다).
        if !decreased && any(isfinite, limits)
            damping = 1.0
        end
        unknowns -= damping * change
        if maximum(abs, damping * change) < 1e-11
            break
        end
    end
    _, heats = residuals(unknowns)
    return sum(heats[1, :]), unknowns
end

# 정상 모델 Newton 한 걸음의 보정량 한도 (기체·열액체·습공기는 없음).
system_level_steady_step_limits(side::SystemLevelSide) = fill(Inf, system_level_steady_count(side))

# 정상 모델 시작값: 구간은 입구 상태, 벽은 두 입구 온도 평균.
function system_level_steady_start(sides, inlets)
    n = SYSTEM_LEVEL_SEGMENTS
    start = Float64[]
    for index in 1:2
        append!(start, system_level_steady_initial(sides[index], inlets[index]))
    end
    wall_K = (system_level_inlet_temperature(sides[1], inlets[1]) +
              system_level_inlet_temperature(sides[2], inlets[2])) / 2
    append!(start, fill(wall_K, n))
    return start
end

# 쪽 하나의 정상 모델 시작값 (구간 입구 상태)과 입구 온도 [K].
system_level_steady_initial(side::SystemLevelSide, inlet) = fill(inlet[1], SYSTEM_LEVEL_SEGMENTS)
system_level_steady_initial(side::SystemLevelSideMA, inlet) =
    vcat(fill(inlet[1], SYSTEM_LEVEL_SEGMENTS), fill(inlet[2], SYSTEM_LEVEL_SEGMENTS))
system_level_inlet_temperature(side::SystemLevelSide, inlet) = inlet[1]

# 습공기는 응결 잠열이 더해져 현열의 상한을 쓸 수 없다.
system_level_heat_limit(side::SystemLevelSideMA, flow, inlet, pressure, difference_K) = Inf

# 명목 UA / N (G = 1). 습공기는 비습도를 입구 값에 두고 현열로 명목 출구 온도를 센다.
function system_level_unit_conductance(side::SystemLevelSideMA, flow, inlet, heat_W, pressure)
    air = side.fluid.air
    outlet_K = clamp(inlet[1] + heat_W / (flow * moist_air_specific_heat(air, inlet[1], inlet[2])),
        air.minimum_temperature_K, air.maximum_temperature_K)
    _, viscosity, conductivity, prandtl = moist_air_pipe_properties(air, (inlet[1] + outlet_K) / 2, inlet[2])
    nusselt = system_level_nusselt(side, system_level_reynolds(side, flow, viscosity), prandtl)
    return nusselt * conductivity / SYSTEM_LEVEL_SEGMENTS
end

# 명목 유량 용량 ṁ c_p [W/K] (이분법 범위).
system_level_capacity(side::SystemLevelSide, flow, inlet, pressure) = flow * side_specific_heat(side, inlet[1], pressure)
system_level_capacity(side::SystemLevelSideMA, flow, inlet, pressure) =
    flow * moist_air_specific_heat(side.fluid.air, inlet[1], inlet[2])

"""
    system_level_moist_fit(sides, heat_W, flows, inlets, pressures, arrangement)

습공기 쪽이 있는 명목점 맞춤: 두 쪽의 명목 구간 UA (명목 입구와 출구 물성)를 같게 두고 |Q₁| = Q_nominal이 되는
형상 배율 (G₁, G₂)를 이분법으로 찾는다. (G₁, G₂, 정상 해)를 돌려준다.
"""
function system_level_moist_fit(sides, heat_W, flows, inlets, pressures, arrangement)
    n = SYSTEM_LEVEL_SEGMENTS
    orders = (collect(1:n), arrangement === :parallel ? collect(1:n) : collect(n:-1:1))
    unit = system_level_unit_conductances(sides, heat_W, flows, inlets, pressures)
    geometry(conductance) = (conductance / unit[1], conductance / unit[2])
    scaled(conductance) = ntuple(index -> with_geometry(sides[index], geometry(conductance)[index]), 2)
    solution(conductance, start) = system_level_moist_steady_solution(scaled(conductance), flows, inlets, pressures,
        orders; start=start)
    capacity = min(system_level_capacity(sides[1], flows[1], inlets[1], pressures[1]),
        system_level_capacity(sides[2], flows[2], inlets[2], pressures[2]))
    # 2상 쪽에서는 정상 해가 여럿이고 Q(UA)가 단조롭지 않다. 작은 UA에서 앞 해를 시작값으로 조금씩 키워
    # Q_nominal을 처음 넘는 구간을 찾는다.
    growth = any(side -> side isa SystemLevelSide2P, sides) ? 1.2 : 2.0
    high = 1e-2 * min(capacity, heat_W / 100)
    low = high / growth
    start = system_level_steady_start(sides, inlets)
    heat, unknowns = solution(high, start)
    while abs(heat) < heat_W
        low = high
        start = unknowns
        high *= growth
        if high > 1e6 * capacity
            throw(ArgumentError("nominal heat transfer $heat_W W is not reachable"))
        end
        heat, unknowns = solution(high, start)
    end
    for _ in 1:45
        middle = sqrt(low * high)
        heat, unknowns = solution(middle, start)
        if abs(heat) < heat_W
            low = middle
            start = unknowns
        else
            high = middle
        end
    end
    conductance = sqrt(low * high)
    _, unknowns = solution(conductance, start)
    return geometry(conductance)..., unknowns
end

# 습공기 쪽 손실 계수: Δp_nominal = 2 K ṁ √(ṁ² + ṁ_th²) / (4 ρ̄), ρ̄는 명목 입구·출구 상태 밀도 평균 (중간 압력).
function with_loss_fit(side::SystemLevelSideMA, nominal_pressure_drop_Pa, middle_pressure_Pa, inlet, outlet)
    air = side.fluid.air
    flow = side.nominal_mass_flow_kg_s
    density = (system_level_ma_density(air, inlet[1], inlet[2], middle_pressure_Pa) +
               system_level_ma_density(air, outlet[1], outlet[2], middle_pressure_Pa)) / 2
    threshold = 1e-4 * flow
    loss_coefficient = 2 * density * nominal_pressure_drop_Pa / (flow * sqrt(flow^2 + threshold^2))
    return SystemLevelSide(side.volume_m3, side.area_A_m2, side.area_B_m2, flow, loss_coefficient, side.nusselt_a,
        side.nusselt_b, side.nusselt_c, side.laminar_nusselt, side.blend_exponent, side.geometry_factor,
        side.initial_pressure_Pa, side.initial_temperature_K, side.fluid)
end

# 쪽 하나의 명목 출구 상태 (T_out, x_out): 정상 해의 마지막 구간.
function system_level_steady_outlet(side, unknowns, order)
    n = SYSTEM_LEVEL_SEGMENTS
    last_segment = last(order)
    if side isa SystemLevelSideMA
        return (unknowns[last_segment], unknowns[n + last_segment])
    end
    return (unknowns[last_segment], 0.0)
end

# 습공기 쪽 키워드 (쪽 번호 #).
const SYSTEM_LEVEL_MA_SIDE_KEYWORDS = ("RH_in_nominal_#", "RH_init_#", "RH_ws_#", "tau_condensation_#_s")

const SYSTEM_LEVEL_MA_KEYWORDS = Set(vcat(collect(SYSTEM_LEVEL_KEYWORDS),
    [side_keyword(name, index) for index in 1:2 for name in SYSTEM_LEVEL_MA_SIDE_KEYWORDS]))

function system_level_ma_keywords_side(air::MoistAirProperties, index, keywords, default_volume)
    base = system_level_keywords_side(air, index, keywords, default_volume)
    pick(name, default) = get(keywords, side_keyword(name, index), default)
    saturation = pick("RH_ws_#", 1.0)
    if saturation <= 0 || saturation > 1
        throw(ArgumentError("RH_ws_$index must be in (0, 1]"))
    end
    time_constant = positive_liquid_parameter(pick("tau_condensation_#_s", 1e-3), :tau_condensation_s)
    initial = moist_air_specific_humidity(air, base.initial_pressure_Pa, base.initial_temperature_K,
        :relative_humidity, pick("RH_init_#", 0.5); saturation_humidity=saturation)
    return with_side_fluid(SystemLevelSide(base.volume_m3, base.area_A_m2, base.area_B_m2,
        base.nominal_mass_flow_kg_s, base.loss_coefficient, base.nusselt_a, base.nusselt_b, base.nusselt_c,
        base.laminar_nusselt, base.blend_exponent, base.geometry_factor, base.initial_pressure_Pa,
        base.initial_temperature_K, SystemLevelMoistAir(air, saturation, time_constant, initial)), air)
end

function system_level_moist_build(fluids, default_volumes, default_drops, keywords)
    for key in keys(keywords)
        if key ∉ SYSTEM_LEVEL_MA_KEYWORDS
            throw(ArgumentError("unknown System-Level heat exchanger keyword $key"))
        end
    end
    sides = ntuple(2) do index
        fluid = fluids[index]
        fluid isa MoistAirProperties ? system_level_ma_keywords_side(fluid, index, keywords, default_volumes[index]) :
            system_level_keywords_side(fluid, index, keywords, default_volumes[index])
    end
    pick(name, index, default) = get(keywords, side_keyword(name, index), default)
    arrangement = liquid_choice(get(keywords, :flow_arrangement, :counter), :flow_arrangement,
        SYSTEM_LEVEL_FLOW_ARRANGEMENTS)
    drops = ntuple(index -> positive_liquid_parameter(pick("delta_p_nominal_#_Pa", index, default_drops[index]),
        :delta_p_nominal_Pa), 2)
    pressures = ntuple(index -> positive_liquid_parameter(pick("p_in_nominal_#_Pa", index, 101325.0),
        :p_in_nominal_Pa), 2)
    middle = ntuple(index -> pressures[index] - drops[index] / 2, 2)
    temperatures = (pick("T_in_nominal_#_K", 1, 333.15), pick("T_in_nominal_#_K", 2, 293.15))
    # 명목 입구 비습도는 입구 압력에서 상대 습도로 정한다.
    inlets = ntuple(2) do index
        side = sides[index]
        if side isa SystemLevelSideMA
            humidity = moist_air_specific_humidity(side.fluid.air, pressures[index], temperatures[index],
                :relative_humidity, pick("RH_in_nominal_#", index, 0.5))
            return (temperatures[index], humidity)
        end
        return (temperatures[index], 0.0)
    end
    heat = positive_liquid_parameter(get(keywords, :heat_nominal_W, 1000.0), :heat_nominal_W)
    if haskey(keywords, :T_out_nominal_1_K)
        if sides[1] isa SystemLevelSideMA
            throw(ArgumentError("T_out_nominal_1_K is supported only for a thermal liquid or gas side 1"))
        end
        change = side_enthalpy(sides[1], temperatures[1], pressures[1]) -
                 side_enthalpy(sides[1], keywords[:T_out_nominal_1_K], pressures[1] - drops[1])
        heat = sides[1].nominal_mass_flow_kg_s * abs(change)
    end
    flows = ntuple(index -> sides[index].nominal_mass_flow_kg_s, 2)
    geometry_1, geometry_2, unknowns = system_level_moist_fit(sides, heat, flows, inlets, middle, arrangement)
    n = SYSTEM_LEVEL_SEGMENTS
    orders = (collect(1:n), arrangement === :parallel ? collect(1:n) : collect(n:-1:1))
    counts = map(system_level_steady_count, sides)
    side_unknowns = (unknowns[1:counts[1]], unknowns[counts[1] .+ (1:counts[2])])
    geometry = (geometry_1, geometry_2)
    fitted = ntuple(2) do index
        side = with_geometry(sides[index], geometry[index])
        outlet = system_level_steady_outlet(side, side_unknowns[index], orders[index])
        if side isa SystemLevelSideMA
            return with_loss_fit(side, drops[index], middle[index], inlets[index], outlet)
        end
        return with_loss_fit(side, drops[index], middle[index], inlets[index][1], outlet[1])
    end
    return SystemLevelHeatExchanger(fitted[1], fitted[2])
end

"""
    SystemLevelHeatExchangerMAMA(; air=DEFAULT_MOIST_AIR, keywords...)

System-Level Heat Exchanger (MA-MA)다. 포트 (A1, A1 에너지, A1 수증기, B1, …, B2 수증기),
상태 (p₁, T₁,₁..₃, x₁,₁..₃, p₂, T₂,₁..₃, x₂,₁..₃), 출력 (Q₁, Q₂ [W], 응결 W₁, W₂ [kg/s])이다.
기본 부피 0.1 m³, Δp_nominal 1 kPa. 키워드는 `SystemLevelHeatExchangerGG`와 같고 쪽 i마다
`RH_in_nominal_i=0.5` (명목 입구 상대 습도), `RH_init_i=0.5`, `RH_ws_i=1` (포화 상대 습도),
`tau_condensation_i_s=1e-3`이 더 있다. `T_out_nominal_1_K`는 쓸 수 없다. 식은 파일 머리말을 본다.
"""
SystemLevelHeatExchangerMAMA(; air=DEFAULT_MOIST_AIR, keywords...) =
    system_level_moist_build((air, air), (0.1, 0.1), (1000.0, 1000.0), Dict(keywords))

"""
    SystemLevelHeatExchangerTLMA(; fluid=water_thermal_liquid_predefined(), air=DEFAULT_MOIST_AIR, keywords...)

System-Level Heat Exchanger (TL-MA)다 (쪽 1 열액체: 부피 0.001 m³, Δp 10 kPa; 쪽 2 습공기: 부피 0.1 m³, Δp 1 kPa).
출력은 (Q₁, Q₂ [W], 응결 W₂ [kg/s])다. 키워드는 `SystemLevelHeatExchangerMAMA`와 같다 (습공기 키워드는 쪽 2).
`T_out_nominal_1_K` (열액체 출구)를 쓸 수 있다.
"""
SystemLevelHeatExchangerTLMA(; fluid=water_thermal_liquid_predefined(), air=DEFAULT_MOIST_AIR, keywords...) =
    system_level_moist_build((fluid, air), (0.001, 0.1), (10000.0, 1000.0), Dict(keywords))
