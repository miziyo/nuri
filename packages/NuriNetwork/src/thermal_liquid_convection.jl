# 열액체 포트의 대류 (풍상 내부 에너지와 작은 유량의 열전도)를 조립한다.
# 포트로 들어가는 질량 유량 ṁ [kg/s]와 에너지 유량 Φ [W]는 절점에서 부품 안으로 들어가는 방향이 양이다.

"""
    port_conductance(fluid, area_m2)

포트 대류의 열전도 계수 G = k_cv S/L [kg/s]다. S는 포트 단면적, L = √(4S/π)는 포트 지름이다.
(Simscape의 길이 척도 √(4S/π)는 최대 종횡비 5의 한계 5√(4S/π)보다 항상 작다.)
"""
port_conductance(fluid::ThermalLiquidFluid, area_m2) = fluid.conduction_ratio_kg_ms * area_m2 / sqrt(4 * area_m2 / π)

"""
    port_conductance(fluid, area_m2, length_scale_m)

길이 척도 L_s를 받는 포트 대류의 열전도 계수 G = k_cv S/L [kg/s]다. L = min(L_s, 5√(4S/π))이다
(최대 종횡비 5). 관은 L_s = L_pipe/2를 쓴다.
"""
function port_conductance(fluid::ThermalLiquidFluid, area_m2, length_scale_m)
    maximum_length_m = 5 * sqrt(4 * area_m2 / π)
    conduction_length_m = length_scale_m < maximum_length_m ? length_scale_m : maximum_length_m
    return fluid.conduction_ratio_kg_ms * area_m2 / conduction_length_m
end

# 포트 대류 식이 쓰는 열 위치. 0인 열은 상수이거나 상태라서 ∂F/∂z에 들어가지 않는다.
struct ConvectionColumns
    flow::Int
    energy::Int
    temperature::Int
    inner_energy::Int
end

"""
    evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, columns, flow_sign,
        mass_flow_kg_s, energy_flow_W, port_temperature_K, inner_energy_J_kg, energy_row, temperature_row,
        pressure_port, temperature_port)

포트 하나의 대류 식 두 개를 더한다. M = √(ṁ² + 4G²), ṁ⁺ = (M + ṁ)/2, ṁ⁻ = (M − ṁ)/2,
u_in = u(T_node, p), ρ_c = ρ(T_c, p), u_c = u(T_c, p)일 때
- 에너지 식: Φ − ṁ⁺ u_in + ṁ⁻ u_I − ṁ p/ρ_c = 0,
- 풍상 온도 식: 2G (u_c − (ṁ⁺ u_in + ṁ⁻ u_I)/M) = 0이다 (상수 2G는 행 크기를 맞춘다).
들어오는 흐름 (ṁ > 0)은 절점의 내부 에너지 u_in을, 나가는 흐름은 부품 안의 u_I를 나른다.
ṁ = 0에서는 Φ = G (u_in − u_I)로 열전도만 남는다. T_c [K]는 풍상 온도 (내부 미지수)다.
`flow_sign`은 ṁ = flow_sign · z[columns.flow]의 부호다.
"""
@inline function evaluate_port_convection!(residual, jacobian, fluid, conductance, view, point, columns, flow_sign,
        mass_flow_kg_s, energy_flow_W, port_temperature_K, inner_energy_J_kg, energy_row, temperature_row,
        pressure_port, temperature_port)
    pressure_Pa = across(point, view, pressure_port)
    node_temperature_K = across(point, view, temperature_port)
    pressure_node = port_node(view, pressure_port)
    temperature_node = port_node(view, temperature_port)

    incoming = tl_internal_energy(fluid, node_temperature_K, pressure_Pa)
    port_density = tl_density(fluid, port_temperature_K, pressure_Pa)
    port_energy = tl_internal_energy(fluid, port_temperature_K, pressure_Pa)

    magnitude = sqrt(mass_flow_kg_s^2 + 4 * conductance^2)
    inflow = (magnitude + mass_flow_kg_s) / 2
    outflow = (magnitude - mass_flow_kg_s) / 2
    inflow_share = inflow / magnitude
    outflow_share = outflow / magnitude
    density = port_density.value

    # 에너지 식 Φ − ṁ⁺ u_in + ṁ⁻ u_I − ṁ p/ρ_c = 0.
    energy_residual = energy_flow_W - inflow * incoming.value + outflow * inner_energy_J_kg -
        mass_flow_kg_s * pressure_Pa / density
    residual[energy_row] += energy_residual
    add_jacobian!(jacobian, energy_row, columns.energy, 1.0)
    # dṁ⁺/dṁ = ṁ⁺/M, dṁ⁻/dṁ = −ṁ⁻/M.
    energy_flow_slope = -inflow_share * incoming.value - outflow_share * inner_energy_J_kg - pressure_Pa / density
    add_jacobian!(jacobian, energy_row, columns.flow, flow_sign * energy_flow_slope)
    add_jacobian!(jacobian, energy_row, temperature_node, -inflow * incoming.slope_T)
    energy_pressure_slope = -inflow * incoming.slope_p - mass_flow_kg_s / density +
        mass_flow_kg_s * pressure_Pa * port_density.slope_p / density^2
    add_jacobian!(jacobian, energy_row, pressure_node, energy_pressure_slope)
    add_jacobian!(jacobian, energy_row, columns.temperature,
        mass_flow_kg_s * pressure_Pa * port_density.slope_T / density^2)
    add_jacobian!(jacobian, energy_row, columns.inner_energy, outflow)

    # 풍상 온도 식 u_c − (ṁ⁺ u_in + ṁ⁻ u_I)/M = 0에 상수 2G를 곱한다 (Newton 걸음은 바뀌지 않는다).
    # 그대로 두면 ṁ ≈ 0에서 ṁ 기울기가 (u_in − u_I)/(4G)로 커져 (G가 작으면 1e10 정도)
    # 희소 블록 분해의 상대 피벗 검사 (1e-12 × 블록 최대값)를 통과하지 못한다.
    row_scale = 2 * conductance
    temperature_residual = port_energy.value - inflow_share * incoming.value - outflow_share * inner_energy_J_kg
    residual[temperature_row] += row_scale * temperature_residual
    add_jacobian!(jacobian, temperature_row, columns.temperature, row_scale * port_energy.slope_T)
    add_jacobian!(jacobian, temperature_row, pressure_node,
        row_scale * (port_energy.slope_p - inflow_share * incoming.slope_p))
    add_jacobian!(jacobian, temperature_row, temperature_node, -row_scale * inflow_share * incoming.slope_T)
    add_jacobian!(jacobian, temperature_row, columns.inner_energy, -row_scale * outflow_share)
    # d(ṁ⁺/M)/dṁ = 2G²/M³ = −d(ṁ⁻/M)/dṁ.
    share_slope = 2 * conductance^2 / magnitude^3
    add_jacobian!(jacobian, temperature_row, columns.flow,
        flow_sign * (-row_scale * share_slope * (incoming.value - inner_energy_J_kg)))
    return port_density
end

# Newton 보정량의 온도 한도 [K]. 흐름이 거의 없는 시작점에서 포트 대류 식의 선형화가 크게 틀려
# 온도와 내부 에너지 보정량이 표 범위를 크게 벗어나는 것을 막는다. 해는 바뀌지 않는다.
const TL_NEWTON_TEMPERATURE_STEP_K = 25.0

# 보정량 step[index]를 ±limit 안으로 자른다. index가 0이면 아무것도 하지 않는다.
@inline function clip_newton_step!(step, index, limit)
    if index > 0
        step[index] = clamp(step[index], -limit, limit)
    end
    return nothing
end

# 내부 에너지 보정량 한도 [J/kg] = 온도 한도 × 표의 가장 큰 c_p.
thermal_liquid_energy_step_limit(fluid) = TL_NEWTON_TEMPERATURE_STEP_K * maximum(fluid.specific_heat_J_kgK)

# 짝수 번째 포트 (열액체 에너지 절점, 2·k)의 온도 보정량을 자른다.
@inline function clip_port_temperature_steps!(step, view, port_count)
    for k in 1:port_count
        clip_newton_step!(step, port_node(view, 2k), TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end
