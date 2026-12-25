# 기체 포트의 대류 (풍상 전엔탈피와 작은 유량의 역류 문턱)와 기체 부품의 공통 조립 도우미를 정의한다.
# 포트로 들어가는 질량 유량 ṁ [kg/s]와 에너지 유량 Φ [W]는 절점에서 부품 안으로 들어가는 방향이 양이다.
# 두 포트 부품의 포트 순서는 (A 질량, A 에너지, B 질량, B 에너지)다.

const GAS_PORT = (Gas, GasEnergy)
const GAS_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX)
const GAS_TWO_PORTS = (Gas, GasEnergy, Gas, GasEnergy)
const GAS_TWO_PORT_SUFFIXES = ("", THERMAL_LIQUID_ENERGY_SUFFIX, "", THERMAL_LIQUID_ENERGY_SUFFIX)

"""
    gas_port_convection(gas, area_m2, p, T_node, mass_flow, energy_flow, T_out, inner_total_enthalpy)
        -> (energy_residual, outlet_residual)

포트 하나의 대류 식 두 개의 잔차를 반환한다 (Simscape `port_convection`과 같은 해).
ρ_in = ρ(T_node, p), a_in = a(T_node, p), ht_in = h(T_node, p) + (ṁ/(S ρ_in))²/2,
ṁ_rev = Mach_rev ρ_in a_in S, M = √(ṁ² + ṁ_rev²), ṁ⁺ = (M + ṁ)/2, ṁ⁻ = (M − ṁ)/2일 때
- 에너지 식 [W]: Φ − ṁ⁺ ht_in + ṁ⁻ ht_I = 0 (Simscape는 M으로 나눈 꼴이다),
- 나가는 온도 식 [K]: (h(T_out, p) + (ṁ/(S ρ(T_out, p)))²/2 − ht_I)/c_p = 0이다.
들어오는 흐름 (ṁ > 0)은 절점의 전엔탈피를, 나가는 흐름은 부품 안의 전엔탈피 ht_I [J/kg]를 나른다.
ṁ = 0에서는 Φ = ṁ_rev (ht_in − ht_I)/2만 남는다. 인수는 실수 또는 이중수다.
"""
@inline function gas_port_convection(gas, area_m2, p, T_node, mass_flow, energy_flow, T_out, inner_total_enthalpy)
    # 들어오는 기체의 상태 (절점 온도).
    inflow_density = gas_density(gas, T_node, p)
    inflow_velocity = mass_flow / (area_m2 * inflow_density)
    inflow_total_enthalpy = gas_enthalpy(gas, T_node, p) + inflow_velocity^2 / 2

    # 역류 문턱과 매끈한 풍상 가중치.
    reversal_flow = gas.reversal_mach * inflow_density * gas_sound_speed(gas, T_node, p) * area_m2
    magnitude = sqrt(mass_flow^2 + reversal_flow^2)
    inflow = (magnitude + mass_flow) / 2
    outflow = (magnitude - mass_flow) / 2
    energy_residual = energy_flow - inflow * inflow_total_enthalpy + outflow * inner_total_enthalpy

    # 나가는 기체의 온도 T_out: 부품 안의 전엔탈피와 같은 전엔탈피를 갖는다.
    outflow_velocity = mass_flow / (area_m2 * gas_density(gas, T_out, p))
    outflow_total_enthalpy = gas_enthalpy(gas, T_out, p) + outflow_velocity^2 / 2
    outlet_residual = (outflow_total_enthalpy - inner_total_enthalpy) / gas_enthalpy_scale(gas)
    return energy_residual, outlet_residual
end

"""
    gas_local_columns(view, Val(P), Val(I))

이중수의 국소 미지수가 쓰는 야코비안 열 번호를 반환한다: 포트 P개의 절점 위치량 (기준 절점은 0),
그다음 내부 미지수 I개다.
"""
@inline function gas_local_columns(view, ::Val{P}, ::Val{I}) where {P, I}
    return ntuple(Val(P + I)) do k
        k <= P ? port_node(view, k) : view.internals[k - P]
    end
end

"""
    gas_local_values(point, view, Val(P), Val(I))

`gas_local_columns`와 같은 순서의 값 (포트 위치량 P개, 내부 미지수 I개)을 반환한다.
"""
@inline function gas_local_values(point, view, ::Val{P}, ::Val{I}) where {P, I}
    return ntuple(Val(P + I)) do k
        k <= P ? across(point, view, k) : internal(point, view, k - P)
    end
end

"""
    add_gas_two_port_flows!(residual, jacobian, view, point)

두 포트 부품의 절점 보존식에 ṁ_A = ṁ, ṁ_B = −ṁ, Φ_A, Φ_B를 더한다.
내부 미지수 (1) ṁ, (2) Φ_A, (3) Φ_B를 쓴다.
"""
@inline function add_gas_two_port_flows!(residual, jacobian, view, point)
    columns = view.internals
    mass_flow_kg_s = internal(point, view, 1)
    add_flow!(residual, view, 1, mass_flow_kg_s)
    add_flow!(residual, view, 3, -mass_flow_kg_s)
    add_flow!(residual, view, 2, internal(point, view, 2))
    add_flow!(residual, view, 4, internal(point, view, 3))
    add_jacobian!(jacobian, port_node(view, 1), columns[1], 1.0)
    add_jacobian!(jacobian, port_node(view, 3), columns[1], -1.0)
    add_jacobian!(jacobian, port_node(view, 2), columns[2], 1.0)
    add_jacobian!(jacobian, port_node(view, 4), columns[3], 1.0)
    return nothing
end

"""
    gas_two_port_convection(gas, area_a_m2, area_b_m2, variables)

두 포트 부품의 대류 식 네 개 (A 에너지, B 에너지, A 나가는 온도, B 나가는 온도)를 반환한다.
variables는 (p_A, T_A, p_B, T_B, ṁ, Φ_A, Φ_B, ht_I, T_outA, T_outB, …) 순서의 이중수다.
B로 들어가는 유량은 −ṁ이다.
"""
@inline function gas_two_port_convection(gas, area_a_m2, area_b_m2, variables)
    pressure_a = variables[1]
    temperature_a = variables[2]
    pressure_b = variables[3]
    temperature_b = variables[4]
    mass_flow = variables[5]
    inner_total_enthalpy = variables[8]
    energy_a, outlet_a = gas_port_convection(gas, area_a_m2, pressure_a, temperature_a, mass_flow,
        variables[6], variables[9], inner_total_enthalpy)
    energy_b, outlet_b = gas_port_convection(gas, area_b_m2, pressure_b, temperature_b, -mass_flow,
        variables[7], variables[10], inner_total_enthalpy)
    return energy_a, energy_b, outlet_a, outlet_b
end

# 두 포트 부품 내부 미지수의 시작값: ṁ = 0, Φ = 0, ht_I = h(T_atm), T_out = T_atm.
function gas_two_port_start(gas::GasProperties)
    temperature_K = gas.atmospheric_temperature_K
    return [0.0, 0.0, 0.0, gas_enthalpy(gas, temperature_K, gas.atmospheric_pressure_Pa), temperature_K, temperature_K]
end

# 전엔탈피 보정량 한도 [J/kg] = 온도 한도 × c_p.
gas_enthalpy_step_limit(gas::GasProperties) = TL_NEWTON_TEMPERATURE_STEP_K * gas_enthalpy_scale(gas)

# 두 포트 부품 (내부 미지수 [ṁ, Φ_A, Φ_B, ht_I, T_outA, T_outB, …])의 Newton 보정량 한도.
# 절점 온도와 T_out은 ±25 K, ht_I는 ±25 K × c_p다. 해는 바뀌지 않는다.
@inline function limit_gas_two_port_step!(step, gas, view)
    clip_port_temperature_steps!(step, view, 2)
    clip_newton_step!(step, view.internals[4], gas_enthalpy_step_limit(gas))
    clip_newton_step!(step, view.internals[5], TL_NEWTON_TEMPERATURE_STEP_K)
    clip_newton_step!(step, view.internals[6], TL_NEWTON_TEMPERATURE_STEP_K)
    return nothing
end
