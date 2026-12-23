# 작업 506: 기체 이젝터 (Simscape Fluids Ejector (G)). 원본은 암호화 `.sscp`라 문서 식과 PC 탐침 (2026-12-23)을 따른다.

"""
    EjectorG(; throat_area_m2=1e-4, nozzle_area_ratio=3, mixing_area_ratio=8, minimum_secondary_area_ratio=0.1,
             primary_loss=0.95, secondary_loss=0.85, expansion_loss=0.88, mixing_loss=0.84,
             area_A_m2=0.01, area_B_m2=0.01, area_S_m2=0.01)

Simscape Ejector (G). 포트는 (A 1차 입구, B 출구, S 2차 흡입)이다 (Simscape LConn [A], RConn [B S]).
완전 기체 γ = c_p / (c_p − R), B_c = (2/(γ+1))^(γ/(γ−1)). 입구 정체 상태는 포트 절점 (p_0, T_0)이다.

유량 (1차 S_pt = 목 면적, η_p / 2차 S_st, η_s), r = max(p_m / p_0, B_c) (막힘), 역류는 `ejector_nozzle_flow`:

    ṁ = S √η √(2γ/(γ−1) p_0 ρ_0 (r^(2/γ) − r^((γ+1)/γ))) g(1 − r),  g(x) = (x²/(x² + δ²))^(1/4), δ = 1e-3

손실 계수는 √η로 들어간다 (PC 탐침: 막힌 1차 유량이 문서 식의 1/√0.95배).
1차 분류 팽창 면적비 S_pe/S_pt = ψ_e (S/S*)(r_A), r_A = p_m / p_A (등엔트로피 면적비 × ψ_e).
2차 목 면적 S_st = (AR_m − max(S_pe/S_pt, AR_n)) S_pt, 아래 한계 AR_min S_pt.
속도 v_pe = √(2γ/(γ−1) R T_0A (1 − r_A^((γ−1)/γ))), v_st는 r_S = max(p_m/p_S, B_c)로 같은 꼴 (손실 없음).
혼합: v_m = ψ_m (ṁ_A v_pe + ṁ_S⁺ v_st) / (ṁ_A + ṁ_S⁺) (ṁ_S⁺ = max(ṁ_S, 0)), T_m = T_0m − v_m² / (2 c_p) (T_0m은 ṁ 가중 평균), M_m = v_m / a(T_m).
디퓨저 출구 정체압 p_d: M_m ≤ 1이면 p_m (1 + (γ−1)/2 M_m²)^(γ/(γ−1)), M_m > 1이면 수직 충격파 뒤 정체압.
모드: p_m* = min(p_A, p_S) B_c. p_B ≤ p_d(p_m*)이면 임계 모드 p_m = p_m*, 아니면 p_d(p_m) = p_B.
에너지: Φ_A + Φ_B + Φ_S = 0, 세 포트가 블록 안 전엔탈피 ht_I 하나로 대류한다.

가정과 알려진 차이:
- 유량 식 (g, 역류 밀도)은 PC 탐침 34점에서 상대 1e-6 안으로 맞는다.
- 혼합 속도는 2차 유량이 작은 구간 (p_m / p_S 0.97~1.09)에서 Simscape와 다르다 (Simscape는 매끈한 전환을 쓰는 것으로 보이나
  식 미확인). 이 구간의 p_m, 따라서 ṁ_S가 Simscape와 다를 수 있다.

내부 미지수: (1) ṁ_A, (2) ṁ_S, (3) p_m, (4) Φ_A, (5) Φ_B, (6) Φ_S, (7) ht_I, (8) T_outA, (9) T_outB, (10) T_outS.
"""
struct EjectorG <: Component
    throat_area_m2::Float64
    nozzle_area_ratio::Float64
    mixing_area_ratio::Float64
    minimum_secondary_area_ratio::Float64
    primary_loss::Float64
    secondary_loss::Float64
    expansion_loss::Float64
    mixing_loss::Float64
    area_a_m2::Float64
    area_b_m2::Float64
    area_s_m2::Float64
    gas::GasProperties{PerfectGas}
end

# 노즐 유량의 저유량 매끈함 폭 δ [-] (PC 탐침: 거꾸로 푼 δ가 0.996e-3~1.002e-3).
const EJECTOR_FLOW_SMOOTHING = 1e-3

function EjectorG(; throat_area_m2=1e-4, nozzle_area_ratio=3, mixing_area_ratio=8, minimum_secondary_area_ratio=0.1,
        primary_loss=0.95, secondary_loss=0.85, expansion_loss=0.88, mixing_loss=0.84,
        area_A_m2=0.01, area_B_m2=0.01, area_S_m2=0.01)
    losses = (primary_loss, secondary_loss, expansion_loss, mixing_loss)
    if any(value -> value <= 0 || value > 1, losses)
        throw(ArgumentError("ejector loss coefficients must be in (0, 1]"))
    end
    nozzle = positive_liquid_parameter(nozzle_area_ratio, :nozzle_area_ratio)
    mixing = positive_liquid_parameter(mixing_area_ratio, :mixing_area_ratio)
    if nozzle < 1 || mixing <= nozzle
        throw(ArgumentError("area ratios must satisfy 1 <= nozzle_area_ratio < mixing_area_ratio"))
    end
    return EjectorG(positive_liquid_parameter(throat_area_m2, :throat_area_m2), nozzle, mixing,
        positive_liquid_parameter(minimum_secondary_area_ratio, :minimum_secondary_area_ratio),
        Float64(primary_loss), Float64(secondary_loss), Float64(expansion_loss), Float64(mixing_loss),
        positive_liquid_parameter(area_A_m2, :area_A_m2), positive_liquid_parameter(area_B_m2, :area_B_m2),
        positive_liquid_parameter(area_S_m2, :area_S_m2), DEFAULT_GAS)
end

function with_domain_parameters(component::EjectorG, port_parameters)
    fields = [getfield(component, name) for name in fieldnames(EjectorG)]
    fields[end] = port_parameters[1]
    return EjectorG(fields...)
end

port_domains(::EjectorG) = (GAS_TWO_PORTS..., Gas, GasEnergy)
port_node_suffixes(::EjectorG) = (GAS_TWO_PORT_SUFFIXES..., GAS_PORT_SUFFIXES...)
component_internals(::EjectorG) = 10
is_linear(::EjectorG) = false

function initial_internals(component::EjectorG)
    gas = component.gas
    temperature = gas.atmospheric_temperature_K
    enthalpy = gas_enthalpy(gas, temperature)
    critical = ejector_critical_ratio(ejector_stream(gas))
    flow = component.throat_area_m2 * sqrt(gas.atmospheric_pressure_Pa * gas_density(gas, temperature,
        gas.atmospheric_pressure_Pa))
    return [flow, flow, critical * gas.atmospheric_pressure_Pa, flow * enthalpy, -2 * flow * enthalpy,
        flow * enthalpy, enthalpy, temperature, temperature, temperature]
end

function limit_newton_step!(component::EjectorG, view, point, step)
    gas = component.gas
    clip_newton_step!(step, view.internals[7], gas_enthalpy_step_limit(gas))
    for k in 8:10
        clip_newton_step!(step, view.internals[k], TL_NEWTON_TEMPERATURE_STEP_K)
        limit_positive_ratio_step!(step, view.internals[k], point.z)
    end
    limit_positive_ratio_step!(step, view.internals[3], point.z)
    for port in 1:6
        limit_positive_ratio_step!(step, port_node(view, port), point.z)
    end
    return nothing
end

# a^b = exp(b ln a) (a > 0). 습공기에서는 지수 γ도 이중수다.
@inline ejector_power(base, exponent) = exp(exponent * log(base))

# 흐름 하나의 물성 (R [J/(kg·K)], c_p [J/(kg·K)]). 기체는 상수, 습공기는 입구 (T, x_w)의 혼합 값 (실수 또는 이중수).
ejector_stream(gas::GasProperties) = (gas_constant=specific_gas_constant(gas.model), specific_heat=gas_specific_heat(gas))

# γ = c_p / (c_p − R).
@inline function ejector_heat_ratio(stream)
    return stream.specific_heat / (stream.specific_heat - stream.gas_constant)
end

# 임계 압력비 B_c = (2/(γ+1))^(γ/(γ−1)).
@inline function ejector_critical_ratio(stream)
    gamma = ejector_heat_ratio(stream)
    return ejector_power(2 / (gamma + 1), gamma / (gamma - 1))
end

# 노즐 유량 함수 √(2γ/(γ−1) p_0 ρ_0 (r^(2/γ) − r^((γ+1)/γ))) [kg/(s m²)], r는 이미 [B_c, 1]로 자른 값.
@inline function ejector_flux(gamma, pressure, density, ratio)
    bracket = ejector_power(ratio, 2 / gamma) - ejector_power(ratio, (gamma + 1) / gamma)
    return sqrt(2 * gamma / (gamma - 1) * pressure * density * bracket)
end

"""
    ejector_nozzle_flow(stream, area_m2, loss, inlet_pressure, inlet_temperature, mixing_pressure)

노즐 유량 ṁ = ± S √η √(2γ/(γ−1) p_up ρ_ref F(r)) g(1 − r)다 (PC 탐침 2026-12-23).
- 순방향 (p_m < p_0): p_up = p_0, ρ_ref = ρ(p_0, T_0), r = p_m / p_0.
- 역류 (p_m > p_0, ṁ < 0): p_up = p_m, ρ_ref = ρ(p_0, T_0) (입구 쪽 밀도), r = p_0 / p_m.
F(r) = r^(2/γ) − r^((γ+1)/γ)이고 r < B_c이면 r = B_c (막힘).
g(x) = (x² / (x² + δ²))^(1/4), δ = 1e-3 (x = 1 − r, 자르기 전 r)는 r → 1에서 ṁ을 (1 − r)에 비례하게 만든다.
"""
@inline function ejector_nozzle_flow(stream, area_m2, loss, inlet_pressure, inlet_temperature, mixing_pressure)
    gamma = ejector_heat_ratio(stream)
    critical = ejector_critical_ratio(stream)
    density = inlet_pressure / (stream.gas_constant * inlet_temperature)
    reverse = dual_value(mixing_pressure) > dual_value(inlet_pressure)
    upstream_pressure = reverse ? mixing_pressure : inlet_pressure
    ratio = reverse ? inlet_pressure / mixing_pressure : mixing_pressure / inlet_pressure
    gap = 1 - ratio
    smoothing = (gap^2 / (gap^2 + EJECTOR_FLOW_SMOOTHING^2))^(1 / 4)
    if dual_value(ratio) < critical
        ratio = zero(ratio) + critical
    end
    flow = area_m2 * sqrt(loss) * ejector_flux(gamma, upstream_pressure, density, ratio) * smoothing
    return reverse ? -flow : flow
end

# 노즐 출구 속도 √(2γ/(γ−1) R T_0 (1 − r^((γ−1)/γ))), r ≥ 1이면 0.
@inline function ejector_jet_velocity(stream, inlet_temperature, ratio)
    if dual_value(ratio) >= 1
        return zero(ratio)
    end
    gamma = ejector_heat_ratio(stream)
    gas_constant = stream.gas_constant
    return sqrt(2 * gamma / (gamma - 1) * gas_constant * inlet_temperature * (1 - ejector_power(ratio, (gamma - 1) / gamma)))
end

# 1차 분류 팽창 면적비 S_pe / S_pt = ψ_e (S / S*)(r) (등엔트로피 면적비, r < B_c), r ≥ B_c이면 AR_n.
@inline function ejector_expansion_area_ratio(ejector::EjectorG, stream, ratio)
    gamma = ejector_heat_ratio(stream)
    # 아음속 분류 (r ≥ B_c)는 노즐 밖에서 팽창하지 않는다 (등엔트로피 면적비의 초음속 가지만 쓴다).
    if dual_value(ratio) >= ejector_critical_ratio(stream)
        return zero(ratio) + ejector.nozzle_area_ratio
    end
    bracket = ejector_power(ratio, 2 / gamma) - ejector_power(ratio, (gamma + 1) / gamma)
    throat_term = ejector_power((gamma + 1) / 2, 1 / (gamma - 1)) * sqrt((gamma + 1) / (gamma - 1))
    return ejector.expansion_loss / (throat_term * sqrt(bracket))
end

"""
    ejector_flows(ejector, p_A, T_A, p_S, T_S, p_m)

(ṁ_A, ṁ_S, 디퓨저 출구 정체압 p_d [Pa])를 반환한다. 인수는 실수 또는 이중수다.
`ejector_stream_flows(ejector, stream_A, stream_S, …)`는 흐름마다 물성 (R, c_p)을 따로 받는다 (습공기 이젝터).
혼합 흐름의 R, c_p는 질량 가중 평균이다.
"""
@inline ejector_flows(ejector::EjectorG, pressure_a, temperature_a, pressure_s, temperature_s, mixing_pressure) =
    ejector_stream_flows(ejector, ejector_stream(ejector.gas), ejector_stream(ejector.gas), pressure_a,
        temperature_a, pressure_s, temperature_s, mixing_pressure)

@inline function ejector_stream_flows(ejector::EjectorG, stream_a, stream_s, pressure_a, temperature_a, pressure_s,
        temperature_s, mixing_pressure)
    throat = ejector.throat_area_m2
    primary_flow = ejector_nozzle_flow(stream_a, throat, ejector.primary_loss, pressure_a, temperature_a,
        mixing_pressure)
    # 2차 목 면적: (AR_m − max(S_pe/S_pt, AR_n)) S_pt, 아래 한계 AR_min S_pt.
    primary_ratio = mixing_pressure / pressure_a
    expansion_ratio = ejector_expansion_area_ratio(ejector, stream_a, primary_ratio)
    if dual_value(expansion_ratio) < ejector.nozzle_area_ratio
        expansion_ratio = zero(expansion_ratio) + ejector.nozzle_area_ratio
    end
    secondary_area = (ejector.mixing_area_ratio - expansion_ratio) * throat
    smallest_area = ejector.minimum_secondary_area_ratio * throat
    if dual_value(secondary_area) < smallest_area
        secondary_area = zero(secondary_area) + smallest_area
    end
    secondary_flow = ejector_nozzle_flow(stream_s, secondary_area, ejector.secondary_loss, pressure_s, temperature_s,
        mixing_pressure)
    # 혼합 속도와 온도.
    primary_velocity = ejector_jet_velocity(stream_a, temperature_a, primary_ratio)
    secondary_ratio = mixing_pressure / pressure_s
    secondary_critical = ejector_critical_ratio(stream_s)
    if dual_value(secondary_ratio) < secondary_critical
        secondary_ratio = zero(secondary_ratio) + secondary_critical
    end
    secondary_velocity = ejector_jet_velocity(stream_s, temperature_s, secondary_ratio)
    # 2차 역류 (ṁ_S < 0)는 혼합에 들어가지 않는다 (PC 탐침: 강한 역류에서 v_m ≈ ψ_m v_pe).
    entrained_flow = dual_value(secondary_flow) > 0 ? secondary_flow : zero(secondary_flow)
    mixed_flow = primary_flow + entrained_flow
    if dual_value(mixed_flow) <= 0
        # 혼합 흐름이 없다 (p_m ≥ p_A이고 2차 역류): 디퓨저 정체압은 p_m이다.
        return primary_flow, secondary_flow, mixing_pressure + zero(mixed_flow)
    end
    mixed_velocity = ejector.mixing_loss * (primary_flow * primary_velocity + entrained_flow * secondary_velocity) /
                     mixed_flow
    stagnation_temperature = (primary_flow * temperature_a + entrained_flow * temperature_s) / mixed_flow
    mixed_heat = (primary_flow * stream_a.specific_heat + entrained_flow * stream_s.specific_heat) / mixed_flow
    mixed_gas_constant = (primary_flow * stream_a.gas_constant + entrained_flow * stream_s.gas_constant) / mixed_flow
    gamma = mixed_heat / (mixed_heat - mixed_gas_constant)
    mixed_temperature = stagnation_temperature - mixed_velocity^2 / (2 * mixed_heat)
    mach_squared = mixed_velocity^2 / (gamma * mixed_gas_constant * mixed_temperature)
    exponent = gamma / (gamma - 1)
    if dual_value(mach_squared) <= 1
        diffuser_pressure = mixing_pressure * ejector_power(1 + (gamma - 1) / 2 * mach_squared, exponent)
    else
        # 수직 충격파 뒤 정체압.
        diffuser_pressure = mixing_pressure * ejector_power((gamma + 1) / 2 * mach_squared, exponent) *
                            ejector_power(2 * gamma / (gamma + 1) * (mach_squared - 1) + 1, -1 / (gamma - 1))
    end
    return primary_flow, secondary_flow, diffuser_pressure
end

"""
    ejector_mixing_pressure(ejector, p_A, T_A, p_S, T_S, p_B)

혼합 압력 p_m [Pa]을 블록 안에서 푼다. p_m* = min(p_A, p_S) B_c에서 p_d(p_m*) ≥ p_B이면 임계 모드 p_m = p_m*이다.
아니면 (p_m*, p_B]에서 p_d(p_m) = p_B를 이분법과 할선법으로 푼다 (p_d ≥ p_m이고 p_d는 p_m에 단조 증가).
인수가 이중수이면 음함수 미분 ∂p_m/∂q = −(∂p_d/∂q)/(∂p_d/∂p_m)을 이중수로 돌려준다 (∂p_d/∂p_m은 중앙 차분).
p_m을 Newton 미지수의 식으로 직접 풀면 혼합 속도가 2차 유량 0 근처에서 가파르게 바뀌어 Newton이 두 값 사이를 돈다.
"""
ejector_mixing_pressure(ejector::EjectorG, pressure_a, temperature_a, pressure_s, temperature_s, pressure_b) =
    ejector_mixing_pressure(ejector, ejector_stream(ejector.gas), ejector_stream(ejector.gas), pressure_a,
        temperature_a, pressure_s, temperature_s, pressure_b)

function ejector_mixing_pressure(ejector::EjectorG, stream_a, stream_s, pressure_a, temperature_a, pressure_s,
        temperature_s, pressure_b)
    values = dual_value.((pressure_a, temperature_a, pressure_s, temperature_s, pressure_b))
    stream_a_values = map(dual_value, stream_a)
    stream_s_values = map(dual_value, stream_s)
    outlet = values[5]
    diffuser(mixing) = ejector_stream_flows(ejector, stream_a_values, stream_s_values, values[1], values[2],
        values[3], values[4], mixing)[3] - outlet
    lower_is_primary = values[1] < values[3]
    lower_inlet = lower_is_primary ? pressure_a : pressure_s
    lower_critical = lower_is_primary ? ejector_critical_ratio(stream_a) : ejector_critical_ratio(stream_s)
    lower = dual_value(lower_inlet) * dual_value(lower_critical)
    if diffuser(lower) >= 0
        return lower_inlet * lower_critical
    end
    low = lower
    high = max(outlet, lower)
    for _ in 1:200
        middle = (low + high) / 2
        if diffuser(middle) < 0
            low = middle
        else
            high = middle
        end
        if high - low <= 1e-13 * high
            break
        end
    end
    root = (low + high) / 2
    arguments = (pressure_a, temperature_a, pressure_s, temperature_s, pressure_b, stream_a..., stream_s...)
    if all(value -> value isa Float64, arguments)
        return root
    end
    step = 1e-7 * root
    slope = (diffuser(root + step) - diffuser(root - step)) / (2 * step)
    residual = ejector_stream_flows(ejector, stream_a, stream_s, pressure_a, temperature_a, pressure_s,
        temperature_s, root)[3] - pressure_b
    return root - residual / slope
end

@inline function evaluate!(residual, jacobian, component::EjectorG, view, point, mode)
    gas = component.gas
    columns = gas_local_columns(view, Val(6), Val(10))
    variables = seed_duals(gas_local_values(point, view, Val(6), Val(10)))
    pressure_a = variables[1]
    temperature_a = variables[2]
    pressure_b = variables[3]
    temperature_b = variables[4]
    pressure_s = variables[5]
    temperature_s = variables[6]
    primary_flow = variables[7]
    secondary_flow = variables[8]
    mixing_pressure = variables[9]
    inner_total_enthalpy = variables[13]
    # 포트 보존식: A, S로 들어오고 B로 나간다.
    outlet_flow = -(primary_flow + secondary_flow)
    add_dual_port_flow!(residual, jacobian, view, 1, columns, primary_flow)
    add_dual_port_flow!(residual, jacobian, view, 3, columns, outlet_flow)
    add_dual_port_flow!(residual, jacobian, view, 5, columns, secondary_flow)
    add_dual_port_flow!(residual, jacobian, view, 2, columns, variables[10])
    add_dual_port_flow!(residual, jacobian, view, 4, columns, variables[11])
    add_dual_port_flow!(residual, jacobian, view, 6, columns, variables[12])
    # 유량 식 (ρ_atm a S_pt로 나눈 꼴)과 모드 식.
    flow_scale = component.throat_area_m2 * sqrt(gas.atmospheric_pressure_Pa *
        gas_density(gas, gas.atmospheric_temperature_K, gas.atmospheric_pressure_Pa))
    model_primary, model_secondary, _ = ejector_flows(component, pressure_a, temperature_a, pressure_s,
        temperature_s, mixing_pressure)
    solved_mixing = ejector_mixing_pressure(component, pressure_a, temperature_a, pressure_s, temperature_s,
        pressure_b)
    mode_equation = (mixing_pressure - solved_mixing) / gas.atmospheric_pressure_Pa
    primary_equation = (primary_flow - model_primary) / flow_scale
    secondary_equation = (secondary_flow - model_secondary) / flow_scale
    # 에너지와 세 포트 대류.
    balance_equation = variables[10] + variables[11] + variables[12]
    energy_a, outlet_a = gas_port_convection(gas, component.area_a_m2, pressure_a, temperature_a, primary_flow,
        variables[10], variables[14], inner_total_enthalpy)
    energy_b, outlet_b = gas_port_convection(gas, component.area_b_m2, pressure_b, temperature_b, outlet_flow,
        variables[11], variables[15], inner_total_enthalpy)
    energy_s, outlet_s = gas_port_convection(gas, component.area_s_m2, pressure_s, temperature_s, secondary_flow,
        variables[12], variables[16], inner_total_enthalpy)
    stamp_dual_rows!(residual, jacobian, view.internals, columns,
        (primary_equation, secondary_equation, mode_equation, energy_a, energy_b, energy_s, balance_equation,
            outlet_a, outlet_b, outlet_s))
    return nothing
end
