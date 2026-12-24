# 습공기 관: 벽 마찰 (층류·난류 이음), 포트 막힘, 압축성, 응결, 벽 응결, 벽과의 대류·전도 열전달, 습기 원천.

"""
    PipeMA(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        wall_condensation=false, saturation_humidity=1, condensation_time_constant_s=1e-3,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, humidity_spec=:relative_humidity,
        initial_humidity=0.5, moisture_trace_gas_source=:none, …)

길이 L, 단면적 S, 수력 직경 D_h인 습공기 관이다 (Simscape Pipe (MA)와 같은 해, 미량 기체와 물방울 없음).
포트 순서는 (A 셋, B 셋, 열 포트 H)이고, 습기 원천이 `:controlled`이면 S 포트 (`s`, `s#W`)가 뒤에 온다.
상태는 관 안 습공기의 p_I, T_I, x_w,I다. V = S L, R_I = R(x_w,I), ρ_I = p_I/(R_I T_I), h_I = h(T_I, x_w,I)다.
포트 X (A, B)마다 들어가는 ṁ_X, Φ_X, ṁ_w,X, 막힘을 포함한 포트 압력 p_X, 막힘 압력 p_X,ch, 단열 온도 T_XI가 있다.
- 단열: h(T_XI, x_w,I) + (R_I T_XI/p_X)²(ṁ_X/S)²/2 = ht_I, ht_I = h_I + (R_I T_I/p_I)²(ṁ_X/S)²/2,
- 운동량: p_X − p_I = δv⁺ ṁ_X/S + Δp_f(ṁ_X), δv = (T_I/p_I − T_XI/p_X) R_I ṁ_X/S, δv⁺ = max(δv, 0),
- 막힘: p_X,ch − p_I = δv⁺ min(ṁ_X, 0)/S + Δp_f(ṁ_ch), ṁ_ch = −√(γ p_X,ch²/(R_I T_XI)) S, γ = c_p/(c_p − R_I),
  c_p = c_p(T_XI, x_w,I),
- 이음: p_X − p_I = blend(Δp_un, Δp_ch, 0.99 |Δp_ch|, |Δp_ch|, −Δp_un), Δp_un = p_node − p_I, Δp_ch = p_X,ch − p_I,
- 포트 대류: `moist_air_port_convection` (ht_I, x_w,I = clamp(x_w,I, 0, 1), 길이 척도 min(L, 3√(4S/π))).
Δp_f는 `gas_pipe_friction` (유효 길이 (L + L_add)/2, 물성 ρ_I, μ_I)다. μ, k, Pr은 몰분율 혼합이다.
열: Q_H = Q_sensible + Q_cond (`moist_air_pipe_heat`). 벽 응결이 있으면 벽에서 ṁ_w,conv가 응결한다.
응결 ṁ_cond (`moist_air_condensation_rate`, V = S L)와 원천 (ṁ_w,S, Φ_S)을 더한 합
ṁ_tot = ṁ_A + ṁ_B + ṁ_w,S − ṁ_cond − ṁ_w,conv, ṁ_w,tot = ṁ_w,A + ṁ_w,B + ṁ_w,S − ṁ_cond − ṁ_w,conv,
Φ_tot = Φ_A + Φ_B + Q_H + Φ_S − ṁ_cond h_d(T_I) − ṁ_w,conv h_d(T_H)로 `moist_air_volume_rates`를 푼다.
출력: W = ṁ_cond + ṁ_w,conv, F 9개 (`moist_air_volume_outputs`).
내부 미지수: 포트마다 [ṁ_X, Φ_X, ṁ_w,X, p_X, p_X,ch, T_XI], 다음에 Q_H, `:controlled`이면 [Φ_S, ṁ_w,S].
습기 원천 키워드는 `ConstantVolumeChamberMA`와 같다.
검사: L, S, D_h, ε, Re_lam, f_s, Nu_lam, RH_ws, τ_cond > 0, L_add ≥ 0, Re_tur > Re_lam, 시작 압력과 온도 > 0,
망에서 p0 ≥ p_min.
"""
struct PipeMA <: Component
    length_m::Float64
    area_m2::Float64
    hydraulic_diameter_m::Float64
    added_length_m::Float64
    roughness_term::Float64
    laminar_reynolds::Float64
    turbulent_reynolds::Float64
    shape_factor::Float64
    laminar_nusselt::Float64
    wall_condensation::Bool
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    humidity_spec::Symbol
    initial_humidity::Float64
    moisture_source::ChamberMoistureSource
    air::MoistAirProperties
end

function PipeMA(; length_m=5, area_m2=0.01, hydraulic_diameter_m=0.1, added_length_m=0.1, roughness_m=15e-6,
        laminar_reynolds=2000, turbulent_reynolds=4000, shape_factor=64, laminar_nusselt=3.66,
        wall_condensation=false, saturation_humidity=1, condensation_time_constant_s=1e-3,
        initial_pressure_Pa=101325, initial_temperature_K=293.15, humidity_spec=:relative_humidity,
        initial_humidity=0.5, moisture_trace_gas_source=:none, moisture_source_spec=:water_vapor,
        vapor_from_liquid=false, moisture_mass_flow_kg_s=0, moisture_temperature_spec=:atmospheric,
        moisture_temperature_K=293.15, trace_gas_mass_flow_kg_s=0, trace_gas_temperature_spec=:atmospheric,
        trace_gas_temperature_K=293.15)
    length_m = positive_liquid_parameter(length_m, :length_m)
    area_m2 = positive_liquid_parameter(area_m2, :area_m2)
    hydraulic_diameter_m = positive_liquid_parameter(hydraulic_diameter_m, :hydraulic_diameter_m)
    added_length_m = liquid_parameter(added_length_m, :added_length_m)
    if added_length_m < 0
        throw(ArgumentError("added_length_m must be nonnegative"))
    end
    roughness_m = positive_liquid_parameter(roughness_m, :roughness_m)
    laminar_reynolds = positive_liquid_parameter(laminar_reynolds, :laminar_reynolds)
    turbulent_reynolds = liquid_parameter(turbulent_reynolds, :turbulent_reynolds)
    if turbulent_reynolds <= laminar_reynolds
        throw(ArgumentError("turbulent_reynolds must be greater than laminar_reynolds"))
    end
    shape_factor = positive_liquid_parameter(shape_factor, :shape_factor)
    laminar_nusselt = positive_liquid_parameter(laminar_nusselt, :laminar_nusselt)
    wall_condensation = liquid_flag(wall_condensation, :wall_condensation)
    saturation_humidity = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    condensation_time_constant_s =
        positive_liquid_parameter(condensation_time_constant_s, :condensation_time_constant_s)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    humidity_spec = liquid_choice(humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    initial_humidity = moist_air_humidity_value(initial_humidity, humidity_spec)
    moisture_source = ChamberMoistureSource(; mode=moisture_trace_gas_source, moisture_source_spec, vapor_from_liquid,
        moisture_mass_flow_kg_s, moisture_temperature_spec, moisture_temperature_K, trace_gas_mass_flow_kg_s,
        trace_gas_temperature_spec, trace_gas_temperature_K)
    # Haaland 식의 거칠기 항 (ε/(3.7 D_h))^1.11.
    roughness_term = (roughness_m / hydraulic_diameter_m / 3.7)^1.11
    return PipeMA(length_m, area_m2, hydraulic_diameter_m, added_length_m, roughness_term, laminar_reynolds,
        turbulent_reynolds, shape_factor, laminar_nusselt, wall_condensation, saturation_humidity,
        condensation_time_constant_s, initial_pressure_Pa, initial_temperature_K, humidity_spec, initial_humidity,
        moisture_source, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::PipeMA, port_parameters)
    air = port_parameters[1]
    if component.initial_pressure_Pa < air.minimum_pressure_Pa
        throw(ArgumentError("PipeMA initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return PipeMA(component.length_m, component.area_m2, component.hydraulic_diameter_m, component.added_length_m,
        component.roughness_term, component.laminar_reynolds, component.turbulent_reynolds, component.shape_factor,
        component.laminar_nusselt, component.wall_condensation, component.saturation_humidity,
        component.condensation_time_constant_s, component.initial_pressure_Pa, component.initial_temperature_K,
        component.humidity_spec, component.initial_humidity, component.moisture_source, air)
end

# `:controlled` 습기 원천이면 열 포트 뒤에 S 포트가 있다.
pipe_ma_has_source_port(component::PipeMA) = component.moisture_source.mode === :controlled

function port_domains(component::PipeMA)
    if pipe_ma_has_source_port(component)
        return (MOIST_AIR_TWO_PORTS..., Thermal, MOIST_AIR_SOURCE_PORT...)
    end
    return (MOIST_AIR_TWO_PORTS..., Thermal)
end

function port_node_suffixes(component::PipeMA)
    if pipe_ma_has_source_port(component)
        return (MOIST_AIR_TWO_PORT_SUFFIXES..., "", MOIST_AIR_SOURCE_PORT_SUFFIXES...)
    end
    return (MOIST_AIR_TWO_PORT_SUFFIXES..., "")
end

component_states(::PipeMA) = 3
component_internals(component::PipeMA) = pipe_ma_has_source_port(component) ? 15 : 13
component_outputs(::PipeMA) = 10
has_state_dependent_coefficients(::PipeMA) = true
is_linear(::PipeMA) = false

function initial_states(component::PipeMA)
    humidity = moist_air_specific_humidity(component.air, component.initial_pressure_Pa,
        component.initial_temperature_K, component.humidity_spec, component.initial_humidity;
        saturation_humidity=component.saturation_humidity)
    return [component.initial_pressure_Pa, component.initial_temperature_K, humidity]
end

function initial_internals(component::PipeMA)
    pressure_Pa = component.initial_pressure_Pa
    temperature_K = component.initial_temperature_K
    values = Float64[]
    for k in 1:2
        # [ṁ, Φ, ṁ_w, p_X, p_X,ch, T_XI]. 막힘 압력은 관 압력의 절반에서 시작한다.
        append!(values, (0.0, 0.0, 0.0, pressure_Pa, pressure_Pa / 2, temperature_K))
    end
    append!(values, zeros(component_internals(component) - 12))
    return values
end

# 포트 k (1 = A, 2 = B)의 내부 미지수 열 6개 중 offset 번째.
pipe_ma_column(view, k, offset) = view.internals[6 * (k - 1) + offset]

# 열 포트의 내부 미지수 Q_H 열.
pipe_ma_heat_column(view) = view.internals[13]

# 관 안 체적 V = S L [m³].
pipe_ma_volume(component::PipeMA) = component.area_m2 * component.length_m

function limit_newton_step!(component::PipeMA, view, p, step)
    clip_moist_air_port_steps!(step, view, 2)
    for k in 1:2
        clip_newton_step!(step, pipe_ma_column(view, k, 6), TL_NEWTON_TEMPERATURE_STEP_K)
    end
    return nothing
end

"""
    newton_step_scale(component::PipeMA, view, p, step)

Newton 갱신 z ← z − s Δz의 걸음 비율 s다 (`PipeG`와 같은 규칙). 포트 유량은
|ṁ − s Δṁ| ≤ max(2 ρ_I a_I S, 2|ṁ|)로, 포트 압력 p_X와 막힘 압력 p_X,ch는 한 걸음에 80 %까지만 줄인다.
a_I = √(γ R_I T_I)는 관 안 상태의 음속이다. 걸음 방향과 해는 바뀌지 않는다.
"""
@inline function newton_step_scale(component::PipeMA, view, p, step)
    port_columns = ntuple(k -> (pipe_ma_column(view, k, 1), pipe_ma_column(view, k, 4), pipe_ma_column(view, k, 5)),
        Val(2))
    return pipe_ma_step_scale(component, component.air, view, p, step, clamp(state(p, view, 3), 0.0, 1.0), port_columns)
end

# 걸음 비율의 계산. x는 관 안의 조성, port_columns는 포트마다 (ṁ, p_X, p_X,ch)의 열이다.
@inline function pipe_ma_step_scale(component, air, view, p, step, x, port_columns)
    scale = 1.0
    # 명시 풀이기의 시험 상태는 물성 범위 밖일 수 있다. 걸음 한도의 음속만 범위 안 값으로 계산한다 (해는 바뀌지 않는다).
    pressure_Pa = max(state(p, view, 1), air.minimum_pressure_Pa)
    temperature_K = clamp(state(p, view, 2), air.minimum_temperature_K, air.maximum_temperature_K)
    gas_constant = moist_air_gas_constant(air, x)
    specific_heat = moist_air_specific_heat(air, temperature_K, x)
    heat_ratio = specific_heat / (specific_heat - gas_constant)
    choked_flow = pressure_Pa / (gas_constant * temperature_K) * sqrt(heat_ratio * gas_constant * temperature_K) *
        component.area_m2
    for (column, pressure_column, choked_column) in port_columns
        mass_flow = p.z[column]
        flow_step = step[column]
        flow_limit = max(2 * choked_flow, 2 * abs(mass_flow))
        next_flow = mass_flow - flow_step
        if abs(next_flow) > flow_limit
            target = next_flow > 0 ? flow_limit : -flow_limit
            scale = min(scale, (mass_flow - target) / flow_step)
        end
        for row in (pressure_column, choked_column)
            port_pressure = p.z[row]
            pressure_step = step[row]
            if port_pressure > 0 && pressure_step > 0.8 * port_pressure
                scale = min(scale, 0.8 * port_pressure / pressure_step)
            end
        end
    end
    return scale
end

"""
    moist_air_pipe_convection(pipe, mass_flow, inlet_temperature, wall_temperature, specific_heat, viscosity,
        conductivity, prandtl) -> (Q_conv [W], NTU)

Simscape `pipe_convection`과 같은 벽 대류다 (ṁ ≥ 0, 들어오는 온도 T_in). Re = ṁ D_h/(S μ),
f = 1/(−1.8 log₁₀(6.9/max(Re, 1000) + (ε/(3.7 D_h))^1.11))², Gnielinski
Nu_tur = f/8 (max(Re, 1000) − 1000) Pr/(1 + 12.7 √(f/8)(Pr^(2/3) − 1)) (분모 ≥ 1e-6),
Nu = blend(Nu_lam, Nu_tur, Re_lam, Re_tur, Re), h_c = Nu k/D_h, S_H = 4 S L/D_h,
NTU = h_c S_H/(ṁ c_p) (30 이하, 넘거나 ṁ = 0이면 30), Q_conv = ṁ c_p (T_H − T_in)(1 − e^(−NTU))다.
인수는 실수 또는 이중수다.
"""
@inline function moist_air_pipe_convection(pipe, mass_flow, inlet_temperature, wall_temperature, specific_heat,
        viscosity, conductivity, prandtl)
    diameter_m = pipe.hydraulic_diameter_m
    surface_area_m2 = 4 * pipe.area_m2 * pipe.length_m / diameter_m
    maximum_ntu = 30.0
    reynolds = mass_flow * diameter_m / (pipe.area_m2 * viscosity)
    limited_reynolds = reynolds
    if reynolds <= 1000
        limited_reynolds = zero(reynolds) + 1000
    end
    # Haaland 마찰 계수 (log₁₀ = ln/ln 10).
    logarithm = log(6.9 / limited_reynolds + pipe.roughness_term) / log(10)
    friction_factor = 1 / (1.8 * logarithm)^2
    # Gnielinski 난류 Nusselt 수.
    denominator = 1 + 12.7 * sqrt(friction_factor / 8) * (prandtl^(2 / 3) - 1)
    if denominator < 1e-6
        denominator = zero(denominator) + 1e-6
    end
    turbulent_nusselt = friction_factor / 8 * (limited_reynolds - 1000) * prandtl / denominator
    nusselt = smooth_blend(pipe.laminar_nusselt, turbulent_nusselt, pipe.laminar_reynolds, pipe.turbulent_reynolds,
        reynolds)
    heat_transfer_coefficient = nusselt * conductivity / diameter_m
    # 전달 단위 수: h_c S_H ≤ 30 ṁ c_p이면 h_c S_H/(ṁ c_p), 아니면 30.
    conductance = heat_transfer_coefficient * surface_area_m2
    capacity_rate = mass_flow * specific_heat
    ntu = zero(conductance) + maximum_ntu
    if conductance <= capacity_rate * maximum_ntu
        ntu = conductance / capacity_rate
    end
    heat_W = capacity_rate * (wall_temperature - inlet_temperature) * (1 - exp(-ntu))
    return heat_W, ntu
end

# 습공기 수송 물성 (μ, k, Pr)의 몰분율 혼합과 c_p. T, x_w는 실수 또는 이중수다.
@inline function moist_air_pipe_properties(air, T, x_w)
    specific_heat = moist_air_specific_heat(air, T, x_w)
    viscosity = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, T, x_w)
    conductivity = moist_air_transport_mixture(air, air.air_conductivity_W_mK, air.vapor_conductivity_W_mK, T, x_w)
    prandtl = moist_air_transport_mixture(air, air.air_prandtl, air.vapor_prandtl, T, x_w)
    return specific_heat, viscosity, conductivity, prandtl
end

# 습공기 점성 μ [Pa·s] (몰분율 혼합).
moist_air_viscosity(air::MoistAirProperties, T, x_w) =
    moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, T, x_w)

# 벽 응결 계산의 습도비 HR = (1 − x_ag)/x_ag와 비엔탈피 h̄ = h_a + HR (h_w + h_w_vap,ref) [J/kg 건공기].
@inline function moist_air_humidity_ratio(x_w)
    dry_fraction = dry_air_mass_fraction(x_w)
    return (1 - dry_fraction) / dry_fraction
end

# x_in은 들어오는 습공기의 조성이다. 비습도만 있으면 쓰지 않고, 혼합 조성이면 미량 기체와 물방울을 더한다.
@inline function moist_air_dry_basis_enthalpy(air::MoistAirProperties, T, humidity_ratio, x_in)
    return dry_air_enthalpy(air, T) +
        humidity_ratio * (water_vapor_enthalpy(air, T) + air.phase_change_reference_enthalpy_J_kg)
end

# 벽 온도 T_H에서 포화된 습공기의 습도비다. x_in은 들어오는 습공기의 조성이다 (미량 기체의 비를 벽까지 유지한다).
moist_air_wall_saturation_ratio(air::MoistAirProperties, p, T_H, saturation_humidity, x_in) =
    moist_air_humidity_ratio(chamber_saturation_humidity(air, p, T_H, saturation_humidity))

"""
    moist_air_pipe_heat(pipe, air, p_I, T_I, x_I, flow_a, flow_b, T_A, x_A, T_B, x_B, T_H)
        -> (Q_H [W], ṁ_w,conv [kg/s], Φ_d,conv [W])

관 벽 (온도 T_H)에서 습공기로 들어가는 열 Q_H = Q_sensible + Q_cond와 벽 응결을 계산한다 (Simscape Pipe (MA)).
ṁ_avg = (ṁ_A − ṁ_B)/2. 정방향은 ṁ_avg⁺ = max(ṁ_avg, 0)와 A 절점 (T_A, x_A), 역방향은 −min(ṁ_avg, 0)와 B 절점이다.
물성은 들어오는 쪽과 관 안 값의 평균이다 (c_p = (c_p,in + c_p,I)/2, μ, k, Pr도 같음).
Q_conv = Q_AB + Q_BA (`moist_air_pipe_convection`), Q_cond = k_I S_H/D_h (T_H − T_I).
- 벽 응결 없음: Q_sensible = Q_conv, ṁ_w,conv = 0.
- 벽 응결: 들어오는 쪽 X마다 HR_in = HR(x_X), 벽 포화 x_ws,wall (p_I, T_H), HR_wall = min(HR_in, HR(x_ws,wall)),
  ṁ_ag⁺ = max(x_ag,X ṁ_X, 0), ε = 1 − e^(−NTU_X)일 때
  Q_comb = Σ ṁ_ag⁺ (h̄(T_H, HR_wall) − h̄(T_X, HR_in)) ε, ṁ_w,conv = Σ ṁ_ag⁺ (HR_in − HR_wall) ε,
  Q_sensible = Q_comb + ṁ_w,conv (h_d(T_H) + h_w_vap,ref), Φ_d,conv = ṁ_w,conv h_d(T_H).
인수는 실수 또는 이중수다. 조성 x는 비습도 또는 혼합 조성 (`moist_air_mixture`)이다.
"""
function moist_air_pipe_heat(pipe, air, p_I, T_I, x_I, flow_a, flow_b, T_A, x_A, T_B, x_B, T_H)
    cp_I, mu_I, k_I, Pr_I = moist_air_pipe_properties(air, T_I, x_I)
    cp_A, mu_A, k_A, Pr_A = moist_air_pipe_properties(air, T_A, x_A)
    cp_B, mu_B, k_B, Pr_B = moist_air_pipe_properties(air, T_B, x_B)

    average_flow = (flow_a - flow_b) / 2
    forward_flow = zero(average_flow)
    backward_flow = zero(average_flow)
    if average_flow >= 0
        forward_flow = average_flow
    else
        backward_flow = -average_flow
    end
    heat_forward, ntu_forward = moist_air_pipe_convection(pipe, forward_flow, T_A, T_H, (cp_A + cp_I) / 2,
        (mu_A + mu_I) / 2, (k_A + k_I) / 2, (Pr_A + Pr_I) / 2)
    heat_backward, ntu_backward = moist_air_pipe_convection(pipe, backward_flow, T_B, T_H, (cp_B + cp_I) / 2,
        (mu_B + mu_I) / 2, (k_B + k_I) / 2, (Pr_B + Pr_I) / 2)
    surface_area_m2 = 4 * pipe.area_m2 * pipe.length_m / pipe.hydraulic_diameter_m
    conduction = k_I * surface_area_m2 / pipe.hydraulic_diameter_m * (T_H - T_I)

    if !pipe.wall_condensation
        zero_flow = zero(heat_forward + conduction)
        return heat_forward + heat_backward + conduction, zero_flow, zero_flow
    end

    combined_heat = zero(heat_forward)
    wall_condensation = zero(heat_forward)
    for (port_flow, inlet_temperature, inlet_humidity, ntu) in
            ((flow_a, T_A, x_A, ntu_forward), (flow_b, T_B, x_B, ntu_backward))
        inlet_ratio = moist_air_humidity_ratio(inlet_humidity)
        # 벽의 포화 습도비 (관 압력, 벽 온도).
        wall_saturation_ratio = moist_air_wall_saturation_ratio(air, p_I, T_H, pipe.saturation_humidity,
            inlet_humidity)
        wall_ratio = inlet_ratio
        if wall_saturation_ratio < inlet_ratio
            wall_ratio = wall_saturation_ratio + zero(inlet_ratio)
        end
        dry_flow = dry_air_mass_fraction(inlet_humidity) * port_flow
        if dry_flow < 0
            dry_flow = zero(dry_flow)
        end
        effectiveness = 1 - exp(-ntu)
        enthalpy_change = moist_air_dry_basis_enthalpy(air, T_H, wall_ratio, inlet_humidity) -
            moist_air_dry_basis_enthalpy(air, inlet_temperature, inlet_ratio, inlet_humidity)
        combined_heat += dry_flow * enthalpy_change * effectiveness
        wall_condensation += dry_flow * (inlet_ratio - wall_ratio) * effectiveness
    end
    wall_condensed_enthalpy = condensed_water_enthalpy(air, T_H)
    sensible_heat = combined_heat +
        wall_condensation * (wall_condensed_enthalpy + air.phase_change_reference_enthalpy_J_kg)
    return sensible_heat + conduction, wall_condensation, wall_condensation * wall_condensed_enthalpy
end

"""
    pipe_ma_port_equations(component, air, p_I, T_I, x_I, node_pressure, mass_flow, p_X, p_X_ch, T_XI)
        -> (운동량, 이음, 막힘, 단열 식의 잔차, ht_I)

포트 X의 식 넷과 관 쪽 전엔탈피 ht_I다 (식은 `PipeMA`). 관 안 상태 (p_I, T_I, x_I)는 실수이고 나머지는 이중수다.
x_I는 비습도 또는 혼합 조성이다.
"""
@inline function pipe_ma_port_equations(component, air, pressure_Pa, temperature_K, humidity, node_pressure,
        mass_flow::LocalDual{N}, port_pressure, choked_pressure, adiabatic_temperature) where {N}
    area_m2 = component.area_m2
    gas_constant = moist_air_gas_constant(air, humidity)
    density_I = convert(LocalDual{N}, pressure_Pa / (gas_constant * temperature_K))
    viscosity_Pa_s = moist_air_viscosity(air, temperature_K, humidity)
    half_length_m = (component.length_m + component.added_length_m) / 2

    # 막힘 유량 ṁ_ch = −√(γ p_X,ch²/(R_I T_XI)) S, γ = c_p/(c_p − R_I).
    specific_heat_X = moist_air_specific_heat(air, adiabatic_temperature, humidity)
    heat_ratio = specific_heat_X / (specific_heat_X - gas_constant)
    choked_square = heat_ratio * choked_pressure^2 / (gas_constant * adiabatic_temperature)
    if choked_square < 0
        choked_square = zero(choked_square)
    end
    choked_flow = -sqrt(choked_square) * area_m2

    # 속도 변화 δv = (T_I/p_I − T_XI/p_X) R_I ṁ/S와 그 양의 부분, ṁ의 음의 부분.
    velocity_change = (temperature_K / pressure_Pa - adiabatic_temperature / port_pressure) * gas_constant *
        mass_flow / area_m2
    if velocity_change < 0
        velocity_change = zero(velocity_change)
    end
    negative_flow = mass_flow
    if negative_flow > 0
        negative_flow = zero(negative_flow)
    end
    friction_loss = gas_pipe_friction(component, mass_flow, density_I, viscosity_Pa_s, half_length_m)
    choked_loss = gas_pipe_friction(component, choked_flow, density_I, viscosity_Pa_s, half_length_m)

    # 운동량: p_X − p_I − (δv⁺ ṁ/S + Δp_f(ṁ)) = 0.
    port_drop = port_pressure - pressure_Pa
    momentum_equation = port_drop - (velocity_change * mass_flow / area_m2 + friction_loss)
    # 이음: p_X − p_I = blend(Δp_un, Δp_ch, 0.99 |Δp_ch|, |Δp_ch|, −Δp_un).
    unchoked_drop = node_pressure - pressure_Pa
    choked_drop = choked_pressure - pressure_Pa
    choked_size = abs(choked_drop)
    blended_drop = smooth_blend(unchoked_drop, choked_drop, (1 - GAS_PIPE_CHOKED_TOLERANCE) * choked_size,
        choked_size, -unchoked_drop)
    blend_equation = port_drop - blended_drop
    # 막힘: p_X,ch − p_I − (δv⁺ min(ṁ, 0)/S + Δp_f(ṁ_ch)) = 0.
    choked_equation = choked_drop - (velocity_change * negative_flow / area_m2 + choked_loss)
    # 관 쪽 전엔탈피 ht_I = h_I + (R_I T_I/p_I)²(ṁ/S)²/2.
    inner_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_Pa, temperature_K, humidity, mass_flow,
        area_m2)
    # 단열 (대기 c_p로 나눈 K 단위): h(T_XI, x_I) + (R_I T_XI/p_X)²(ṁ/S)²/2 − ht_I = 0.
    port_specific_volume = gas_constant * adiabatic_temperature / port_pressure
    adiabatic_equation = (moist_air_enthalpy(air, adiabatic_temperature, humidity) +
        port_specific_volume^2 * (mass_flow / area_m2)^2 / 2 - inner_total_enthalpy) / moist_air_enthalpy_scale(air)
    return momentum_equation, blend_equation, choked_equation, adiabatic_equation, inner_total_enthalpy
end

# 포트 대류의 길이 척도 min(L, 3√(4S/π)) [m].
pipe_ma_length_scale(component) = min(component.length_m, 3 * sqrt(4 * component.area_m2 / π))

# 포트 X 하나의 식 6개 (운동량, 대류 에너지, 대류 수증기, 이음, 막힘, 단열)를 이중수로 조립한다.
@inline function evaluate_pipe_ma_port!(residual, jacobian, component::PipeMA, view, point, k)
    air = component.air
    humidity = state(point, view, 3)
    pressure_port = 3k - 2
    energy_port = 3k - 1
    water_port = 3k
    rows = ntuple(j -> pipe_ma_column(view, k, j), Val(6))
    columns = (port_node(view, pressure_port), port_node(view, energy_port), port_node(view, water_port), rows...)
    values = (across(point, view, pressure_port), across(point, view, energy_port), across(point, view, water_port),
        point.z[rows[1]], point.z[rows[2]], point.z[rows[3]], point.z[rows[4]], point.z[rows[5]], point.z[rows[6]])
    node_pressure, node_temperature, node_humidity, mass_flow, energy_flow, vapor_flow, port_pressure,
        choked_pressure, adiabatic_temperature = seed_duals(values)

    # 노드 보존식: ṁ_X, Φ_X, ṁ_w,X가 관으로 들어간다.
    add_flow!(residual, view, pressure_port, mass_flow.value)
    add_flow!(residual, view, energy_port, energy_flow.value)
    add_flow!(residual, view, water_port, vapor_flow.value)
    add_jacobian!(jacobian, port_node(view, pressure_port), rows[1], 1.0)
    add_jacobian!(jacobian, port_node(view, energy_port), rows[2], 1.0)
    add_jacobian!(jacobian, port_node(view, water_port), rows[3], 1.0)

    momentum_equation, blend_equation, choked_equation, adiabatic_equation, inner_total_enthalpy =
        pipe_ma_port_equations(component, air, state(point, view, 1), state(point, view, 2), humidity, node_pressure,
            mass_flow, port_pressure, choked_pressure, adiabatic_temperature)
    # 포트 대류: x_w,I = clamp(x_w,I, 0, 1).
    energy_equation, vapor_equation = moist_air_port_convection(air, component.area_m2, node_pressure,
        node_temperature, node_humidity, mass_flow, energy_flow, vapor_flow, inner_total_enthalpy,
        moist_air_fraction(humidity); length_scale_m=pipe_ma_length_scale(component))
    stamp_dual_rows!(residual, jacobian, rows, columns,
        (momentum_equation, energy_equation, vapor_equation, blend_equation, choked_equation, adiabatic_equation))
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PipeMA, view, point, mode)
    for k in 1:2
        evaluate_pipe_ma_port!(residual, jacobian, component, view, point, k)
    end

    # 열 포트: Q_H − (Q_sensible + Q_cond) = 0, H에서 들어오는 열유량 Q_H.
    heat_port = 7
    heat_column = pipe_ma_heat_column(view)
    add_flow!(residual, view, heat_port, point.z[heat_column])
    add_jacobian!(jacobian, port_node(view, heat_port), heat_column, 1.0)
    columns = (pipe_ma_column(view, 1, 1), pipe_ma_column(view, 2, 1), port_node(view, 2), port_node(view, 3),
        port_node(view, 5), port_node(view, 6), port_node(view, heat_port), heat_column)
    values = (point.z[columns[1]], point.z[columns[2]], across(point, view, 2), across(point, view, 3),
        across(point, view, 5), across(point, view, 6), across(point, view, heat_port), point.z[heat_column])
    flow_a, flow_b, temperature_a, humidity_a, temperature_b, humidity_b, wall_temperature, heat_flow =
        seed_duals(values)
    wall_heat, _, _ = moist_air_pipe_heat(component, component.air, state(point, view, 1), state(point, view, 2),
        state(point, view, 3), flow_a, flow_b, temperature_a, humidity_a, temperature_b, humidity_b,
        wall_temperature)
    stamp_dual_rows!(residual, jacobian, (heat_column,), columns, (heat_flow - wall_heat,))
    if !pipe_ma_has_source_port(component)
        return nothing
    end
    # S 포트: T_S = T_I, x_w,S = x_w,I.
    stamp_moist_air_source_port!(residual, jacobian, view, point, heat_port + 1, view.internals[14],
        view.internals[15], state(point, view, 2), state(point, view, 3))
    return nothing
end

# 벽 응결 유량 ṁ_w,conv [kg/s]와 그 에너지 Φ_d,conv [W] (실수).
function pipe_ma_wall_condensation(component::PipeMA, view, point)
    _, wall_condensation, wall_condensed_energy = moist_air_pipe_heat(component, component.air,
        state(point, view, 1), state(point, view, 2), state(point, view, 3), point.z[pipe_ma_column(view, 1, 1)],
        point.z[pipe_ma_column(view, 2, 1)], across(point, view, 2), across(point, view, 3), across(point, view, 5),
        across(point, view, 6), across(point, view, 7))
    return wall_condensation, wall_condensed_energy
end

@inline function state_derivatives!(dx, component::PipeMA, view, point, mode)
    air = component.air
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    humidity = state(point, view, 3)
    volume_m3 = pipe_ma_volume(component)

    # 포트, 열 포트, 습기 원천의 합.
    source_vapor, source_energy = moist_air_source_inflow(component.moisture_source, air, temperature_K, point,
        view.internals[end - 1], view.internals[end])
    mass_inflow = point.z[pipe_ma_column(view, 1, 1)] + point.z[pipe_ma_column(view, 2, 1)] + source_vapor
    energy_inflow = point.z[pipe_ma_column(view, 1, 2)] + point.z[pipe_ma_column(view, 2, 2)] +
        point.z[pipe_ma_heat_column(view)] + source_energy
    vapor_inflow = point.z[pipe_ma_column(view, 1, 3)] + point.z[pipe_ma_column(view, 2, 3)] + source_vapor

    # 체적 응결과 벽 응결을 뺀다.
    condensation = moist_air_condensation_rate(air, volume_m3, component.saturation_humidity,
        component.condensation_time_constant_s, pressure_Pa, temperature_K, humidity)
    wall_condensation, wall_condensed_energy = pipe_ma_wall_condensation(component, view, point)
    removed = condensation + wall_condensation
    removed_energy = condensation * condensed_water_enthalpy(air, temperature_K) + wall_condensed_energy
    pressure_rate, temperature_rate, humidity_rate = moist_air_volume_rates(air, volume_m3, pressure_Pa,
        temperature_K, humidity, mass_inflow - removed, energy_inflow - removed_energy, vapor_inflow - removed)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = humidity_rate
    return nothing
end

@inline function component_outputs!(y, component::PipeMA, view, point, mode)
    air = component.air
    p = state(point, view, 1)
    T = state(point, view, 2)
    x_w = state(point, view, 3)
    condensation = moist_air_condensation_rate(air, pipe_ma_volume(component), component.saturation_humidity,
        component.condensation_time_constant_s, p, T, x_w)
    wall_condensation, _ = pipe_ma_wall_condensation(component, view, point)
    values = moist_air_volume_outputs(air, condensation + wall_condensation, p, T, x_w)
    for k in eachindex(values)
        y[view.outputs[k]] = values[k]
    end
    return nothing
end
