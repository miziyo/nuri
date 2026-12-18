# 습공기 굽은 관 (Simscape Fluids Pipe Bend (MA)): 굽힘 손실, 벽 마찰, 압축성 체적의 질량·에너지·수증기 저장, 응결.
# 원본 .ssc는 암호화되어 있다. 식은 MathWorks 문서와 Pipe Bend (G) 원본 (같은 판 1.5)을 따른다.
# 미량 기체와 물방울은 Nuri 습공기 영역에 없어서 다루지 않는다.

"""
    PipeBendMA(; diameter_m=0.01, bend_radius_m=0.04, angle_deg=90, roughness_m=15e-6, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, humidity_spec=:relative_humidity, initial_humidity=0.5, saturation_humidity=1,
        condensation_time_constant_s=1e-3)

습공기 굽은 관이다. 기하와 굽힘 손실 계수 K는 `PipeBendIL`과 같다 (L = r θ, S = π d²/4, V = S L). 높이 차는 없다.
체적은 늘 압축성이다. 상태는 (p_I, T_I, x_w,I)다. R_I = R(x_w,I), ρ_I = p_I/(R_I T_I),
μ_I는 몰분율 혼합, ν_I = μ_I/ρ_I이고 Δp_X = `pipe_bend_half_loss`(ṁ_X, ρ_I, ν_I)다.
- 운동량: p_A − p_I = Δp_A, p_B − p_I = Δp_B.
- 포트 대류: `moist_air_port_convection` (ht_I,X = h_I + (R_I T_I/p_I)²(ṁ_X/S)²/2, x_w,I = clamp(x_w,I, 0, 1),
  길이 척도 min(L/2, 3√(4S/π))).
- 체적: 응결 ṁ_cond (`moist_air_condensation_rate`)를 빼고 `moist_air_volume_rates`로 푼다.
  ṁ_tot = ṁ_A + ṁ_B − ṁ_cond, ṁ_w,tot = ṁ_w,A + ṁ_w,B − ṁ_cond, Φ_tot = Φ_A + Φ_B − ṁ_cond h_d(T_I).
  Simscape는 응결수의 일부 λ_d (기본 1)를 물방울로 실어 나른다. Nuri는 응결수를 모두 뺀다 (λ_d = 0과 같음).
내부 미지수: [ṁ_A, Φ_A, ṁ_w,A, ṁ_B, Φ_B, ṁ_w,B]. 상태: [p_I, T_I, x_w,I].
검사: `PipeBendIL`과 같고 시작 압력과 온도, RH_ws, τ_cond > 0, 망에서 p0 ≥ p_min.
"""
struct PipeBendMA <: Component
    geometry::PipeBendIL
    initial_pressure_Pa::Float64
    initial_temperature_K::Float64
    humidity_spec::Symbol
    initial_humidity::Float64
    saturation_humidity::Float64
    condensation_time_constant_s::Float64
    air::MoistAirProperties
end

function PipeBendMA(; diameter_m=0.01, bend_radius_m=0.04, angle_deg=90, roughness_m=15e-6, initial_pressure_Pa=101325,
        initial_temperature_K=293.15, humidity_spec=:relative_humidity, initial_humidity=0.5, saturation_humidity=1,
        condensation_time_constant_s=1e-3)
    geometry = PipeBendIL(; diameter_m, bend_radius_m, angle_deg, roughness_m)
    initial_pressure_Pa = positive_liquid_parameter(initial_pressure_Pa, :initial_pressure_Pa)
    initial_temperature_K = positive_liquid_parameter(initial_temperature_K, :initial_temperature_K)
    humidity_spec = liquid_choice(humidity_spec, :humidity_spec, MOIST_AIR_HUMIDITY_SPECS)
    initial_humidity = moist_air_humidity_value(initial_humidity, humidity_spec)
    saturation_humidity = positive_liquid_parameter(saturation_humidity, :saturation_humidity)
    condensation_time_constant_s =
        positive_liquid_parameter(condensation_time_constant_s, :condensation_time_constant_s)
    return PipeBendMA(geometry, initial_pressure_Pa, initial_temperature_K, humidity_spec, initial_humidity,
        saturation_humidity, condensation_time_constant_s, DEFAULT_MOIST_AIR)
end

function with_domain_parameters(component::PipeBendMA, port_parameters)
    air = port_parameters[1]
    if component.initial_pressure_Pa < air.minimum_pressure_Pa
        throw(ArgumentError("PipeBendMA initial_pressure_Pa must be at least the minimum valid pressure"))
    end
    return PipeBendMA(component.geometry, component.initial_pressure_Pa, component.initial_temperature_K,
        component.humidity_spec, component.initial_humidity, component.saturation_humidity,
        component.condensation_time_constant_s, air)
end

port_domains(::PipeBendMA) = MOIST_AIR_TWO_PORTS
port_node_suffixes(::PipeBendMA) = MOIST_AIR_TWO_PORT_SUFFIXES
component_states(::PipeBendMA) = 3
component_internals(::PipeBendMA) = 6
has_state_dependent_coefficients(::PipeBendMA) = true
is_linear(::PipeBendMA) = false

function initial_states(component::PipeBendMA)
    humidity = moist_air_specific_humidity(component.air, component.initial_pressure_Pa,
        component.initial_temperature_K, component.humidity_spec, component.initial_humidity;
        saturation_humidity=component.saturation_humidity)
    return [component.initial_pressure_Pa, component.initial_temperature_K, humidity]
end

initial_internals(::PipeBendMA) = zeros(6)

# 관 안 체적 V = S L [m³].
pipe_bend_ma_volume(component::PipeBendMA) = component.geometry.area_m2 * component.geometry.length_m

function limit_newton_step!(component::PipeBendMA, view, p, step)
    clip_moist_air_port_steps!(step, view, 2)
    return nothing
end

@inline function evaluate!(residual, jacobian, component::PipeBendMA, view, point, mode)
    air = component.air
    geometry = component.geometry
    area_m2 = geometry.area_m2
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    humidity = state(point, view, 3)
    columns = gas_local_columns(view, Val(6), Val(6))
    v = seed_duals(gas_local_values(point, view, Val(6), Val(6)))
    for k in 1:2, j in 1:3
        add_flow!(residual, view, 3(k - 1) + j, internal(point, view, 3(k - 1) + j))
        add_jacobian!(jacobian, port_node(view, 3(k - 1) + j), view.internals[3(k - 1) + j], 1.0)
    end
    gas_constant = moist_air_gas_constant(air, humidity)
    density = pressure_Pa / (gas_constant * temperature_K)
    viscosity = moist_air_transport_mixture(air, air.air_viscosity_Pa_s, air.vapor_viscosity_Pa_s, temperature_K,
        humidity) / density
    density_dual = zero(v[1]) + density
    inner_humidity = moist_air_fraction(humidity)
    length_scale_m = min(geometry.length_m / 2, 3 * sqrt(4 * area_m2 / π))
    equations = ntuple(Val(6)) do row
        k = (row - 1) ÷ 3 + 1
        base = 3(k - 1)
        node_pressure, node_temperature, node_humidity = v[base + 1], v[base + 2], v[base + 3]
        mass_flow, energy_flow, vapor_flow = v[6 + base + 1], v[6 + base + 2], v[6 + base + 3]
        if row == base + 1
            # 운동량: p_X − p_I − Δp(ṁ_X) = 0.
            return node_pressure - pressure_Pa - pipe_bend_half_loss(geometry, mass_flow, density_dual, viscosity)
        end
        inner_total_enthalpy = moist_air_inner_total_enthalpy(air, pressure_Pa, temperature_K, humidity, mass_flow,
            area_m2)
        energy_equation, vapor_equation = moist_air_port_convection(air, area_m2, node_pressure, node_temperature,
            node_humidity, mass_flow, energy_flow, vapor_flow, inner_total_enthalpy, inner_humidity; length_scale_m)
        return row == base + 2 ? energy_equation : vapor_equation
    end
    stamp_dual_rows!(residual, jacobian, view.internals, columns, equations)
    return nothing
end

@inline function state_derivatives!(dx, component::PipeBendMA, view, point, mode)
    air = component.air
    pressure_Pa = state(point, view, 1)
    temperature_K = state(point, view, 2)
    humidity = state(point, view, 3)
    volume_m3 = pipe_bend_ma_volume(component)
    condensation = moist_air_condensation_rate(air, volume_m3, component.saturation_humidity,
        component.condensation_time_constant_s, pressure_Pa, temperature_K, humidity)
    mass_inflow = internal(point, view, 1) + internal(point, view, 4) - condensation
    energy_inflow = internal(point, view, 2) + internal(point, view, 5) -
        condensation * condensed_water_enthalpy(air, temperature_K)
    vapor_inflow = internal(point, view, 3) + internal(point, view, 6) - condensation
    pressure_rate, temperature_rate, humidity_rate = moist_air_volume_rates(air, volume_m3, pressure_Pa,
        temperature_K, humidity, mass_inflow, energy_inflow, vapor_inflow)
    dx[view.states[1]] = pressure_rate
    dx[view.states[2]] = temperature_rate
    dx[view.states[3]] = humidity_rate
    return nothing
end
