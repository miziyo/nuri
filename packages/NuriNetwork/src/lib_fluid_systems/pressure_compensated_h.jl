# 503l 조절 압력에 따라 용량이 줄어드는 구형 유압 펌프.
"""
    PressureCompensatedPumpH(; displacement_m3_rad=5e-6, setting_pressure_Pa=1e7,
        regulation_range_Pa=6e5, energy_model=:passive, ...)

포트 (P, T, S)에서 Δp = p_P − p_T 이다. 조절 구간에서 D [m³/rad]는 최대값에서 0까지
선형으로 감소한다. q_P = K Δp − D ω다. 기본 :passive는 역방향 동력 전달에 기계 효율을
곱한다. :simscape_r2026a는 운전 방향과 무관하게 축 토크 D Δp / η_m [N·m]를 쓴다.
"""
struct PressureCompensatedPumpH <: Component
    pump::FixedDisplacementPumpH
    setting_pressure_Pa::Float64
    regulation_range_Pa::Float64
    mechanical_efficiency::Float64
    energy_model::Symbol
end

function PressureCompensatedPumpH(; displacement_m3_rad=5e-6, setting_pressure_Pa=1e7, regulation_range_Pa=6e5,
        volumetric_efficiency=0.85, total_efficiency=0.75, nominal_speed_rad_s=188, nominal_pressure_Pa=1e7,
        nominal_viscosity_m2_s=18e-6, nominal_density_kg_m3=950, energy_model=:passive)
    pump = FixedDisplacementPumpH(; displacement_m3_rad, nominal_speed_rad_s, nominal_pressure_Pa,
        nominal_viscosity_m2_s, nominal_density_kg_m3, volumetric_efficiency, no_load_torque_N_m=0,
        torque_pressure_m3=0)
    setting = positive_liquid_parameter(setting_pressure_Pa, :setting_pressure_Pa)
    band = positive_liquid_parameter(regulation_range_Pa, :regulation_range_Pa)
    if !isfinite(setting + band) || setting + band <= setting
        throw(ArgumentError("regulation range must have a distinct finite upper bound"))
    end
    efficiency = positive_liquid_parameter(total_efficiency, :total_efficiency) / volumetric_efficiency
    if efficiency > 1
        throw(ArgumentError("total_efficiency must not exceed volumetric_efficiency"))
    end
    model = liquid_choice(energy_model, :energy_model, (:passive, :simscape_r2026a))
    return PressureCompensatedPumpH(pump, setting, band, efficiency, model)
end

port_domains(c::PressureCompensatedPumpH) = port_domains(c.pump)
is_linear(::PressureCompensatedPumpH) = false

function with_domain_parameters(c::PressureCompensatedPumpH, properties)
    pump = with_domain_parameters(c.pump, properties)
    return PressureCompensatedPumpH(pump, c.setting_pressure_Pa, c.regulation_range_Pa,
        c.mechanical_efficiency, c.energy_model)
end

# 꺾임 두 개를 한 번에 뛰어넘으면 양쪽의 직선 연장이 서로를 가리킬 수 있다.
# Newton 보정이 조절 구간 전체를 넘을 때 중점에서 기울기를 한 번 갱신한다.
@inline function newton_step_scale(c::PressureCompensatedPumpH, view, point, step)
    pressure = across_difference(point, view)
    correction = node_value(step, view, 1) - node_value(step, view, 2)
    trial = pressure - correction
    low = c.setting_pressure_Pa
    high = low + c.regulation_range_Pa
    if (pressure <= low && trial >= high) || (pressure >= high && trial <= low)
        return (pressure - (low + c.regulation_range_Pa / 2)) / correction
    end
    return 1.0
end

@inline function compensated_torque_h(component, ideal, slope, speed)
    efficiency = component.mechanical_efficiency
    if component.energy_model === :simscape_r2026a
        return ideal / efficiency, slope / efficiency, 0.0
    end
    # 순방향은 1/η, 역방향은 η, 정지 시 1의 토크 배율을 매끄럽게 잇는다.
    # a ≥ |b|이므로 (τ − D Δp) ω ≥ 0이다. 손실은 누설과 마찰의 합이다.
    a = (1 / efficiency - efficiency) / 2
    b = (1 - efficiency)^2 / (2 * efficiency)
    scale = 80000 / component.pump.nominal_speed_rad_s
    direction = tanh(scale * speed)
    torque = ideal * (1 + b * direction^2) + abs(ideal) * a * direction
    dt_dp = slope * (1 + b * direction^2 + sign(ideal) * a * direction)
    dt_dw = (2 * b * ideal * direction + a * abs(ideal)) * scale * (1 - direction^2)
    return torque, dt_dp, dt_dw
end

@inline function evaluate!(residual, jacobian, c::PressureCompensatedPumpH, view, point, mode)
    pressure = across_difference(point, view)
    speed = across(point, view, 3)
    pump = c.pump
    ratio = (pressure - c.setting_pressure_Pa) / c.regulation_range_Pa
    displacement = pump.displacement_m3_rad * (1 - clamp(ratio, 0.0, 1.0))
    slope = 0 < ratio < 1 ? -pump.displacement_m3_rad / c.regulation_range_Pa : 0.0
    viscosity = pump.fluid.density_kg_m3 * pump.fluid.kinematic_viscosity_m2_s
    leakage = pump.leakage_geometry_m3 / viscosity
    flow = leakage * pressure - displacement * speed
    torque, dt_dp, dt_dw = compensated_torque_h(c, displacement * pressure, displacement + slope * pressure, speed)
    return stamp_hydraulic_drive!(residual, jacobian, view, flow, torque, leakage - slope * speed,
        -displacement, dt_dp, dt_dw)
end

register_network_component!("variable_displacement_pressure_compensated_pump_h", PressureCompensatedPumpH,
    (D_max=:displacement_m3_rad, pr_set=:setting_pressure_Pa, pr_reg=:regulation_range_Pa,
        efficiency_vol=:volumetric_efficiency, efficiency_tot=:total_efficiency, pr_nominal=:nominal_pressure_Pa,
        w_nominal=:nominal_speed_rad_s, visc_nominal=:nominal_viscosity_m2_s, dens_nominal=:nominal_density_kg_m3,
        energy_model=:energy_model);
    symbol_keywords=(:energy_model,))
