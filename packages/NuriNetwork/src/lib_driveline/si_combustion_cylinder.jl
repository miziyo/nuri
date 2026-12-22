# Driveline SI Combustion Cylinder: 불꽃 점화 엔진 실린더 하나의 압력·온도를 크랭크각 사건과 모드 차트로 계산한다.
# 공개 `.ssc` (PC 원본, 저장소에 올리지 않음)를 PC가 제 말로 요약한 식을 따른다. 사건마다 값을 기억해야
# 하므로 회로망 부품이 아니라 NuriSystem 블록 (가변 내부 상태)으로 만든다.

# 느린 모드 (엔진이 거의 멈춤) 1~9와 정상 모드 10~18. 2와 11은 압축·팽창, 3과 12는 배기다.
const SI_SLOW_INTAKE = 1
const SI_SLOW_COMPRESSION = 2
const SI_SLOW_EXHAUST = 3
const SI_INTAKE = 10
const SI_COMPRESSION = 11
const SI_EXHAUST = 12

const SI_RPM = pi / 30

"""
    SICombustionCylinder(; bore_m=0.075, stroke_m=0.0847, rod_length_m=0.141, compression_ratio=11,
                         ambient_pressure_Pa=101325, ambient_temperature_K=298.15, gas_constant_J_kg_K=288.1965,
                         discharge_coefficient=0.5, intake_open_deg=15, intake_close_deg=50, exhaust_open_deg=55,
                         exhaust_close_deg=10, heating_value_J_kg=44.3e6, injection_input=false,
                         injector_slope_kg_s=6.5e-3, burn_duration_deg=50, pressure_decay_s=60,
                         temperature_decay_s=600, exhaust_decay_s=0.005, exhaust_pressure_rise_Pa=50e3,
                         exhaust_pressure_speed_rpm=6000, speed_limit_rpm=8500, cylinder=1)

Simscape Driveline SI Combustion Cylinder. 입력 u = (점화 fire, 공연비 AFR 또는 분사 시간 InjPw [ms], 흡기 밸브
시기 변화 InVT [°], 배기 밸브 시기 변화 ExVT [°], 흡기 다기관 압력 Pim [Pa], 크랭크 위치 [°] (0~720), 크랭크
속도 ω [rad/s])이고, 출력 y = (CylPwr [W], 배기 열 흐름 Weo [W], 부피 V [m³], 압력 P [Pa], 온도 T [K],
AFR, 공기 질량 흐름 [kg/s], 연료 질량 흐름 [kg/s])이다. 상태는 없다.

부피와 일률은

    V(θ) = V_c + (π b² / 4) (R + L − R cos θ − √(L² − R² sin² θ)),  V_c = V_d / (CR − 1),  R = s / 2
    CylPwr = (P − P_amb) ω dV/dθ

이다. 밸브 각은 IVO = 720 − IVO₀, IVC = 180 + IVC₀, EVO = 540 − EVO₀, EVC = EVC₀ [°]이고 360° 사건에서
VVT 입력을 더한다. 압축·팽창 모드는 Wiebe 비 PR = 1 − exp(−2.3 ((θ − θ_spa) / (Δθ_b (1 + x_egr)))⁴)로

    P = (1 − PR) P_ivc (V_ivc / V)^k_c + PR p₃ (V₂₃ / V)^k_e (1 − (0.3/90)(360 − θ_spa))
    T = (1 − PR) T_ivc (V_ivc / V)^(k_c − 1) + PR T₃ (V₂₃ / V)^(k_e − 1) (0.9 − 0.002 (360 − θ_spa))

를 쓴다 (k_c = 1.25, k_e = 1.3). 점화 (fire 상승, 일곱 조건)에서 θ_spa, V₂₃ = V(θ_spa),
ΔT = q (max(x_egr, min(AFR/14.6, 1)) − x_egr) / ((AFR + 1) c_v), r = V_ivc / V₂₃, T₃ = T_ivc r^(k_c − 1) + ΔT,
p₃ = P_ivc r^k_c T₃ / (T_ivc r^(k_c − 1))이다. 배기 모드는 P = P_amb + ΔP_exh ω / ω_exh,
T = max(T_amb, T_evo exp(−(t − t_evo)/τ_exh)), Weo = c_pe ṁ_air T다. IVC 사건의 공기 흐름은
ṁ_air = clamp(ω V_d Pim / (2 R T_amb), 0, ṁ_max) r_fe이고 실린더 공기 질량은 ṁ_air C_d Δt_intake다
(원본처럼 ω [rad/s]를 그대로 쓴다. 그래서 물리 값의 2π배다). 모드 차트와 사건 목록은
`docs/tasks/213-driveline-si-engine.md`에 있다.
"""
struct SICombustionCylinder <: NuriSystem.Block
    bore_m::Float64
    stroke_m::Float64
    rod_length_m::Float64
    displacement_m3::Float64
    clearance_m3::Float64
    ambient_pressure_Pa::Float64
    ambient_temperature_K::Float64
    gas_constant_J_kg_K::Float64
    discharge_coefficient::Float64
    intake_open_deg::Float64
    intake_close_deg::Float64
    exhaust_open_deg::Float64
    exhaust_close_deg::Float64
    heating_value_J_kg::Float64
    injection_input::Bool
    injector_slope_kg_s::Float64
    burn_duration_deg::Float64
    pressure_decay_s::Float64
    temperature_decay_s::Float64
    exhaust_decay_s::Float64
    exhaust_pressure_slope_Pa_s_rad::Float64
    speed_limit_rad_s::Float64
    maximum_air_flow_kg_s::Float64
    cylinder::Int

    function SICombustionCylinder(; bore_m=0.075, stroke_m=0.0847, rod_length_m=0.141, compression_ratio=11,
                                  ambient_pressure_Pa=101325, ambient_temperature_K=298.15,
                                  gas_constant_J_kg_K=288.1965, discharge_coefficient=0.5, intake_open_deg=15,
                                  intake_close_deg=50, exhaust_open_deg=55, exhaust_close_deg=10,
                                  heating_value_J_kg=44.3e6, injection_input=false, injector_slope_kg_s=6.5e-3,
                                  burn_duration_deg=50, pressure_decay_s=60, temperature_decay_s=600,
                                  exhaust_decay_s=0.005, exhaust_pressure_rise_Pa=50e3,
                                  exhaust_pressure_speed_rpm=6000, speed_limit_rpm=8500, cylinder=1)
        bore = checked_positive_parameter(bore_m, :bore_m)
        stroke = checked_positive_parameter(stroke_m, :stroke_m)
        rod = checked_positive_parameter(rod_length_m, :rod_length_m)
        if rod <= stroke / 2
            throw(ArgumentError("rod_length_m must exceed half the stroke"))
        end
        if compression_ratio <= 1
            throw(ArgumentError("compression_ratio must exceed 1"))
        end
        if cylinder < 1
            throw(ArgumentError("cylinder must be at least 1"))
        end
        ambient_pressure = checked_positive_parameter(ambient_pressure_Pa, :ambient_pressure_Pa)
        ambient_temperature = checked_positive_parameter(ambient_temperature_K, :ambient_temperature_K)
        gas_constant = checked_positive_parameter(gas_constant_J_kg_K, :gas_constant_J_kg_K)
        displacement = pi * (bore / 2)^2 * stroke
        clearance = displacement / (compression_ratio - 1)
        # 최대 공기 흐름: 대기 밀도로 채운 행정 부피를 한계 속도 [rad/s]의 반으로 곱한다.
        density = ambient_pressure / (gas_constant * ambient_temperature)
        speed_limit = checked_positive_parameter(speed_limit_rpm, :speed_limit_rpm) * SI_RPM
        maximum_flow = displacement * density * speed_limit / 2
        exhaust_slope = exhaust_pressure_rise_Pa /
                        (checked_positive_parameter(exhaust_pressure_speed_rpm, :exhaust_pressure_speed_rpm) * SI_RPM)
        return new(bore, stroke, rod, displacement, clearance, ambient_pressure, ambient_temperature, gas_constant,
            checked_positive_parameter(discharge_coefficient, :discharge_coefficient), Float64(intake_open_deg),
            Float64(intake_close_deg), Float64(exhaust_open_deg), Float64(exhaust_close_deg),
            checked_positive_parameter(heating_value_J_kg, :heating_value_J_kg), Bool(injection_input),
            checked_positive_parameter(injector_slope_kg_s, :injector_slope_kg_s),
            checked_positive_parameter(burn_duration_deg, :burn_duration_deg),
            checked_positive_parameter(pressure_decay_s, :pressure_decay_s),
            checked_positive_parameter(temperature_decay_s, :temperature_decay_s),
            checked_positive_parameter(exhaust_decay_s, :exhaust_decay_s), Float64(exhaust_slope), speed_limit,
            maximum_flow, Int(cylinder))
    end
end

# 원본 내부 상수.
const SI_STOICHIOMETRIC_AFR = 14.6
const SI_HEAT_CAPACITY_J_KG_K = 1152.8
const SI_COMPRESSION_EXPONENT = 1.25
const SI_EXPANSION_EXPONENT = 1.3
const SI_WIEBE_A = 2.3
const SI_WIEBE_EXPONENT = 4.0
const SI_SLOW_LOW_RAD_S = 5 * SI_RPM
const SI_SLOW_HIGH_RAD_S = 10 * SI_RPM
const SI_BACKFLOW_ANGLE_DEG = 235.0
# 내부 EGR: x = min(k / n Δt_ov ((Pex/Pim)^(1/γ) − 1), 0.3), n = ((500/2)^(1/γ) − 1) · (90° / 500 rpm).
const SI_EGR_GAMMA = 1.4
const SI_EGR_GAIN = 2.0
const SI_EGR_NORM_S = ((500 / 2)^(1 / 1.4) - 1) * (90 / (500 * 6))
const SI_EGR_MINIMUM_OVERLAP_S = 5 / (10000 * 6)
const SI_EGR_MINIMUM_RATIO = 1.05
const SI_EGR_MAXIMUM = 0.3

"""
    SICylinderMode

`SICombustionCylinder`의 사건 기억 값. 모드 차트 번호, 크랭크 위상 (1: 0~360°, 2: 360~720°), 현재 밸브 각,
IVO·IVC·EVO·EVC·점화 사건에서 기록한 시각 [s], 압력 [Pa], 온도 [K], 부피 [m³], 흐름 [kg/s]을 담는다.
"""
mutable struct SICylinderMode
    chart::Int
    phase::Int
    intake_open_deg::Float64
    intake_close_deg::Float64
    exhaust_open_deg::Float64
    exhaust_close_deg::Float64
    backflow_factor::Float64
    burning::Bool
    spark_deg::Float64
    burn_volume_m3::Float64
    temperature_rise_K::Float64
    burn_temperature_K::Float64
    burn_pressure_Pa::Float64
    exhaust_open_time_s::Float64
    exhaust_open_temperature_K::Float64
    exhaust_close_time_s::Float64
    exhaust_close_pressure_Pa::Float64
    exhaust_close_temperature_K::Float64
    exhaust_close_volume_m3::Float64
    intake_open_time_s::Float64
    intake_open_manifold_Pa::Float64
    intake_open_exhaust_Pa::Float64
    intake_close_time_s::Float64
    intake_close_pressure_Pa::Float64
    intake_close_temperature_K::Float64
    intake_close_volume_m3::Float64
    residual_fraction::Float64
    air_flow_kg_s::Float64
    cylinder_air_kg::Float64
    fuel_kg::Float64
    air_fuel_ratio::Float64
    fire_high::Bool
end

NuriSystem.n_inputs(::SICombustionCylinder) = 7
NuriSystem.n_outputs(::SICombustionCylinder) = 8
NuriSystem.has_direct_feedthrough(::SICombustionCylinder) = true
NuriSystem.n_events(::SICombustionCylinder) = 11
NuriSystem.event_directions(::SICombustionCylinder) = [-1, 1, 1, 1, 1, 1, 1, 1, -1, 1, -1]
NuriSystem.event_terminal(::SICombustionCylinder) = fill(true, 11)
NuriSystem.checks_edges(::SICombustionCylinder) = true

"""
    si_cylinder_volume(cylinder, angle_deg)

크랭크각 θ [°]에서 실린더 부피 V [m³]와 dV/dθ [m³/rad]를 반환한다.
"""
function si_cylinder_volume(cylinder::SICombustionCylinder, angle_deg)
    radius = cylinder.stroke_m / 2
    rod = cylinder.rod_length_m
    area = pi * cylinder.bore_m^2 / 4
    angle = deg2rad(angle_deg)
    root = sqrt(rod^2 - radius^2 * sin(angle)^2)
    volume = cylinder.clearance_m3 + area * (radius + rod - radius * cos(angle) - root)
    slope = area * (radius * sin(angle) + radius^2 * cos(angle) * sin(angle) / root)
    return volume, slope
end

# 0~720°로 감는다.
si_wrap(angle_deg) = mod(angle_deg, 720.0)

function NuriSystem.simulation_internal_state(cylinder::SICombustionCylinder)
    ambient_pressure = cylinder.ambient_pressure_Pa
    ambient_temperature = cylinder.ambient_temperature_K
    intake_open = si_wrap(720 - cylinder.intake_open_deg)
    intake_close = si_wrap(180 + cylinder.intake_close_deg)
    exhaust_open = si_wrap(540 - cylinder.exhaust_open_deg)
    exhaust_close = si_wrap(cylinder.exhaust_close_deg)
    return SICylinderMode(SI_SLOW_INTAKE, 1, intake_open, intake_close, exhaust_open, exhaust_close, 1.0, false,
        -100.0, 0.0, 0.0, 0.0, 0.0, 0.0, ambient_temperature, 0.0, ambient_pressure, ambient_temperature,
        si_cylinder_volume(cylinder, exhaust_close)[1], 0.0, ambient_pressure, ambient_pressure, 0.0,
        ambient_pressure, ambient_temperature, si_cylinder_volume(cylinder, intake_close)[1], 0.0, 0.0, 0.0, 0.0,
        SI_STOICHIOMETRIC_AFR, false)
end

si_exhaust_pressure(cylinder::SICombustionCylinder, speed_rad_s) =
    cylinder.ambient_pressure_Pa + cylinder.exhaust_pressure_slope_Pa_s_rad * speed_rad_s

# 압축만 했을 때의 압력과 온도 (P_c, T_c). 점화 조건과 압축·팽창 모드가 쓴다.
function si_compression_state(cylinder::SICombustionCylinder, mode, volume)
    ratio = mode.intake_close_volume_m3 / volume
    pressure = mode.intake_close_pressure_Pa * ratio^SI_COMPRESSION_EXPONENT
    temperature = mode.intake_close_temperature_K * ratio^(SI_COMPRESSION_EXPONENT - 1)
    return pressure, temperature
end

# 음의 겹침: EVC 상태에서 폴리트로픽 압축.
function si_trapped_state(mode, volume)
    ratio = mode.exhaust_close_volume_m3 / volume
    pressure = mode.exhaust_close_pressure_Pa * ratio^SI_COMPRESSION_EXPONENT
    temperature = mode.exhaust_close_temperature_K * ratio^(SI_COMPRESSION_EXPONENT - 1)
    return pressure, temperature
end

si_exhaust_decay(cylinder, temperature_K, start_s, t) =
    max(cylinder.ambient_temperature_K, temperature_K * exp(-(t - start_s) / cylinder.exhaust_decay_s))

"""
    si_cylinder_state(cylinder, mode, angle_deg, speed_rad_s, manifold_Pa, t)

현재 모드에서 (P [Pa], T [K], 배기 온도 T_eo [K], 배기 열 흐름 Weo [W])를 반환한다.
"""
function si_cylinder_state(cylinder::SICombustionCylinder, mode, angle_deg, speed_rad_s, manifold_Pa, t)
    ambient_pressure = cylinder.ambient_pressure_Pa
    ambient_temperature = cylinder.ambient_temperature_K
    volume = si_cylinder_volume(cylinder, angle_deg)[1]
    chart = mode.chart
    exhaust_heat = SI_EXPANSION_EXPONENT * cylinder.gas_constant_J_kg_K / (SI_EXPANSION_EXPONENT - 1)
    if chart == SI_SLOW_INTAKE || chart == SI_INTAKE
        return manifold_Pa, ambient_temperature, ambient_temperature, 0.0
    elseif chart == SI_SLOW_COMPRESSION
        pressure, temperature = si_compression_state(cylinder, mode, volume)
        elapsed = t - mode.intake_close_time_s
        pressure = max(ambient_pressure, pressure * exp(-elapsed / cylinder.pressure_decay_s))
        temperature = max(ambient_temperature, temperature * exp(-elapsed / cylinder.temperature_decay_s))
        return pressure, temperature, ambient_temperature, 0.0
    elseif chart >= SI_SLOW_EXHAUST && chart <= 6
        return ambient_pressure, ambient_temperature, ambient_temperature, 0.0
    elseif chart >= 7 && chart <= 9
        pressure, temperature = si_trapped_state(mode, volume)
        return pressure, temperature, ambient_temperature, 0.0
    elseif chart == SI_COMPRESSION
        return si_combustion_state(cylinder, mode, angle_deg, volume)..., ambient_temperature, 0.0
    elseif chart == SI_EXHAUST
        temperature = si_exhaust_decay(cylinder, mode.exhaust_open_temperature_K, mode.exhaust_open_time_s, t)
        heat = exhaust_heat * mode.air_flow_kg_s * temperature
        return si_exhaust_pressure(cylinder, speed_rad_s), temperature, temperature, heat
    elseif chart >= 13 && chart <= 15
        exhaust_temperature = si_exhaust_decay(cylinder, mode.exhaust_open_temperature_K, mode.exhaust_open_time_s, t)
        heat = exhaust_heat * mode.air_flow_kg_s * exhaust_temperature
        return si_exhaust_pressure(cylinder, speed_rad_s), ambient_temperature, exhaust_temperature, heat
    end
    pressure, temperature = si_trapped_state(mode, volume)
    exhaust_temperature = si_exhaust_decay(cylinder, mode.exhaust_close_temperature_K, mode.exhaust_close_time_s, t)
    return pressure, temperature, exhaust_temperature, 0.0
end

# 압축·팽창 모드 (11)의 (P, T): Wiebe 비로 압축 상태와 팽창 상태를 섞는다.
function si_combustion_state(cylinder::SICombustionCylinder, mode, angle_deg, volume)
    compression_pressure, compression_temperature = si_compression_state(cylinder, mode, volume)
    if !mode.burning || angle_deg < mode.spark_deg
        return compression_pressure, compression_temperature
    end
    advance = 360 - mode.spark_deg
    ratio = mode.burn_volume_m3 / volume
    expansion_pressure = max(0.0, mode.burn_pressure_Pa * ratio^SI_EXPANSION_EXPONENT * (1 - (0.3 / 90) * advance))
    expansion_temperature = mode.burn_temperature_K * ratio^(SI_EXPANSION_EXPONENT - 1) * (0.9 - 0.002 * advance)
    duration = cylinder.burn_duration_deg * (1 + mode.residual_fraction)
    fraction = 1 - exp(-SI_WIEBE_A * ((angle_deg - mode.spark_deg) / duration)^SI_WIEBE_EXPONENT)
    pressure = (1 - fraction) * compression_pressure + fraction * expansion_pressure
    temperature = (1 - fraction) * compression_temperature + fraction * expansion_temperature
    return pressure, temperature
end

function NuriSystem.simulation_output!(y, cylinder::SICombustionCylinder, x, u, t, mode, workspace)
    angle_deg = u[6]
    speed = u[7]
    volume, slope = si_cylinder_volume(cylinder, angle_deg)
    pressure, temperature, _, heat = si_cylinder_state(cylinder, mode, angle_deg, speed, u[5], t)
    y[1] = (pressure - cylinder.ambient_pressure_Pa) * slope * speed
    y[2] = heat
    y[3] = volume
    y[4] = pressure
    y[5] = temperature
    y[6] = mode.air_fuel_ratio
    y[7] = mode.air_flow_kg_s
    y[8] = mode.air_flow_kg_s / max(mode.air_fuel_ratio, 1e-6)
    return nothing
end

function NuriSystem.outputs!(y, cylinder::SICombustionCylinder, x, u, t)
    return NuriSystem.simulation_output!(y, cylinder, x, u, t, NuriSystem.simulation_internal_state(cylinder),
        nothing)
end

# 크랭크 위치는 720° → 0°에서 뛴다 (사건 없이). 문턱 X의 감시 함수를 g = sin(π (θ − X) / 360)으로 두면
# 이 뜀에서도 연속이고, 위로 지나는 영점은 θ = X 하나다 (θ = X + 360°는 아래로 지나 무시한다).
si_angle_guard(angle_deg, threshold_deg) = sin(pi * (angle_deg - threshold_deg) / 360)

function NuriSystem.event_values!(g, cylinder::SICombustionCylinder, x, u, t, mode)
    angle_deg = u[6]
    # 감시 1 (아래로): 360° 통과. 감시 2 (위로): 720° → 0° 통과.
    g[1] = si_angle_guard(angle_deg, 0)
    g[2] = si_angle_guard(angle_deg, 0)
    g[3] = si_angle_guard(angle_deg, mode.intake_open_deg)
    g[4] = si_angle_guard(angle_deg, mode.intake_close_deg)
    g[5] = si_angle_guard(angle_deg, mode.exhaust_open_deg)
    g[6] = si_angle_guard(angle_deg, mode.exhaust_close_deg)
    g[7] = si_angle_guard(angle_deg, 150)
    g[8] = si_angle_guard(angle_deg, 630)
    g[9] = u[7] - SI_SLOW_LOW_RAD_S
    g[10] = u[1] - 0.5
    g[11] = u[1] - 0.5
    return nothing
end

# 사건에서 넘은 문턱 각은 사건점에서 아주 조금 모자랄 수 있어 이만큼 너그럽게 본다 [°].
const SI_ANGLE_TOLERANCE_DEG = 1e-6

"""
    si_next_chart(mode, angle_deg, speed_rad_s)

모드 차트의 전환 조건을 위에서부터 보고 다음 모드 번호를 반환한다 (전환이 없으면 지금 번호).
"""
function si_next_chart(mode, angle_deg, speed_rad_s)
    θ = angle_deg + SI_ANGLE_TOLERANCE_DEG
    ivo = mode.intake_open_deg
    ivc = mode.intake_close_deg
    evo = mode.exhaust_open_deg
    evc = mode.exhaust_close_deg
    phase = mode.phase
    chart = mode.chart
    running = speed_rad_s >= SI_SLOW_LOW_RAD_S
    if chart == SI_SLOW_INTAKE || chart == SI_INTAKE
        if phase == 1 && ivc < θ
            return chart == SI_INTAKE && running ? SI_COMPRESSION : SI_SLOW_COMPRESSION
        end
        return chart
    elseif chart == SI_SLOW_COMPRESSION || chart == SI_COMPRESSION
        if phase == 2 && evo < θ
            return chart == SI_COMPRESSION && running ? SI_EXHAUST : SI_SLOW_EXHAUST
        end
        return chart
    elseif chart == SI_SLOW_EXHAUST || chart == SI_EXHAUST
        overlap = si_overlap_chart(phase, θ, ivo, evc)
        if overlap == 0
            return chart
        end
        return chart == SI_EXHAUST && running ? overlap + 9 : overlap
    end
    slow = chart <= 9
    base = slow ? chart : chart - 9
    if si_overlap_finished(base, phase, θ, ivo, evc, slow)
        if slow
            return speed_rad_s > SI_SLOW_HIGH_RAD_S ? SI_INTAKE : SI_SLOW_INTAKE
        end
        return running ? SI_INTAKE : SI_SLOW_INTAKE
    end
    return chart
end

# 배기 뒤 겹침 모드 (4~9). 해당 없으면 0.
function si_overlap_chart(phase, θ, ivo, evc)
    if phase == 2 && 360 < ivo && ivo <= evc && ivo <= θ && θ <= evc
        return 4
    elseif phase == 2 && 360 < ivo && evc < 360 && ivo < θ
        return 5
    elseif phase == 1 && evc < 360 && ivo <= evc && ivo <= θ && θ <= evc
        return 6
    elseif phase == 2 && 360 < evc && evc <= ivo && evc <= θ && θ <= ivo
        return 7
    elseif phase == 2 && 360 < evc && ivo < 360 && evc < θ
        return 8
    elseif phase == 1 && ivo < 360 && evc <= ivo && evc <= θ && θ <= ivo
        return 9
    end
    return 0
end

# 겹침 모드 (4~9)가 끝나는 조건. 정상 모드 (13~18)는 PC 요약의 조건을 따른다.
function si_overlap_finished(base, phase, θ, ivo, evc, slow)
    if slow
        if base == 4
            return evc < θ
        elseif base == 5
            return evc < θ && θ < ivo
        elseif base == 6
            return phase == 1 && evc <= θ
        elseif base == 7
            return ivo < θ
        elseif base == 8
            return ivo < θ && θ < evc
        end
        return phase == 1 && ivo <= θ
    end
    if base == 4
        return phase == 2 && evc <= θ
    elseif base == 5 || base == 6
        return phase == 1 && evc <= θ
    elseif base == 7
        return phase == 2 && ivo <= θ
    end
    return phase == 1 && ivo <= θ
end

function si_update_chart!(mode, angle_deg, speed_rad_s)
    for _ in 1:10
        chart = si_next_chart(mode, angle_deg, speed_rad_s)
        if chart == mode.chart
            return nothing
        end
        mode.chart = chart
    end
    return nothing
end

# 점화: fire 상승에서 일곱 조건이 모두 참이면 점화각과 연소 끝 상태 (T₃, p₃)를 정한다.
function si_ignite!(mode, cylinder::SICombustionCylinder, u, t)
    angle_deg = u[6]
    speed = u[7]
    volume = si_cylinder_volume(cylinder, angle_deg)[1]
    if mode.chart == SI_COMPRESSION
        pressure, temperature = si_compression_state(cylinder, mode, volume)
    else
        pressure, temperature = si_cylinder_state(cylinder, mode, angle_deg, speed, u[5], t)
    end
    if speed >= cylinder.speed_limit_rad_s || pressure <= 5e3 || pressure >= 1e7
        return nothing
    end
    if pressure / mode.intake_close_pressure_Pa <= 2 || temperature <= 223.15 || mode.air_fuel_ratio <= 10
        return nothing
    end
    if angle_deg <= 270 || angle_deg >= 450
        return nothing
    end
    afr = mode.air_fuel_ratio
    egr = mode.residual_fraction
    mode.spark_deg = angle_deg
    mode.burn_volume_m3 = volume
    mode.temperature_rise_K = cylinder.heating_value_J_kg * (max(egr, min(afr / SI_STOICHIOMETRIC_AFR, 1.0)) - egr) /
                              ((afr + 1) * SI_HEAT_CAPACITY_J_KG_K)
    # 점화각 + 3° 조건은 점화 순간 바로 참이 된다: 연소 시작.
    ratio = mode.intake_close_volume_m3 / volume
    temperature_2 = mode.intake_close_temperature_K * ratio^(SI_COMPRESSION_EXPONENT - 1)
    pressure_2 = mode.intake_close_pressure_Pa * ratio^SI_COMPRESSION_EXPONENT
    mode.burn_temperature_K = temperature_2 + mode.temperature_rise_K
    mode.burn_pressure_Pa = pressure_2 * mode.burn_temperature_K / temperature_2
    mode.burning = true
    return nothing
end

# 흡기 밸브 닫힘: 실린더 공기·연료 질량을 정한다.
function si_intake_close!(mode, cylinder::SICombustionCylinder, u, t)
    speed = u[7]
    manifold = u[5]
    mode.intake_close_time_s = t
    mode.intake_close_pressure_Pa = manifold
    mode.intake_close_temperature_K = cylinder.ambient_temperature_K
    mode.intake_close_volume_m3 = si_cylinder_volume(cylinder, mode.intake_close_deg)[1]
    intake_s = t - max(mode.exhaust_close_time_s, mode.intake_open_time_s)
    flow = speed * cylinder.displacement_m3 * manifold / (2 * cylinder.gas_constant_J_kg_K * cylinder.ambient_temperature_K)
    mode.air_flow_kg_s = min(max(flow, 0.0), cylinder.maximum_air_flow_kg_s) * mode.backflow_factor
    mode.cylinder_air_kg = mode.air_flow_kg_s * cylinder.discharge_coefficient * intake_s
    if cylinder.injection_input
        # 분사 시간 [ms] × 기울기 [kg/s] = 연료 질량 [kg].
        mode.fuel_kg = max(0.0, cylinder.injector_slope_kg_s * u[2] * 1e-3)
        mode.air_fuel_ratio = mode.cylinder_air_kg / max(1e-12, mode.fuel_kg)
    else
        mode.air_fuel_ratio = u[2]
        mode.fuel_kg = mode.cylinder_air_kg / max(1e-6, u[2])
    end
    return nothing
end

function si_residual_fraction(mode)
    overlap_s = mode.exhaust_close_time_s - mode.intake_open_time_s
    ratio = mode.intake_open_exhaust_Pa / mode.intake_open_manifold_Pa
    if overlap_s > SI_EGR_MINIMUM_OVERLAP_S && ratio > SI_EGR_MINIMUM_RATIO
        return min(SI_EGR_GAIN / SI_EGR_NORM_S * overlap_s * (ratio^(1 / SI_EGR_GAMMA) - 1), SI_EGR_MAXIMUM)
    end
    return 0.0
end

function NuriSystem.apply_event!(x, cylinder::SICombustionCylinder, u, t, index, mode)
    angle_deg = u[6]
    speed = u[7]
    pressure, temperature, _, _ = si_cylinder_state(cylinder, mode, angle_deg, speed, u[5], t)
    if index == 1
        # 360°: 두 번째 회전. 밸브 시기 변화를 반영한다.
        mode.phase = 2
        mode.intake_open_deg = si_wrap(720 - cylinder.intake_open_deg - u[3])
        mode.intake_close_deg = 180 + cylinder.intake_close_deg - u[3]
        mode.exhaust_open_deg = 540 - cylinder.exhaust_open_deg + u[4]
        mode.exhaust_close_deg = si_wrap(cylinder.exhaust_close_deg + u[4])
    elseif index == 2
        # 720° → 0°: 첫 회전. 늦은 IVC 역류 계수.
        mode.phase = 1
        mode.backflow_factor = clamp((360 - mode.intake_close_deg) / (360 - SI_BACKFLOW_ANGLE_DEG), 0.0, 1.0)
    elseif index == 3
        mode.intake_open_time_s = t
        mode.intake_open_manifold_Pa = u[5]
        mode.intake_open_exhaust_Pa = si_exhaust_pressure(cylinder, speed)
    elseif index == 4
        si_intake_close!(mode, cylinder, u, t)
    elseif index == 5
        mode.exhaust_open_time_s = t
        mode.exhaust_open_temperature_K = temperature
    elseif index == 6
        mode.exhaust_close_time_s = t
        mode.exhaust_close_pressure_Pa = pressure
        mode.exhaust_close_temperature_K = temperature
        mode.exhaust_close_volume_m3 = si_cylinder_volume(cylinder, mode.exhaust_close_deg)[1]
    elseif index == 7
        mode.residual_fraction = si_residual_fraction(mode)
    elseif index == 8
        mode.burning = false
        mode.spark_deg = -100.0
        mode.burn_volume_m3 = 0.0
        mode.temperature_rise_K = 0.0
        mode.burn_temperature_K = 0.0
        mode.burn_pressure_Pa = 0.0
    elseif index == 9
        mode.air_flow_kg_s = 0.0
    elseif index == 10
        if !mode.fire_high
            si_ignite!(mode, cylinder, u, t)
        end
        mode.fire_high = true
    else
        mode.fire_high = false
    end
    si_update_chart!(mode, angle_deg, speed)
    return nothing
end

# 다른 블록의 사건으로 fire가 계단처럼 오르내리면 여기서 점화를 처리한다.
function NuriSystem.after_events!(x, cylinder::SICombustionCylinder, u, t, mode)
    high = u[1] > 0.5
    if high && !mode.fire_high
        mode.fire_high = true
        si_ignite!(mode, cylinder, u, t)
        return true
    end
    if !high
        mode.fire_high = false
    end
    return false
end

"""
    si_initial_chart(mode, angle_deg, speed_rad_s)

시작 크랭크각 ca₀와 속도로 처음 모드를 고른다. 어느 조건도 맞지 않으면 느린 흡기 (1)다.
"""
function si_initial_chart(mode, angle_deg, speed_rad_s)
    ivo = mode.intake_open_deg
    ivc = mode.intake_close_deg
    evo = mode.exhaust_open_deg
    evc = mode.exhaust_close_deg
    offset = speed_rad_s < SI_SLOW_HIGH_RAD_S ? 0 : 9
    θ = angle_deg
    if (ivo <= 360 && ivo <= θ && θ < ivc) || (ivo > 360 && ivo <= θ)
        return SI_SLOW_INTAKE + offset
    elseif ivc <= θ && θ < evo
        return SI_SLOW_COMPRESSION + offset
    elseif (ivo <= 360 && evo <= θ) || (ivo > 360 && evo <= θ && θ < ivo)
        return SI_SLOW_EXHAUST + offset
    elseif ivo > 360 && evc > 360 && evc < θ && θ < ivo
        return 7 + offset
    elseif ivo <= 360 && evc > 360 && (evc < θ || θ < ivo)
        return 8 + offset
    elseif ivo <= 360 && evc <= 360 && evc < θ && θ < ivo
        return 9 + offset
    end
    # 겹침 구간 (예: ca₀ = 0, IVO 705° ~ EVC 10°)은 조건 목록에 없어 첫 모드 (느린 흡기)로 시작한다
    # (PC MATLAB 탐침: ω₀ = 2000 rpm에서도 모드 1).
    return SI_SLOW_INTAKE
end

function NuriSystem.start_mode!(mode, cylinder::SICombustionCylinder, x, u, t, x_probe, u_probe, t_probe)
    angle_deg = u[6]
    mode.phase = angle_deg < 360 ? 1 : 2
    mode.chart = si_initial_chart(mode, angle_deg, u[7])
    mode.fire_high = u[1] > 0.5
    mode.air_fuel_ratio = cylinder.injection_input ? SI_STOICHIOMETRIC_AFR : u[2]
    return nothing
end
