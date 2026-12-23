# 작업 505j (lib_fluid_systems): Hydraulics (SH) 실린더 10종, 축압기 2종, 저장조.
# SH 원본은 모두 암호화 (.sscp)다. 식과 내부 구성은 PC Simscape 탐침 (docs/reports/505j-sh-cylinders-probe.md)에서 찾았다.
# 압력은 계기 압력 [Pa], 유량은 부피 유량 [m³/s]다.
# 완전한 실린더, 회전 작동기, H-G 작동기는 Foundation 유압 변환기 (`HydroMechanicalConverter`)와 Hard Stop으로 펼친다.
# 단순 실린더, 쿠션, 마찰, 원심력, 축압기, 저장조는 식 하나짜리 부품이다.

# SH 정지 장치 방식 번호 (1, 2, 3)와 이름.
const SH_HARD_STOP_MODELS = (:smooth, :full_undamped, :full_damped)

function sh_hard_stop_model(model)
    if model isa Integer
        if model < 1 || model > 3
            throw(ArgumentError("hard_stop_model must be 1, 2, or 3"))
        end
        return SH_HARD_STOP_MODELS[model]
    end
    if !isa(model, Symbol) || model ∉ SH_HARD_STOP_MODELS
        throw(ArgumentError("hard_stop_model must be :smooth, :full_undamped, or :full_damped"))
    end
    return model
end

# 이중수와 실수 모두에 쓰는 max(x, 0), min(x, 0).
@inline function sh_positive_part(x)
    if x > 0
        return x
    end
    return zero(x)
end

@inline function sh_negative_part(x)
    if x < 0
        return x
    end
    return zero(x)
end

actuator_heat_port(::HydroMechanicalConverter) = false
domain_of(::HydroMechanicalConverter{D}) where {D} = D

"""
    SHCylinderAssembly

SH 완전한 실린더, 회전 작동기, H-G 작동기를 펼치는 묶음이다. `actuator`는 `FluidActuator` (방 변환기와 Hard Stop),
`leakage`는 회전 작동기의 선형 누설 저항 (없으면 `nothing`), `sensor`는 위치 출력용 `TranslationalMotionSensor`
(없으면 `nothing`)다. `grounded`이면 기계 기준 C를 접지에 둔다 (회전 작동기).
"""
struct SHCylinderAssembly{A, L, S}
    actuator::A
    leakage::L
    sensor::S
    grounded::Bool
end

# 압축성이 있는 SH 유압 방 변환기. z(0) = position, s = orientation.
function sh_chamber(domain, factor, orientation, position, dead_volume_m3, specific_heat_ratio, initial_pressure_Pa)
    if domain === MechanicalTranslational
        return TranslationalHydroMechanicalConverter(; piston_area_m2=factor, orientation, compressibility=true,
            initial_position_m=position, dead_volume_m3, specific_heat_ratio, initial_pressure_Pa)
    end
    return RotationalHydroMechanicalConverter(; displacement_m3_rad=factor, orientation, compressibility=true,
        initial_angle_rad=position, dead_volume_m3, specific_heat_ratio, initial_pressure_Pa)
end

"""
    SHHardStop

SH 실린더의 Hard Stop이다. `TranslationalHardStop` 또는 `RotationalHardStop` (`:smooth`, `:full_undamped`,
`:full_damped`)을 감싸고, 접촉 모드에서 벗어나는 감시 함수 (1번)만 1e-12 (m 또는 rad) 늦춘다.
공통 사건 처리는 처음 시작에서 0에서 커지는 감시 함수를 사건으로 보지 않는다. 그래서 행정 끝 (z(0) = 0, 기본값)에서
시작한 피스톤은 접촉 모드에 남아, 반대쪽 끝의 진입 사건을 놓친다. 늦춘 감시 함수는 −1e-12에서 시작해 이 문제가 없다.
늦춘 구간의 힘 차이는 k·1e-12 이하다.
"""
struct SHHardStop{H <: Component} <: Component
    stop::H
end

const SH_STOP_EXIT_OFFSET = 1e-12

port_domains(stop::SHHardStop) = port_domains(stop.stop)
component_states(stop::SHHardStop) = component_states(stop.stop)
initial_states(stop::SHHardStop) = initial_states(stop.stop)
is_linear(stop::SHHardStop) = is_linear(stop.stop)
component_internals(stop::SHHardStop) = component_internals(stop.stop)
component_guards(stop::SHHardStop) = component_guards(stop.stop)
guard_directions(stop::SHHardStop) = guard_directions(stop.stop)
initial_mode(stop::SHHardStop) = initial_mode(stop.stop)
next_mode(stop::SHHardStop, mode, guard) = next_mode(stop.stop, mode, guard)

@inline function evaluate!(residual, jacobian, stop::SHHardStop, view, point, mode)
    return evaluate!(residual, jacobian, stop.stop, view, point, mode)
end

@inline function state_derivatives!(dx, stop::SHHardStop, view, point, mode)
    return state_derivatives!(dx, stop.stop, view, point, mode)
end

@inline function guards!(guard_values, stop::SHHardStop, view, point, mode)
    guards!(guard_values, stop.stop, view, point, mode)
    if mode != 0
        guard_values[view.guards[1]] -= SH_STOP_EXIT_OFFSET
    end
    return nothing
end

function sh_stop(domain, lower, upper, model, stiffness, damping, transition, initial)
    return SHHardStop(sh_bare_stop(domain, lower, upper, model, stiffness, damping, transition, initial))
end

function sh_bare_stop(domain, lower, upper, model, stiffness, damping, transition, initial)
    if domain === MechanicalTranslational
        return TranslationalHardStop(; upper_bound_m=upper, lower_bound_m=lower, model, upper_stiffness_N_m=stiffness,
            lower_stiffness_N_m=stiffness, upper_damping_N_s_m=damping, lower_damping_N_s_m=damping,
            transition_m=transition, initial_position_m=initial)
    end
    return RotationalHardStop(; upper_bound_rad=upper, lower_bound_rad=lower, model, upper_stiffness_N_m_rad=stiffness,
        lower_stiffness_N_m_rad=stiffness, upper_damping_N_m_s_rad=damping, lower_damping_N_m_s_rad=damping,
        transition_rad=transition, initial_angle_rad=initial)
end

# 방 1개 또는 2개의 SH 실린더 (회전 작동기)를 만든다. factors = (F_A, F_B), dead = (V_A, V_B), pressures = (p_A, p_B).
# 방 A: z_A = z, 방향 s. 방 B: z_B = L − z, 방향 −s. Hard Stop은 x = s z에 [0, L] (s = +1) 또는 [−L, 0]을 둔다.
function sh_cylinder_actuator(domain, chamber_count, factors, stroke, dead_volumes, initial_position, initial_pressures,
        specific_heat_ratio, orientation, hard_stop_model, stiffness, damping, transition)
    sign = actuator_orientation_sign(orientation)
    stroke = positive_liquid_parameter(stroke, :stroke)
    if initial_position < 0 || initial_position > stroke
        throw(ArgumentError("initial position must lie within the stroke"))
    end
    model = sh_hard_stop_model(hard_stop_model)
    opposite = sign > 0 ? :negative : :positive
    chamber_a = sh_chamber(domain, factors[1], orientation, initial_position, dead_volumes[1], specific_heat_ratio,
        initial_pressures[1])
    if chamber_count == 1
        chambers = (chamber_a,)
    else
        chamber_b = sh_chamber(domain, factors[2], opposite, stroke - initial_position, dead_volumes[2],
            specific_heat_ratio, initial_pressures[2])
        chambers = (chamber_a, chamber_b)
    end
    lower, upper = actuator_bounds(sign, stroke)
    stop = sh_stop(domain, lower, upper, model, stiffness, damping, transition, sign * initial_position)
    return FluidActuator{domain, chamber_count, typeof(chambers), typeof(stop)}(chambers, stop)
end

"""
    HydraulicSingleActingCylinder(; area_m2=1e-3, stroke_m=0.1, dead_volume_m3=1e-4, initial_position_m=0,
        initial_pressure_Pa=0, specific_heat_ratio=1.4, stiffness_N_m=1e6, damping_N_s_m=150, hard_stop_model=:smooth,
        transition_m=1e-4, orientation=:positive)

SH Single-Acting Hydraulic Cylinder다. 포트 (A, R, C). 유압 변환기 (압축성 켬) 1개, Hard Stop, 위치 센서로 펼친다.
s = ±1, v = v_R − v_C, z = s x는 덮개 A에서 잰 피스톤 거리 (z(0) = 시작 위치)다.
V_A = max(V_dead + S z, V_dead), q_A = (ρ/ρ₀) S dz/dt + V d(ρ/ρ₀)/dp dp/dt, C에서 R로 미는 힘 s S p_A.
정지 장치는 0 ≤ z ≤ L (`hard_stop_model` 1 `:smooth`, 2 `:full_undamped`, 3 `:full_damped`).
위치 센서 `name/sensor`의 출력 (v, x)의 x가 Simscape 출력 P다 (x(0) = s z(0)).
Simscape와 다른 점: 위치 입력 방식 (`displacement_spec` = InputSignal)은 없다.
검사: S, L > 0, V_dead > 0, 0 ≤ z(0) ≤ L, k ≥ 1, p(0) > −p_atm.
"""
function HydraulicSingleActingCylinder(; area_m2=1e-3, stroke_m=0.1, dead_volume_m3=1e-4, initial_position_m=0,
        initial_pressure_Pa=0, specific_heat_ratio=1.4, stiffness_N_m=1e6, damping_N_s_m=150, hard_stop_model=:smooth,
        transition_m=1e-4, orientation=:positive)
    actuator = sh_cylinder_actuator(MechanicalTranslational, 1, (area_m2,), stroke_m, (dead_volume_m3,),
        initial_position_m, (initial_pressure_Pa,), specific_heat_ratio, orientation, hard_stop_model, stiffness_N_m,
        damping_N_s_m, transition_m)
    sensor = TranslationalMotionSensor(; initial_position_m=actuator_orientation_sign(orientation) * initial_position_m)
    return SHCylinderAssembly(actuator, nothing, sensor, false)
end

"""
    HydraulicDoubleActingCylinder(; area_A_m2=1e-3, area_B_m2=0.5e-3, stroke_m=0.1, dead_volume_A_m3=1e-4,
        dead_volume_B_m3=1e-4, initial_position_m=0, initial_pressure_A_Pa=0, initial_pressure_B_Pa=0,
        specific_heat_ratio=1.4, stiffness_N_m=1e6, damping_N_s_m=150, hard_stop_model=:smooth, transition_m=1e-4,
        orientation=:positive)

SH Double-Acting Hydraulic Cylinder다. 포트 (A, B, R, C). 방 A는 단동 실린더와 같다.
방 B: V_B = max(V_dead,B + S_B (L − z), V_dead,B), C에서 R로 미는 힘 −s S_B p_B.
Simscape와 다른 점: 위치 입력 방식은 없다. 위치 출력이 없다 (Simscape 블록에도 없다).
"""
function HydraulicDoubleActingCylinder(; area_A_m2=1e-3, area_B_m2=0.5e-3, stroke_m=0.1, dead_volume_A_m3=1e-4,
        dead_volume_B_m3=1e-4, initial_position_m=0, initial_pressure_A_Pa=0, initial_pressure_B_Pa=0,
        specific_heat_ratio=1.4, stiffness_N_m=1e6, damping_N_s_m=150, hard_stop_model=:smooth, transition_m=1e-4,
        orientation=:positive)
    actuator = sh_cylinder_actuator(MechanicalTranslational, 2, (area_A_m2, area_B_m2), stroke_m,
        (dead_volume_A_m3, dead_volume_B_m3), initial_position_m, (initial_pressure_A_Pa, initial_pressure_B_Pa),
        specific_heat_ratio, orientation, hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m)
    return SHCylinderAssembly(actuator, nothing, nothing, false)
end

# 회전 작동기의 누설 저항 R = 1/K_leak. K_leak = 0이면 누설 부품을 두지 않는다.
function sh_leakage(leakage_coefficient)
    leakage_coefficient = liquid_parameter(leakage_coefficient, :leakage_coefficient_m3_s_Pa)
    if leakage_coefficient < 0
        throw(ArgumentError("leakage_coefficient_m3_s_Pa must be nonnegative"))
    end
    if leakage_coefficient == 0
        return nothing
    end
    return LinearHydraulicResistance(; resistance_Pa_s_m3=1 / leakage_coefficient)
end

"""
    HydraulicSingleActingRotaryActuator(; displacement_m3_rad=4.5e-5, stroke_rad=5.1, dead_volume_m3=1e-4,
        initial_angle_rad=0, leakage_coefficient_m3_s_Pa=1e-14, specific_heat_ratio=1.4, stiffness_N_m_rad=1e6,
        damping_N_m_s_rad=150, hard_stop_model=:smooth, transition_rad=1e-3, orientation=:positive)

SH Single-Acting Rotary Actuator다. 포트 (A, S). 축 기준은 접지다.
회전 유압 변환기 (압축성 켬, 시작 압력 0), 회전 Hard Stop, A에서 대기로 가는 누설 q = K_leak p_A로 펼친다.
z = s θ (z(0) = 시작 각), V = max(V_dead + D z, V_dead), 정지 장치 0 ≤ z ≤ L.
"""
function HydraulicSingleActingRotaryActuator(; displacement_m3_rad=4.5e-5, stroke_rad=5.1, dead_volume_m3=1e-4,
        initial_angle_rad=0, leakage_coefficient_m3_s_Pa=1e-14, specific_heat_ratio=1.4, stiffness_N_m_rad=1e6,
        damping_N_m_s_rad=150, hard_stop_model=:smooth, transition_rad=1e-3, orientation=:positive)
    actuator = sh_cylinder_actuator(MechanicalRotational, 1, (displacement_m3_rad,), stroke_rad, (dead_volume_m3,),
        initial_angle_rad, (0.0,), specific_heat_ratio, orientation, hard_stop_model, stiffness_N_m_rad,
        damping_N_m_s_rad, transition_rad)
    return SHCylinderAssembly(actuator, sh_leakage(leakage_coefficient_m3_s_Pa), nothing, true)
end

"""
    HydraulicDoubleActingRotaryActuator(; displacement_m3_rad=4.5e-5, stroke_rad=5.1, dead_volume_A_m3=1e-4,
        dead_volume_B_m3=1e-4, initial_angle_rad=0, leakage_coefficient_m3_s_Pa=1e-14, specific_heat_ratio=1.4,
        stiffness_N_m_rad=1e6, damping_N_m_s_rad=150, hard_stop_model=:smooth, transition_rad=1e-3,
        orientation=:positive)

SH Double-Acting Rotary Actuator다. 포트 (A, B, S). 두 방의 변위 D가 같다. 방 B는 V_B = max(V_dead,B + D (L − z), V_dead,B).
누설은 A에서 B로 q = K_leak (p_A − p_B)다. 나머지는 단동과 같다.
"""
function HydraulicDoubleActingRotaryActuator(; displacement_m3_rad=4.5e-5, stroke_rad=5.1, dead_volume_A_m3=1e-4,
        dead_volume_B_m3=1e-4, initial_angle_rad=0, leakage_coefficient_m3_s_Pa=1e-14, specific_heat_ratio=1.4,
        stiffness_N_m_rad=1e6, damping_N_m_s_rad=150, hard_stop_model=:smooth, transition_rad=1e-3,
        orientation=:positive)
    actuator = sh_cylinder_actuator(MechanicalRotational, 2, (displacement_m3_rad, displacement_m3_rad), stroke_rad,
        (dead_volume_A_m3, dead_volume_B_m3), initial_angle_rad, (0.0, 0.0), specific_heat_ratio, orientation,
        hard_stop_model, stiffness_N_m_rad, damping_N_m_s_rad, transition_rad)
    return SHCylinderAssembly(actuator, sh_leakage(leakage_coefficient_m3_s_Pa), nothing, true)
end

"""
    HydraulicGasActuator(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_B_m2=1e-3, stroke_m=0.1,
        initial_position_m=0, compressibility=false, dead_volume_A_m3=1e-4, specific_heat_ratio=1.4,
        initial_pressure_A_Pa=0, dead_volume_B_m3=1e-4, initial_pressure_B_Pa=101325, initial_temperature_B_K=293.15,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e6,
        damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        orientation=:positive, measurement=:from_A)

SH Double-Acting Actuator (H-G)다. 포트 (A, B, R, C, H). 방 A는 유압 변환기 (계기 압력, 압축성 선택),
방 B는 Foundation 기체 변환기 (`TranslationalMechanicalConverterG`, 포트 B 면적 `area_B_m2`, 절대 압력)다.
`DoubleActingActuatorGIL`과 구성이 같고 방 A만 다르다. z(0) = 시작 위치, 정지 장치 0 ≤ z ≤ L.
위치 센서 `name/sensor`의 x가 Simscape 출력 p_out이다: `:from_A`는 x (x(0) = s z(0)), `:from_zero`는 x − x(0).
"""
function HydraulicGasActuator(; piston_area_A_m2=0.01, piston_area_B_m2=0.01, area_B_m2=1e-3, stroke_m=0.1,
        initial_position_m=0, compressibility=false, dead_volume_A_m3=1e-4, specific_heat_ratio=1.4,
        initial_pressure_A_Pa=0, dead_volume_B_m3=1e-4, initial_pressure_B_Pa=101325, initial_temperature_B_K=293.15,
        environment_spec=:atmospheric, environment_pressure_Pa=101325, hard_stop_model=:smooth, stiffness_N_m=1e6,
        damping_N_s_m=150, transition_m=1e-4, restitution=0.7, velocity_tolerance_m_s=0.001, force_tolerance_N=0.001,
        orientation=:positive, measurement=:from_A)
    sign = actuator_orientation_sign(orientation)
    measurement = liquid_choice(measurement, :measurement, (:from_A, :from_zero))
    hard_stop_model = sh_hard_stop_model(hard_stop_model)
    function make_chamber(k, chamber_orientation, displacement)
        if k == 1
            return TranslationalHydroMechanicalConverter(; piston_area_m2=piston_area_A_m2,
                orientation=chamber_orientation, compressibility, initial_position_m=sign * displacement,
                dead_volume_m3=dead_volume_A_m3, specific_heat_ratio, initial_pressure_Pa=initial_pressure_A_Pa)
        end
        return TranslationalMechanicalConverterG(; interface_area_m2=piston_area_B_m2, dead_volume_m3=dead_volume_B_m3,
            area_A_m2=area_B_m2, orientation=chamber_orientation, initial_displacement_m=displacement,
            environment_spec, environment_pressure_Pa, initial_pressure_Pa=initial_pressure_B_Pa,
            initial_temperature_K=initial_temperature_B_K)
    end
    initial_displacement = sign * initial_position_m
    linear_stop = linear_stop_maker(hard_stop_model, stiffness_N_m, damping_N_s_m, transition_m, initial_displacement,
        restitution, velocity_tolerance_m_s, force_tolerance_N)
    make_stop = (lower, upper) -> SHHardStop(linear_stop(lower, upper))
    actuator = fluid_actuator(make_chamber, 2, stroke_m, orientation, initial_displacement, make_stop)
    sensor_start = measurement === :from_A ? initial_displacement : 0.0
    return SHCylinderAssembly(actuator, nothing, TranslationalMotionSensor(; initial_position_m=sensor_start), false)
end

"""
    add_component!(network::PhysicalNetwork, name, block::SHCylinderAssembly, ports...)

SH 실린더 묶음을 `name/A` (`name/B`), `name/stop`, (`name/leak`), (`name/sensor`)로 펼쳐 더한다.
ports: 단동 실린더 (a, r, c), 복동 (a, b, r, c), H-G (a, b, r, c, h), 회전 단동 (a, s), 회전 복동 (a, b, s).
더한 부품 번호의 벡터를 반환한다.
"""
function add_component!(network::PhysicalNetwork, name::AbstractString, block::SHCylinderAssembly,
        ports::AbstractString...)
    if block.grounded
        ports = (ports..., "ground")
    end
    indices = add_component!(network, name, block.actuator, ports...)
    chamber_count = length(block.actuator.chambers)
    r = ports[chamber_count + 1]
    c = ports[chamber_count + 2]
    if block.leakage !== nothing
        other = chamber_count == 2 ? ports[2] : "ground"
        push!(indices, add_component!(network, "$name/leak", block.leakage, ports[1], other))
    end
    if block.sensor !== nothing
        push!(indices, add_component!(network, "$name/sensor", block.sensor, r, c))
    end
    return indices
end

"""
    HydraulicSimpleCylinder

SH 단순 실린더다. N = 1은 Single-Acting Hydraulic Cylinder (Simple) (포트 A, R, C, 출력 x),
N = 2는 Double-Acting Hydraulic Cylinder (Simple) (포트 A, B, R, C)다.
"""
struct HydraulicSimpleCylinder{N} <: Component
    area_A_m2::Float64
    area_B_m2::Float64
    stroke_m::Float64
    initial_position_m::Float64
    penetration_coefficient_N_s_m2::Float64
    orientation::Float64
end

"""
    HydraulicSingleActingSimpleCylinder(; area_m2=5e-4, stroke_m=0.1, initial_position_m=0,
        penetration_coefficient_N_s_m2=1e12, orientation=:positive)

SH Single-Acting Hydraulic Cylinder (Simple)이다. 포트 (A, R, C). 상태 x (x(0) = s z(0)), dx/dt = v = v_R − v_C.
z = s x, w = s v. A로 들어가는 유량 q_A = s S v, C에서 R로 미는 힘 F = s (S p_A + F_stop).
F_stop = −K_p (z − L) w (z > L, w > 0), K_p z w (z < 0, w < 0), 그 밖에는 0. 출력은 x (부호를 바꾸지 않는다).
압축성과 사체적이 없다. 정지 힘은 침투 속도에 비례하므로 멈춘 피스톤을 밀어내지 않는다.
검사: S, L, K_p > 0, 0 ≤ z(0) ≤ L.
"""
function HydraulicSingleActingSimpleCylinder(; area_m2=5e-4, stroke_m=0.1, initial_position_m=0,
        penetration_coefficient_N_s_m2=1e12, orientation=:positive)
    return sh_simple_cylinder(1, area_m2, 0.0, stroke_m, initial_position_m, penetration_coefficient_N_s_m2,
        orientation)
end

"""
    HydraulicDoubleActingSimpleCylinder(; area_A_m2=1e-3, area_B_m2=0.5e-3, stroke_m=0.1, initial_position_m=0,
        penetration_coefficient_N_s_m2=1e12, orientation=:positive)

SH Double-Acting Hydraulic Cylinder (Simple)이다. 포트 (A, B, R, C). 단동 식에 방 B를 더한다:
B에서 나가는 유량 s S_B v, 힘 F = s (S_A p_A − S_B p_B + F_stop). 출력은 없다.
"""
function HydraulicDoubleActingSimpleCylinder(; area_A_m2=1e-3, area_B_m2=0.5e-3, stroke_m=0.1, initial_position_m=0,
        penetration_coefficient_N_s_m2=1e12, orientation=:positive)
    area_B_m2 = positive_liquid_parameter(area_B_m2, :area_B_m2)
    return sh_simple_cylinder(2, area_A_m2, area_B_m2, stroke_m, initial_position_m, penetration_coefficient_N_s_m2,
        orientation)
end

function sh_simple_cylinder(chamber_count, area_A_m2, area_B_m2, stroke_m, initial_position_m, penetration, orientation)
    area_A_m2 = positive_liquid_parameter(area_A_m2, :area_m2)
    stroke_m = positive_liquid_parameter(stroke_m, :stroke_m)
    penetration = positive_liquid_parameter(penetration, :penetration_coefficient_N_s_m2)
    initial_position_m = liquid_parameter(initial_position_m, :initial_position_m)
    if initial_position_m < 0 || initial_position_m > stroke_m
        throw(ArgumentError("initial_position_m must lie within the stroke"))
    end
    sign = actuator_orientation_sign(orientation)
    return HydraulicSimpleCylinder{chamber_count}(area_A_m2, area_B_m2, stroke_m, initial_position_m, penetration, sign)
end

function port_domains(::HydraulicSimpleCylinder{N}) where {N}
    if N == 1
        return (Hydraulic, MechanicalTranslational, MechanicalTranslational)
    end
    return (Hydraulic, Hydraulic, MechanicalTranslational, MechanicalTranslational)
end

component_states(::HydraulicSimpleCylinder) = 1
component_outputs(::HydraulicSimpleCylinder{N}) where {N} = N == 1 ? 1 : 0
initial_states(cylinder::HydraulicSimpleCylinder) = [cylinder.orientation * cylinder.initial_position_m]
is_linear(::HydraulicSimpleCylinder) = false
has_state_dependent_coefficients(::HydraulicSimpleCylinder) = true

"""
    simple_cylinder_stop_force(cylinder, position, velocity)

단순 실린더의 정지 힘 F_stop [N]이다. position은 x, velocity는 v (이중수여도 된다).
"""
function simple_cylinder_stop_force(cylinder::HydraulicSimpleCylinder, position, velocity)
    distance = cylinder.orientation * position
    speed = cylinder.orientation * velocity
    if distance > cylinder.stroke_m && speed > 0
        return -cylinder.penetration_coefficient_N_s_m2 * (distance - cylinder.stroke_m) * speed
    end
    if distance < 0 && speed < 0
        return cylinder.penetration_coefficient_N_s_m2 * distance * speed
    end
    return zero(speed)
end

@inline function evaluate!(residual, jacobian, cylinder::HydraulicSimpleCylinder{N}, view, point, mode) where {N}
    sign = cylinder.orientation
    position = state(point, view, 1)
    if N == 1
        pressure_A, speed_R, speed_C = seed_duals((across(point, view, 1), across(point, view, 2),
            across(point, view, 3)))
        velocity = speed_R - speed_C
        force = sign * (cylinder.area_A_m2 * pressure_A + simple_cylinder_stop_force(cylinder, position, velocity))
        nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3))
        # A로 들어가는 유량, R에서 C로 흐르는 힘 −F.
        stamp_sh_flows!(residual, jacobian, nodes, (sign * cylinder.area_A_m2 * velocity, -force, force))
        return nothing
    end
    pressure_A, pressure_B, speed_R, speed_C = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4)))
    velocity = speed_R - speed_C
    force = sign * (cylinder.area_A_m2 * pressure_A - cylinder.area_B_m2 * pressure_B +
        simple_cylinder_stop_force(cylinder, position, velocity))
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4))
    flows = (sign * cylinder.area_A_m2 * velocity, -sign * cylinder.area_B_m2 * velocity, -force, force)
    stamp_sh_flows!(residual, jacobian, nodes, flows)
    return nothing
end

function state_derivatives!(dx, ::HydraulicSimpleCylinder{N}, view, point, mode) where {N}
    dx[view.states[1]] = across(point, view, N + 1) - across(point, view, N + 2)
    return nothing
end

function component_outputs!(y, cylinder::HydraulicSimpleCylinder{N}, view, point, mode) where {N}
    if N == 1
        y[view.outputs[1]] = state(point, view, 1)
    end
    return nothing
end

# SH 쿠션 오리피스: q = C_d A √(2/ρ) Δp/(Δp² + p_cr²)^(1/4), p_cr = ((p_A + p_B)/2 + p_atm)(1 − 0.999).
const SH_CUSHION_LAMINAR_PRESSURE_RATIO = 0.999

@inline function sh_cushion_orifice_flow(discharge_coefficient, area_m2, density, pressure_A, pressure_B)
    drop = pressure_A - pressure_B
    transition = ((pressure_A + pressure_B) / 2 + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA) *
        (1 - SH_CUSHION_LAMINAR_PRESSURE_RATIO)
    return discharge_coefficient * area_m2 * sqrt(2 / density) * drop / (drop^2 + transition^2)^(1 / 4)
end

"""
    HydraulicCylinderCushion(; piston_area_m2=1e-4, initial_position_m=0, orientation=:positive, orifice_area_m2=1e-6,
        orifice_discharge_coefficient=0.7, opening_table_m=[-2, 10, 11, 89, 90, 102] mm,
        area_table_m2=[0.004, 0.006, 9, 9, 9, 9] cm², interpolation=:linear, extrapolation=:linear,
        variable_discharge_coefficient=0.7, variable_leakage_area_m2=1e-12, check_area_m2=1e-4,
        check_cracking_pressure_Pa=0.5e5, check_opening_pressure_Pa=1.5e5, check_discharge_coefficient=0.7,
        check_leakage_area_m2=1e-12)

SH Cylinder Cushion이다. 포트 (A, B, R, C). 상태 x (x(0) = 시작 위치), dx/dt = v = v_R − v_C.
A에서 B로 병렬 유량 3개 (모두 `sh_cushion_orifice_flow`, 층류 경계는 압력비 0.999):
1. 고정 오리피스 A = A_orifice.
2. 가변 오리피스 A = max(표(x), A_leak). 표는 x로 읽는다 (방향 `:negative`에서도 부호를 바꾸지 않는다).
3. 체크 밸브 A = clamp(A_leak + (A_max − A_leak)(Δp − p_crack)/(p_open − p_crack), A_leak, A_max), Δp = p_A − p_B.
플런저 (압축성 없는 변환기): A로 s S v가 들어가고, C에서 R로 힘 s S p_A를 민다.
Simscape 대화 상자의 임계 Reynolds 수 3개는 결과에 영향이 없어 매개변수로 두지 않는다.
검사: 면적, C_d > 0, p_open > p_crack, 표 길이 같고 2점 이상.
"""
struct HydraulicCylinderCushion{C} <: Component
    piston_area_m2::Float64
    initial_position_m::Float64
    orientation::Float64
    orifice_area_m2::Float64
    orifice_discharge_coefficient::Float64
    area_curve::C
    variable_discharge_coefficient::Float64
    variable_leakage_area_m2::Float64
    check_area_m2::Float64
    check_cracking_pressure_Pa::Float64
    check_opening_pressure_Pa::Float64
    check_discharge_coefficient::Float64
    check_leakage_area_m2::Float64
    fluid::HydraulicFluid
end

function HydraulicCylinderCushion(; piston_area_m2=1e-4, initial_position_m=0, orientation=:positive,
        orifice_area_m2=1e-6, orifice_discharge_coefficient=0.7,
        opening_table_m=[-2, 10, 11, 89, 90, 102] .* 1e-3, area_table_m2=[0.004, 0.006, 9, 9, 9, 9] .* 1e-4,
        interpolation=:linear, extrapolation=:linear, variable_discharge_coefficient=0.7,
        variable_leakage_area_m2=1e-12, check_area_m2=1e-4, check_cracking_pressure_Pa=0.5e5,
        check_opening_pressure_Pa=1.5e5, check_discharge_coefficient=0.7, check_leakage_area_m2=1e-12)
    piston_area_m2 = positive_liquid_parameter(piston_area_m2, :piston_area_m2)
    orifice_area_m2 = positive_liquid_parameter(orifice_area_m2, :orifice_area_m2)
    check_area_m2 = positive_liquid_parameter(check_area_m2, :check_area_m2)
    for (value, name) in ((orifice_discharge_coefficient, :orifice_discharge_coefficient),
            (variable_discharge_coefficient, :variable_discharge_coefficient),
            (check_discharge_coefficient, :check_discharge_coefficient),
            (variable_leakage_area_m2, :variable_leakage_area_m2), (check_leakage_area_m2, :check_leakage_area_m2))
        positive_liquid_parameter(value, name)
    end
    if check_opening_pressure_Pa <= check_cracking_pressure_Pa
        throw(ArgumentError("check_opening_pressure_Pa must exceed check_cracking_pressure_Pa"))
    end
    if check_leakage_area_m2 >= check_area_m2
        throw(ArgumentError("check_leakage_area_m2 must be less than check_area_m2"))
    end
    if length(opening_table_m) != length(area_table_m2) || length(opening_table_m) < 2
        throw(ArgumentError("opening_table_m and area_table_m2 need the same length of at least 2"))
    end
    curve = sh_loss_curve(Float64.(collect(opening_table_m)), Float64.(collect(area_table_m2)), interpolation,
        extrapolation)
    return HydraulicCylinderCushion(piston_area_m2, Float64(initial_position_m), actuator_orientation_sign(orientation),
        orifice_area_m2, Float64(orifice_discharge_coefficient), curve, Float64(variable_discharge_coefficient),
        Float64(variable_leakage_area_m2), check_area_m2, Float64(check_cracking_pressure_Pa),
        Float64(check_opening_pressure_Pa), Float64(check_discharge_coefficient), Float64(check_leakage_area_m2),
        DEFAULT_HYDRAULIC_FLUID)
end

function with_domain_parameters(cushion::HydraulicCylinderCushion, port_parameters)
    return HydraulicCylinderCushion(cushion.piston_area_m2, cushion.initial_position_m, cushion.orientation,
        cushion.orifice_area_m2, cushion.orifice_discharge_coefficient, cushion.area_curve,
        cushion.variable_discharge_coefficient, cushion.variable_leakage_area_m2, cushion.check_area_m2,
        cushion.check_cracking_pressure_Pa, cushion.check_opening_pressure_Pa, cushion.check_discharge_coefficient,
        cushion.check_leakage_area_m2, port_parameters[1])
end

port_domains(::HydraulicCylinderCushion) = (Hydraulic, Hydraulic, MechanicalTranslational, MechanicalTranslational)
component_states(::HydraulicCylinderCushion) = 1
initial_states(cushion::HydraulicCylinderCushion) = [cushion.initial_position_m]
is_linear(::HydraulicCylinderCushion) = false
has_state_dependent_coefficients(::HydraulicCylinderCushion) = true

"""
    cylinder_cushion_flows(cushion, pressure_A, pressure_B, position) -> (q_fixed, q_variable, q_check)

쿠션의 세 유량 (A에서 B로) [m³/s]다. 식은 `HydraulicCylinderCushion`에 있다.
"""
function cylinder_cushion_flows(cushion::HydraulicCylinderCushion, pressure_A, pressure_B, position)
    density = cushion.fluid.density_kg_m3
    fixed = sh_cushion_orifice_flow(cushion.orifice_discharge_coefficient, cushion.orifice_area_m2, density,
        pressure_A, pressure_B)
    table_area = curve_value(cushion.area_curve, position)
    variable_area = max(table_area, cushion.variable_leakage_area_m2)
    variable = sh_cushion_orifice_flow(cushion.variable_discharge_coefficient, variable_area, density, pressure_A,
        pressure_B)
    leak = cushion.check_leakage_area_m2
    fraction = (pressure_A - pressure_B - cushion.check_cracking_pressure_Pa) /
        (cushion.check_opening_pressure_Pa - cushion.check_cracking_pressure_Pa)
    check_area = leak + (cushion.check_area_m2 - leak) * fraction
    if check_area < leak
        check_area = zero(check_area) + leak
    end
    if check_area > cushion.check_area_m2
        check_area = zero(check_area) + cushion.check_area_m2
    end
    check = sh_cushion_orifice_flow(cushion.check_discharge_coefficient, check_area, density, pressure_A, pressure_B)
    return fixed, variable, check
end

@inline function evaluate!(residual, jacobian, cushion::HydraulicCylinderCushion, view, point, mode)
    pressure_A, pressure_B, speed_R, speed_C = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4)))
    fixed, variable, check = cylinder_cushion_flows(cushion, pressure_A, pressure_B, state(point, view, 1))
    flow = fixed + variable + check
    gain = cushion.orientation * cushion.piston_area_m2
    plunger_flow = gain * (speed_R - speed_C)
    force = gain * pressure_A
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4))
    stamp_sh_flows!(residual, jacobian, nodes, (flow + plunger_flow, -flow, -force, force))
    return nothing
end

function state_derivatives!(dx, ::HydraulicCylinderCushion, view, point, mode)
    dx[view.states[1]] = across(point, view, 3) - across(point, view, 4)
    return nothing
end

"""
    HydraulicCylinderFriction(; preload_force_N=10, pressure_coefficient_N_Pa=1e-6, breakaway_ratio=1,
        viscous_coefficient_N_s_m=100, transition_coefficient_s_m=10, velocity_threshold_m_s=1e-4)

SH Cylinder Friction이다. 포트 (A, B, R, C). A, B로는 유량이 흐르지 않는다. v = v_R − v_C,
F_c = F_pre + f (max(p_A, 0) + max(p_B, 0)), |v| ≥ v_th이면 F = sign(v) [F_c (1 + (K_brk − 1) e^(−c_v |v|)) + μ |v|],
|v| < v_th이면 F = v F(v_th)/v_th다. F는 R의 움직임을 막는 힘 (R에서 C로 흐르는 힘)이다.
IL 판 (Stribeck, tanh)과 식이 다르다. 검사: F_pre, f, μ, c_v ≥ 0, K_brk ≥ 1, v_th > 0.
"""
struct HydraulicCylinderFriction <: Component
    preload_force_N::Float64
    pressure_coefficient_N_Pa::Float64
    breakaway_ratio::Float64
    viscous_coefficient_N_s_m::Float64
    transition_coefficient_s_m::Float64
    velocity_threshold_m_s::Float64
end

function HydraulicCylinderFriction(; preload_force_N=10, pressure_coefficient_N_Pa=1e-6, breakaway_ratio=1,
        viscous_coefficient_N_s_m=100, transition_coefficient_s_m=10, velocity_threshold_m_s=1e-4)
    for (value, name) in ((preload_force_N, :preload_force_N), (pressure_coefficient_N_Pa, :pressure_coefficient_N_Pa),
            (viscous_coefficient_N_s_m, :viscous_coefficient_N_s_m),
            (transition_coefficient_s_m, :transition_coefficient_s_m))
        if liquid_parameter(value, name) < 0
            throw(ArgumentError("$name must be nonnegative"))
        end
    end
    if breakaway_ratio < 1
        throw(ArgumentError("breakaway_ratio must be at least 1"))
    end
    velocity_threshold_m_s = positive_liquid_parameter(velocity_threshold_m_s, :velocity_threshold_m_s)
    return HydraulicCylinderFriction(Float64(preload_force_N), Float64(pressure_coefficient_N_Pa),
        Float64(breakaway_ratio), Float64(viscous_coefficient_N_s_m), Float64(transition_coefficient_s_m),
        velocity_threshold_m_s)
end

port_domains(::HydraulicCylinderFriction) = (Hydraulic, Hydraulic, MechanicalTranslational, MechanicalTranslational)
is_linear(::HydraulicCylinderFriction) = false

"""
    cylinder_friction_force(friction, pressure_A, pressure_B, velocity)

SH 실린더 마찰 힘 [N] (R의 움직임을 막는 쪽)이다. 식은 `HydraulicCylinderFriction`에 있다.
"""
function cylinder_friction_force(friction::HydraulicCylinderFriction, pressure_A, pressure_B, velocity)
    coulomb = friction.preload_force_N + friction.pressure_coefficient_N_Pa *
        (sh_positive_part(pressure_A) + sh_positive_part(pressure_B))
    breakaway = friction.breakaway_ratio - 1
    threshold = friction.velocity_threshold_m_s
    if abs(velocity) >= threshold
        speed = abs(velocity)
        magnitude = coulomb * (1 + breakaway * exp(-friction.transition_coefficient_s_m * speed)) +
            friction.viscous_coefficient_N_s_m * speed
        return sh_sign(velocity) * magnitude
    end
    edge = coulomb * (1 + breakaway * exp(-friction.transition_coefficient_s_m * threshold)) +
        friction.viscous_coefficient_N_s_m * threshold
    return velocity * edge / threshold
end

@inline function evaluate!(residual, jacobian, friction::HydraulicCylinderFriction, view, point, mode)
    pressure_A, pressure_B, speed_R, speed_C = seed_duals((across(point, view, 1), across(point, view, 2),
        across(point, view, 3), across(point, view, 4)))
    force = cylinder_friction_force(friction, pressure_A, pressure_B, speed_R - speed_C)
    nodes = (port_node(view, 1), port_node(view, 2), port_node(view, 3), port_node(view, 4))
    stamp_sh_flows!(residual, jacobian, nodes, (zero(force), zero(force), force, -force))
    return nothing
end

"""
    HydraulicRotatingCylinderForce(; outer_radius_m=0.1, inner_radius_m=0.05, fluid_radius_m=0.06, density_kg_m3=880,
        orientation=:positive)

SH Centrifugal Force in Rotating Cylinder다. 포트 (R, C), 입력 W [rad/s].
F = s (π/4) ρ W² (r_o² − r_i²)(r_o² + r_i² − 2 r_p²)가 R을 C에 대해 + 방향으로 민다 (R에서 C로 흐르는 힘 −F).
IL 판과 달리 ρ는 매개변수이고 액체 포트가 없다. 반지름 검사는 IL 판과 같다.
"""
struct HydraulicRotatingCylinderForce <: Component
    outer_radius_m::Float64
    inner_radius_m::Float64
    fluid_radius_m::Float64
    density_kg_m3::Float64
    orientation::Float64
end

function HydraulicRotatingCylinderForce(; outer_radius_m=0.1, inner_radius_m=0.05, fluid_radius_m=0.06,
        density_kg_m3=880, orientation=:positive)
    outer_radius_m, inner_radius_m, fluid_radius_m = rotating_radii(outer_radius_m, inner_radius_m, fluid_radius_m)
    density_kg_m3 = positive_liquid_parameter(density_kg_m3, :density_kg_m3)
    return HydraulicRotatingCylinderForce(outer_radius_m, inner_radius_m, fluid_radius_m, density_kg_m3,
        actuator_orientation_sign(orientation))
end

port_domains(::HydraulicRotatingCylinderForce) = (MechanicalTranslational, MechanicalTranslational)
component_inputs(::HydraulicRotatingCylinderForce) = 1
is_linear(::HydraulicRotatingCylinderForce) = false

"""
    sh_rotating_cylinder_force(component, speed_rad_s)

SH 회전 실린더 원심력 F [N]이다 (방향 부호 포함).
"""
function sh_rotating_cylinder_force(component::HydraulicRotatingCylinderForce, speed_rad_s)
    outer = component.outer_radius_m^2
    inner = component.inner_radius_m^2
    fluid = component.fluid_radius_m^2
    return component.orientation * π / 4 * component.density_kg_m3 * speed_rad_s^2 * (outer - inner) *
        (outer + inner - 2 * fluid)
end

@inline function evaluate!(residual, jacobian, component::HydraulicRotatingCylinderForce, view, point, mode)
    force = sh_rotating_cylinder_force(component, input(point, view, 1))
    add_flow!(residual, view, 1, -force)
    add_flow!(residual, view, 2, force)
    return nothing
end

"""
    HydraulicAccumulator

SH 축압기다. G = true는 Gas-Charged Accumulator, false는 Spring-Loaded Accumulator다. 포트 (A).
상태는 액체 체적 V, dV/dt = q (A로 들어가는 유량, 내부 미지수)다. 액체 압축성이 없다. p_A = p(V, q):
- 가스: p = (p_pre + p_atm)(V_T/(V_T − V))^k − p_atm + p_stop, V_C = V_T − V_dead.
- 스프링: p = p_pre + (p_max − p_pre) V/V_C + p_stop, V_C = V_T.
- p_stop = K_s (V − V_C) + K_d (V − V_C) max(q, 0) (V ≥ V_C), K_s V − K_d V min(q, 0) (V ≤ 0), 그 밖에는 0.
가스 축압기는 V ≥ V_T이면 `ConvergenceError`를 던진다 (적분기가 걸음을 줄인다).
"""
struct HydraulicAccumulator{G} <: Component
    capacity_m3::Float64
    dead_volume_m3::Float64
    preload_pressure_Pa::Float64
    maximum_pressure_Pa::Float64
    specific_heat_ratio::Float64
    stiffness_Pa_m3::Float64
    penetration_Pa_s_m6::Float64
    initial_volume_m3::Float64
end

"""
    HydraulicGasChargedAccumulator(; capacity_m3=8e-3, dead_volume_m3=4e-5, preload_pressure_Pa=10e5,
        specific_heat_ratio=1.4, stiffness_Pa_m3=1e10, penetration_Pa_s_m6=1e10, initial_volume_m3=5e-3)

SH Gas-Charged Accumulator다. 식은 `HydraulicAccumulator`에 있다. 시작 체적은 Simscape의 liquid_volume이다.
검사: V_T > V_dead > 0, p_pre > −p_atm, k ≥ 1, K_s, K_d ≥ 0, V(0) < V_T.
"""
function HydraulicGasChargedAccumulator(; capacity_m3=8e-3, dead_volume_m3=4e-5, preload_pressure_Pa=10e5,
        specific_heat_ratio=1.4, stiffness_Pa_m3=1e10, penetration_Pa_s_m6=1e10, initial_volume_m3=5e-3)
    capacity_m3 = positive_liquid_parameter(capacity_m3, :capacity_m3)
    dead_volume_m3 = positive_liquid_parameter(dead_volume_m3, :dead_volume_m3)
    if dead_volume_m3 >= capacity_m3
        throw(ArgumentError("dead_volume_m3 must be less than capacity_m3"))
    end
    if preload_pressure_Pa <= -HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        throw(ArgumentError("preload_pressure_Pa must be above -1 atm"))
    end
    specific_heat_ratio = specific_heat_ratio_parameter(specific_heat_ratio, Inf)
    if initial_volume_m3 >= capacity_m3
        throw(ArgumentError("initial_volume_m3 must be less than capacity_m3"))
    end
    return sh_accumulator(true, capacity_m3, dead_volume_m3, preload_pressure_Pa, 0.0, specific_heat_ratio,
        stiffness_Pa_m3, penetration_Pa_s_m6, initial_volume_m3)
end

"""
    HydraulicSpringLoadedAccumulator(; capacity_m3=8e-3, preload_pressure_Pa=10e5, maximum_pressure_Pa=30e5,
        stiffness_Pa_m3=1e10, penetration_Pa_s_m6=1e10, initial_volume_m3=5e-3)

SH Spring-Loaded Accumulator다. 식은 `HydraulicAccumulator`에 있다. 시작 체적은 Simscape의 fluid_volume이다.
검사: V_T > 0, p_max > p_pre, K_s, K_d ≥ 0.
"""
function HydraulicSpringLoadedAccumulator(; capacity_m3=8e-3, preload_pressure_Pa=10e5, maximum_pressure_Pa=30e5,
        stiffness_Pa_m3=1e10, penetration_Pa_s_m6=1e10, initial_volume_m3=5e-3)
    capacity_m3 = positive_liquid_parameter(capacity_m3, :capacity_m3)
    if maximum_pressure_Pa <= preload_pressure_Pa
        throw(ArgumentError("maximum_pressure_Pa must exceed preload_pressure_Pa"))
    end
    return sh_accumulator(false, capacity_m3, 0.0, preload_pressure_Pa, maximum_pressure_Pa, 1.0, stiffness_Pa_m3,
        penetration_Pa_s_m6, initial_volume_m3)
end

function sh_accumulator(gas, capacity_m3, dead_volume_m3, preload_pressure_Pa, maximum_pressure_Pa,
        specific_heat_ratio, stiffness_Pa_m3, penetration_Pa_s_m6, initial_volume_m3)
    if stiffness_Pa_m3 < 0 || penetration_Pa_s_m6 < 0
        throw(ArgumentError("stiffness_Pa_m3 and penetration_Pa_s_m6 must be nonnegative"))
    end
    return HydraulicAccumulator{gas}(capacity_m3, dead_volume_m3, Float64(preload_pressure_Pa),
        Float64(maximum_pressure_Pa), Float64(specific_heat_ratio), Float64(stiffness_Pa_m3),
        Float64(penetration_Pa_s_m6), Float64(initial_volume_m3))
end

port_domains(::HydraulicAccumulator) = (Hydraulic,)
component_states(::HydraulicAccumulator) = 1
component_internals(::HydraulicAccumulator) = 1
initial_states(accumulator::HydraulicAccumulator) = [accumulator.initial_volume_m3]
is_linear(::HydraulicAccumulator) = false
has_state_dependent_coefficients(::HydraulicAccumulator) = true

# 축압기 액체 용량 V_C.
accumulator_liquid_capacity(accumulator::HydraulicAccumulator{true}) =
    accumulator.capacity_m3 - accumulator.dead_volume_m3
accumulator_liquid_capacity(accumulator::HydraulicAccumulator{false}) = accumulator.capacity_m3

"""
    accumulator_pressure(accumulator, volume_m3, flow_m3_s)

SH 축압기의 계기 압력 p(V, q) [Pa]다. q는 이중수여도 된다. 식은 `HydraulicAccumulator`에 있다.
"""
function accumulator_pressure(accumulator::HydraulicAccumulator{G}, volume_m3, flow_m3_s) where {G}
    capacity = accumulator_liquid_capacity(accumulator)
    stop = zero(flow_m3_s)
    if volume_m3 >= capacity
        excess = volume_m3 - capacity
        stop = accumulator.stiffness_Pa_m3 * excess + accumulator.penetration_Pa_s_m6 * excess *
            sh_positive_part(flow_m3_s)
    elseif volume_m3 <= 0
        stop = accumulator.stiffness_Pa_m3 * volume_m3 - accumulator.penetration_Pa_s_m6 * volume_m3 *
            sh_negative_part(flow_m3_s)
    end
    if G
        if volume_m3 >= accumulator.capacity_m3
            throw(NuriCore.ConvergenceError("gas-charged accumulator liquid volume reached the capacity"))
        end
        ratio = accumulator.capacity_m3 / (accumulator.capacity_m3 - volume_m3)
        absolute = accumulator.preload_pressure_Pa + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        return absolute * ratio^accumulator.specific_heat_ratio - HYDRAULIC_ATMOSPHERIC_PRESSURE_PA + stop
    end
    spring = accumulator.preload_pressure_Pa +
        (accumulator.maximum_pressure_Pa - accumulator.preload_pressure_Pa) * volume_m3 / capacity
    return spring + stop
end

@inline function evaluate!(residual, jacobian, accumulator::HydraulicAccumulator, view, point, mode)
    pressure, flow = seed_duals((across(point, view, 1), internal(point, view, 1)))
    equation = pressure - accumulator_pressure(accumulator, state(point, view, 1), flow)
    nodes = (port_node(view, 1), view.internals[1])
    stamp_sh_flows!(residual, jacobian, nodes, (flow, equation))
    return nothing
end

function state_derivatives!(dx, ::HydraulicAccumulator, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1)
    return nothing
end

"""
    HydraulicReservoir(; pressure_Pa=0, initial_volume_m3=0.02, return_diameter_m=0.02, loss_coefficient=1)

SH Reservoir다. 포트 (P 흡입, R 돌아옴), 출력 V [m³]. p_P = p_res (P로 들어가는 유량 q_P는 내부 미지수).
R로 들어가는 유량 q_R은 505h 국부 저항 식 (`sh_resistance_flow`, A = π d²/4, K_d = K_r = K,
층류 경계 Re_cr = 15, p_cr = K ρ/2 (15 ν/d)²)의 p_R에서 p_res까지 유량이다. dV/dt = q_P + q_R, V(0) = V₀.
IL Tank와 달리 액체 높이와 단면적이 없다. 검사: d, K > 0.
"""
struct HydraulicReservoir <: Component
    pressure_Pa::Float64
    initial_volume_m3::Float64
    law::SHResistanceLaw
    fluid::HydraulicFluid
end

const SH_RESERVOIR_CRITICAL_REYNOLDS = 15.0

function HydraulicReservoir(; pressure_Pa=0, initial_volume_m3=0.02, return_diameter_m=0.02, loss_coefficient=1)
    return_diameter_m = positive_liquid_parameter(return_diameter_m, :return_diameter_m)
    loss_coefficient = positive_liquid_parameter(loss_coefficient, :loss_coefficient)
    law = SHResistanceLaw(π * return_diameter_m^2 / 4, loss_coefficient, loss_coefficient, :reynolds, 0.999,
        SH_RESERVOIR_CRITICAL_REYNOLDS)
    return HydraulicReservoir(Float64(pressure_Pa), Float64(initial_volume_m3), law, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(reservoir::HydraulicReservoir, port_parameters) =
    HydraulicReservoir(reservoir.pressure_Pa, reservoir.initial_volume_m3, reservoir.law, port_parameters[1])

port_domains(::HydraulicReservoir) = (Hydraulic, Hydraulic)
component_states(::HydraulicReservoir) = 1
component_internals(::HydraulicReservoir) = 1
component_outputs(::HydraulicReservoir) = 1
initial_states(reservoir::HydraulicReservoir) = [reservoir.initial_volume_m3]
is_linear(::HydraulicReservoir) = false

"""
    reservoir_return_flow(reservoir, pressure_R)

저장조 돌아오는 관으로 들어가는 유량 q_R [m³/s]이다 (p_R에서 p_res까지의 국부 저항 유량).
"""
reservoir_return_flow(reservoir::HydraulicReservoir, pressure_R) =
    sh_resistance_flow(reservoir.law, reservoir.fluid, pressure_R, zero(pressure_R) + reservoir.pressure_Pa)

@inline function evaluate!(residual, jacobian, reservoir::HydraulicReservoir, view, point, mode)
    pressure_P, pressure_R, flow_P = seed_duals((across(point, view, 1), across(point, view, 2),
        internal(point, view, 1)))
    flow_R = reservoir_return_flow(reservoir, pressure_R)
    nodes = (port_node(view, 1), port_node(view, 2), view.internals[1])
    stamp_sh_flows!(residual, jacobian, nodes, (flow_P, flow_R, pressure_P - reservoir.pressure_Pa))
    return nothing
end

function state_derivatives!(dx, reservoir::HydraulicReservoir, view, point, mode)
    dx[view.states[1]] = internal(point, view, 1) + reservoir_return_flow(reservoir, across(point, view, 2))
    return nothing
end

function component_outputs!(y, ::HydraulicReservoir, view, point, mode)
    y[view.outputs[1]] = state(point, view, 1)
    return nothing
end
