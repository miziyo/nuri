# 작업 205: Simscape Driveline 변속기 (Transmissions) 블록을 기존 부품의 합성 부품으로 만든다.
# 변속기는 유성 기어 (또는 Ravigneaux 기어), 관성, 마찰 클러치·브레이크를 짜 맞춘 하위 시스템이다.
# 제어 쪽 (기어 → 클러치 표 → 1차 작동기 지연 → 압력)은 클러치 부품 안의 상태 하나로 넣는다.
#
# 클러치 표 행 순서는 Simscape 마스크와 같다: 최고단, …, 1단, 후진, 중립.
# 기어 입력 g는 [−1, 최고단]으로 자른 뒤 내림 (floor)한다. g ≥ 1이면 행 (최고단 + 1 − g),
# g = −1이면 후진 행, g = 0이면 중립 행이다.
#
# 작동기: 클러치마다 1차 지연 y' = (c(g) − y)/τ (c는 표 값 0 또는 1, τ [s])이고
# 하중 L = k_L y (압력 [Pa] 또는 수직력 [N])이다. 처음 y는 처음 기어의 표 값이다.

"""
    transmission_schedule_row(gear, top_gear)

기어 입력 gear에 맞는 클러치 표 행 번호를 반환한다. 행 순서는 최고단, …, 1단, 후진, 중립이다.
gear는 [−1, top_gear]로 자른 뒤 내림한다.
"""
function transmission_schedule_row(gear, top_gear)
    level = floor(Int, min(max(gear, -1), top_gear))
    if level >= 1
        return top_gear + 1 - level
    elseif level == -1
        return top_gear + 1
    end
    return top_gear + 2
end

"""
    ScheduledClutch(; schedule, top_gear, load_gain, torque_per_load_m, threshold_load,
                    static_coefficient, kinetic_coefficient, time_constant_s=0.05,
                    viscous_N_m_s_rad=0, initial_gear=0, initial_state=:unlocked, grounded=false)

변속기 안의 마찰 클러치·브레이크다. 마찰 핵심 (모드, 감시 함수, 되맞춤)은 `FrictionClutch`와 같다.
입력은 기어 g 하나, 상태는 작동기 출력 y 하나다. 하중 L = k_L y이고
s = (L − L_min) k_T [N·m] (L ≥ L_min, 0 그 밖)다. 한계는 tK = μ_k s, tP = μ_s s, tM = −μ_s s다.

- 디스크 클러치: L은 압력 [Pa], k_T = r nS A d_f.
- 하중 접촉 브레이크, 원뿔 클러치 (PS 연결): L은 수직력 [N], k_T는 유효 반지름 [m].

`grounded = true`면 포트가 하나 (F)이고 기준 쪽 B는 기준 절점 (케이스)이다.
`schedule`은 표의 이 클러치 열 (행 순서: 최고단, …, 1단, 후진, 중립)이다.
"""
struct ScheduledClutch <: FrictionClutch
    schedule::Vector{Float64}
    top_gear::Int
    load_gain::Float64
    torque_per_load_m::Float64
    threshold_load::Float64
    static_coefficient::Float64
    kinetic_coefficient::Float64
    time_constant_s::Float64
    viscous_N_m_s_rad::Float64
    initial_engagement::Float64
    initial_locked::Bool
    grounded::Bool

    function ScheduledClutch(; schedule, top_gear, load_gain, torque_per_load_m, threshold_load,
            static_coefficient, kinetic_coefficient, time_constant_s=0.05, viscous_N_m_s_rad=0,
            initial_gear=0, initial_state=:unlocked, grounded=false)
        if length(schedule) != top_gear + 2
            throw(ArgumentError("schedule needs top_gear + 2 rows"))
        end
        gain = checked_positive_parameter(load_gain, :load_gain)
        torque_factor = checked_positive_parameter(torque_per_load_m, :torque_per_load_m)
        threshold = checked_nonnegative_parameter(threshold_load, :threshold_load)
        kinetic = checked_positive_parameter(kinetic_coefficient, :kinetic_coefficient)
        static_mu = finite_clutch_parameter(static_coefficient, :static_coefficient)
        if static_mu < kinetic
            throw(ArgumentError("static_coefficient must be at least kinetic_coefficient"))
        end
        time_constant = checked_positive_parameter(time_constant_s, :time_constant_s)
        viscous = checked_nonnegative_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        validate_clutch_initial_state(initial_state)
        engagement = Float64.(schedule)
        start = engagement[transmission_schedule_row(initial_gear, top_gear)]
        return new(engagement, top_gear, gain, torque_factor, threshold, static_mu, kinetic, time_constant,
            viscous, start, initial_state == :locked, grounded)
    end
end

function port_domains(component::ScheduledClutch)
    if component.grounded
        return (MechanicalRotational,)
    end
    return (MechanicalRotational, MechanicalRotational)
end

component_inputs(::ScheduledClutch) = 1
component_states(::ScheduledClutch) = 1
initial_states(component::ScheduledClutch) = [component.initial_engagement]
clutch_viscous_coefficient(component::ScheduledClutch) = component.viscous_N_m_s_rad
clutch_initial_locked(component::ScheduledClutch) = component.initial_locked
has_clutch_threshold(::ScheduledClutch) = true
# 한 포트 브레이크는 포트 1이 F, 기준 절점 (포트 2)이 B다.
clutch_base_port(component::ScheduledClutch) = component.grounded ? 2 : 1
clutch_follower_port(component::ScheduledClutch) = component.grounded ? 1 : 2

# L = k_L y.
@inline scheduled_clutch_load(component::ScheduledClutch, point, view) =
    component.load_gain * state(point, view, 1)

# 반올림 토크: 작동기가 다 찬 (y = 1) 정지 한계의 1e-12배 (작업 219, T4 6단 변속 직후 잠김 판정).
function clutch_rounding_torque(component::ScheduledClutch)
    full_scale = max(component.load_gain - component.threshold_load, 0.0) * component.torque_per_load_m
    return CLUTCH_ROUNDING_SLIP_RATIO * component.static_coefficient * full_scale
end

function clutch_threshold_margin(component::ScheduledClutch, point, view)
    return scheduled_clutch_load(component, point, view) - component.threshold_load
end

function torque_limits(component::ScheduledClutch, point, view)
    load = scheduled_clutch_load(component, point, view)
    if load >= component.threshold_load
        scale = (load - component.threshold_load) * component.torque_per_load_m
    else
        scale = 0.0
    end
    static_limit = component.static_coefficient * scale
    return component.kinetic_coefficient * scale, static_limit, -static_limit
end

@inline function state_derivatives!(dx, component::ScheduledClutch, view, point, mode)
    row = transmission_schedule_row(input(point, view, 1), component.top_gear)
    target = component.schedule[row]
    dx[view.states[1]] = (target - state(point, view, 1)) / component.time_constant_s
    return nothing
end

"""
    CaseReference()

한 포트 부품으로 마디의 각속도를 0에 묶는다 (변속기 케이스, Mechanical Rotational Reference).
식은 ω = 0이고 내부 미지수는 케이스가 주는 토크 [N·m]다. 합성 부품 안에서 기준 절점을 쓸 때 쓴다.
"""
struct CaseReference <: Component end

port_domains(::CaseReference) = (MechanicalRotational,)
component_internals(::CaseReference) = 1

@inline function evaluate!(residual, jacobian, ::CaseReference, view, point, mode)
    # 포트 2는 기준 절점이라 ω₁ − 0 = 0이 된다.
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

# 합성 부품 composite의 하위 부품을 parts에 펼친다. composite의 바깥 포트 k는 port_map[k]
# (바깥 포트 번호 또는 안쪽 마디 이름)로, 안쪽 마디 s는 "$prefix/$s"로 바꾼다.
function flatten_transmission_part!(parts, prefix, composite, port_map)
    for (suffix, component, ports) in composite_parts(composite)
        mapped = Tuple(port isa Integer ? port_map[port] : "$prefix/$port" for port in ports)
        push!(parts, ("$prefix/$suffix", component, mapped))
    end
    return parts
end

"""
    DrivelineTransmission

Simscape Driveline 변속기 7종의 합성 부품이다. 바깥 포트는 (B, F) = (입력 축, 출력 축)이다.
회로망 입력은 클러치마다 기어 g 하나씩이며 (클러치 순서), 모두 같은 기어 신호를 연결한다.
`transmission_clutch_count`가 클러치 수를 준다. 생성 함수는 `TenSpeedTransmission` 등이다.
"""
struct DrivelineTransmission <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}
    clutch_names::Vector{String}
    top_gear::Int
end

composite_parts(transmission::DrivelineTransmission) = transmission.parts
composite_port_domains(::DrivelineTransmission) = (MechanicalRotational, MechanicalRotational)

"""
    transmission_clutch_count(transmission)

변속기의 클러치·브레이크 수 (= 회로망 입력 수)를 반환한다.
"""
transmission_clutch_count(transmission::DrivelineTransmission) = length(transmission.clutch_names)

# 안쪽 마디 이름 또는 바깥 포트를 그대로 쓰는 연결 표 한 줄.
const TransmissionNode = Union{Int, String}

# 클러치 한 개의 연결 정의: 이름, 기준 쪽 마디 (:ground면 케이스), 반대쪽 마디, 표 열, 처음 잠김.
struct TransmissionClutchSpec
    name::String
    base::Union{TransmissionNode, Symbol}
    follower::TransmissionNode
    column::Vector{Float64}
    initial_locked::Bool
end

# 클러치 종류마다 ScheduledClutch의 공통 매개변수를 정한다.
function scheduled_clutch_options(kind; time_constant_s, load_gain, surface_count=4, piston_area_m2=0.001,
        geometry=:radius, effective_radius_m=0.13, outer_diameter_m=0.15, inner_diameter_m=0.1,
        static_coefficient=0.35, kinetic_coefficient=0.3, threshold_pressure_Pa=100, threshold_force_N=1,
        cone_half_angle_rad=12pi / 180, dog_max_torque_N_m=1000, dog_gap_m=0.003, dog_overlap_m=0.003,
        dog_tooth_height_m=0.01)
    if kind == :dog
        # Dog Clutch 마찰 근사 (PS 위치 연결): tK = T_max (x − gap − ov) / (h − ov), tP = 1.1 tK.
        torque_factor = dog_max_torque_N_m / (dog_tooth_height_m - dog_overlap_m)
        return (; load_gain, torque_per_load_m=torque_factor, threshold_load=dog_gap_m + dog_overlap_m,
            static_coefficient=1.1, kinetic_coefficient=1.0, time_constant_s)
    end
    if kind == :disc
        radius = clutch_effective_radius(geometry, effective_radius_m, outer_diameter_m, inner_diameter_m)
        torque_factor = radius * surface_count * piston_area_m2
        threshold = threshold_pressure_Pa
    elseif kind == :brake
        torque_factor = clutch_effective_radius(geometry, effective_radius_m, outer_diameter_m, inner_diameter_m)
        threshold = threshold_force_N
    elseif kind == :cone
        torque_factor = cone_effective_radius(outer_diameter_m, inner_diameter_m, cone_half_angle_rad)
        threshold = threshold_force_N
    else
        throw(ArgumentError("clutch kind must be :disc, :brake, :cone, or :dog"))
    end
    return (; load_gain, torque_per_load_m=torque_factor, threshold_load=threshold, static_coefficient,
        kinetic_coefficient, time_constant_s)
end

# 클러치 표와 연결 정의로 DrivelineTransmission을 만든다.
# gears: (접두어, 합성 기어, 포트 연결) 목록. inertias: (이름, 마디, 관성 [kg·m²]) 목록.
# options: 클러치마다의 ScheduledClutch 매개변수 (scheduled_clutch_options).
function build_transmission(top_gear, clutches, options, gears, inertias; initial_gear=0)
    parts = Tuple{String, Component, Tuple}[]
    for (prefix, gear, port_map) in gears
        flatten_transmission_part!(parts, prefix, gear, port_map)
    end
    for (name, node, inertia_kg_m2) in inertias
        push!(parts, (name, Inertia(; inertia_kg_m2), (node,)))
    end
    for (index, spec) in enumerate(clutches)
        grounded = spec.base === :ground
        clutch = ScheduledClutch(; schedule=spec.column, top_gear, initial_gear, grounded,
            initial_state=spec.initial_locked ? :locked : :unlocked, options[index]...)
        ports = grounded ? (spec.follower,) : (spec.base, spec.follower)
        push!(parts, (spec.name, clutch, ports))
    end
    return DrivelineTransmission(parts, [spec.name for spec in clutches], top_gear)
end

# 표 (행 = 최고단 … 1단, 후진, 중립)에서 열 k를 꺼낸다.
schedule_column(table, k) = Float64[row[k] for row in table]

"""
    TenSpeedTransmission(; time_constant_s=0.05, initial_gear=0)

10단 변속기 (유성 기어 4개, 클러치·브레이크 6개). 유성 기어 링–해 비는 92/44, 89/51, 101/63, 85/23,
중간 축 관성 0.01 kg·m² 두 개, 디스크 클러치 (r = 130 mm, nS = 3, 5, 5, 6, 5, 4, A = 0.001 m²,
μ_s = 0.35, μ_k = 0.3, p_min = 100 Pa)이며 압력 이득은 [0.5, 1, 1.1, 0.6, 0.5, 1]·10⁵ Pa다.
A, B는 케이스 브레이크다. 1단 기어비는 4.696이다.
"""
function TenSpeedTransmission(; time_constant_s=0.05, initial_gear=0)
    table = ([0, 1, 1, 1, 0, 1], [0, 1, 1, 0, 1, 1], [0, 1, 0, 1, 1, 1], [0, 0, 1, 1, 1, 1], [1, 0, 0, 1, 1, 1],
        [1, 0, 1, 0, 1, 1], [1, 0, 1, 1, 0, 1], [1, 0, 1, 1, 1, 0], [1, 1, 1, 1, 0, 0], [1, 1, 0, 1, 1, 0],
        [1, 1, 0, 1, 0, 1], [1, 1, 0, 1, 0, 0])
    surfaces = (3, 5, 5, 6, 5, 4)
    gains = (0.5e5, 1e5, 1.1e5, 0.6e5, 0.5e5, 1e5)
    locked = (true, true, false, true, false, false)
    # 마디: B 입력 (1), F 출력 (2). 안쪽 마디 이름은 연결망 번호를 따른다.
    links = ((:ground, "pg1_ring"), (:ground, "pg12_sun"), ("pg2_ring", "shaft"), ("pg3_carrier", "shaft"),
        (1, "pg3_ring"), ("pg1_carrier", "shaft"))
    clutches = [TransmissionClutchSpec(string('A' + k - 1), links[k][1], links[k][2], schedule_column(table, k),
        locked[k]) for k in 1:6]
    options = [scheduled_clutch_options(:disc; time_constant_s, load_gain=gains[k], surface_count=surfaces[k])
        for k in 1:6]
    gears = (
        ("pg1", PlanetaryGear(; ring_sun_ratio=92 / 44), ("pg1_carrier", "pg1_ring", "pg12_sun")),
        ("pg2", PlanetaryGear(; ring_sun_ratio=89 / 51), (1, "pg2_ring", "pg12_sun")),
        ("pg3", PlanetaryGear(; ring_sun_ratio=101 / 63), ("pg3_carrier", "pg3_ring", "pg2_ring")),
        ("pg4", PlanetaryGear(; ring_sun_ratio=85 / 23), (2, "pg1_carrier", "pg3_ring")),
    )
    inertias = (("shaft_inertia", "shaft", 0.01), ("pg2_ring_inertia", "pg2_ring", 0.01))
    return build_transmission(10, clutches, options, gears, inertias; initial_gear)
end

"""
    FourSpeedCRCRTransmission(; time_constant_s=0.05, initial_gear=0)

4단 CR-CR 변속기 (링–해 비 2인 유성 기어 두 개, 디스크 클러치 A, B, C, D, R, 관성 1e-4 kg·m² 네 개).
클러치는 r = 0.05 m, nS = 6, A = 6 m², μ_s = μ_k = 0.5, p_min = 10⁴ Pa, 압력 이득 10⁷ Pa이다.
C, D는 케이스 브레이크다. 기어비는 3, 1.667, 1, 0.667, 후진 −2다.
"""
function FourSpeedCRCRTransmission(; time_constant_s=0.05, initial_gear=0)
    table = ([0, 1, 1, 0, 0], [1, 1, 0, 0, 0], [1, 0, 1, 0, 0], [1, 0, 0, 1, 0], [0, 0, 0, 1, 1], [0, 0, 0, 1, 0])
    names = ("A", "B", "C", "D", "R")
    links = ((1, "out_sun"), (1, "in_carrier"), (:ground, "in_sun"), (:ground, "in_carrier"), (1, "in_sun"))
    locked = (false, false, false, true, false)
    clutches = [TransmissionClutchSpec(names[k], links[k][1], links[k][2], schedule_column(table, k), locked[k])
        for k in 1:5]
    option = scheduled_clutch_options(:disc; time_constant_s, load_gain=1e7, surface_count=6, piston_area_m2=6,
        effective_radius_m=0.05, static_coefficient=0.5, kinetic_coefficient=0.5, threshold_pressure_Pa=1e4)
    options = [option for _ in 1:5]
    gears = (
        ("input_gear", PlanetaryGear(; ring_sun_ratio=2), ("in_carrier", 2, "in_sun")),
        ("output_gear", PlanetaryGear(; ring_sun_ratio=2), (2, "in_carrier", "out_sun")),
    )
    inertias = (("input_sun_inertia", "in_sun", 1e-4), ("output_carrier_inertia", 2, 1e-4),
        ("output_ring_inertia", "in_carrier", 1e-4), ("output_sun_inertia", "out_sun", 1e-4))
    return build_transmission(4, clutches, options, gears, inertias; initial_gear)
end

# Ravigneaux 계열 세 변속기의 디스크 클러치 매개변수 (바깥·안 지름 0.15, 0.1 m, nS = 4, μ_s = 0.65, μ_k = 0.6).
function ravigneaux_family_clutch(time_constant_s, load_gain)
    return scheduled_clutch_options(:disc; time_constant_s, load_gain, geometry=:annular,
        static_coefficient=0.65, kinetic_coefficient=0.6)
end

"""
    FourSpeedRavigneauxTransmission(; time_constant_s=0.05, initial_gear=0)

4단 Ravigneaux 변속기 (r_sl = 2, r_ss = 3, 디스크 클러치 A~E, 관성 R 0.04, C 0.04, SL 0.06, SS 0.03 kg·m²).
클러치는 지름 0.15/0.1 m, nS = 4, A = 0.001 m², μ_s = 0.65, μ_k = 0.6, 압력 이득 10⁷ Pa이다.
D, E는 케이스 브레이크다.
"""
function FourSpeedRavigneauxTransmission(; time_constant_s=0.05, initial_gear=0)
    table = ([1, 0, 0, 0, 1], [1, 1, 0, 0, 0], [0, 1, 0, 0, 1], [0, 1, 0, 1, 0], [0, 0, 1, 1, 0], [0, 0, 0, 1, 0])
    links = ((1, "carrier"), (1, "small_sun"), (1, "large_sun"), (:ground, "carrier"), (:ground, "large_sun"))
    locked = (false, false, false, true, false)
    clutches = [TransmissionClutchSpec(string('A' + k - 1), links[k][1], links[k][2], schedule_column(table, k),
        locked[k]) for k in 1:5]
    options = [ravigneaux_family_clutch(time_constant_s, 1e7) for _ in 1:5]
    gears = (("ravigneaux", RavigneauxGear(; ring_large_sun_ratio=2, ring_small_sun_ratio=3),
        ("large_sun", "carrier", "small_sun", 2)),)
    inertias = (("ring_inertia", 2, 0.04), ("carrier_inertia", "carrier", 0.04),
        ("large_sun_inertia", "large_sun", 0.06), ("small_sun_inertia", "small_sun", 0.03))
    return build_transmission(4, clutches, options, gears, inertias; initial_gear)
end

"""
    SixSpeedLepelletierTransmission(; time_constant_s=0.05, initial_gear=0)

6단 Lepelletier 변속기: 해가 케이스에 고정된 유성 기어 (r_s = 1.991)와 Ravigneaux 기어
(r_sl = 2.236, r_ss = 2.742), 디스크 클러치 A~E (D, E는 케이스 브레이크), 관성 여섯 개다.
"""
function SixSpeedLepelletierTransmission(; time_constant_s=0.05, initial_gear=0)
    table = ([0, 1, 0, 0, 1], [1, 1, 0, 0, 0], [0, 1, 1, 0, 0], [1, 0, 1, 0, 0], [0, 0, 1, 0, 1],
        [0, 0, 1, 1, 0], [1, 0, 0, 1, 0], [0, 0, 0, 1, 0])
    links = (("pla_carrier", "large_sun"), (1, "rav_carrier"), ("pla_carrier", "small_sun"),
        (:ground, "rav_carrier"), (:ground, "large_sun"))
    locked = (false, false, false, true, false)
    clutches = [TransmissionClutchSpec(string('A' + k - 1), links[k][1], links[k][2], schedule_column(table, k),
        locked[k]) for k in 1:5]
    options = [ravigneaux_family_clutch(time_constant_s, 1e7) for _ in 1:5]
    gears = (
        ("planetary", PlanetaryGear(; ring_sun_ratio=1.991), ("pla_carrier", 1, "pla_sun")),
        ("ravigneaux", RavigneauxGear(; ring_large_sun_ratio=2.236, ring_small_sun_ratio=2.742),
            ("large_sun", "rav_carrier", "small_sun", 2)),
    )
    inertias = (("pla_carrier_inertia", "pla_carrier", 0.02), ("pla_ring_inertia", 1, 0.025),
        ("rav_carrier_inertia", "rav_carrier", 0.04), ("rav_ring_inertia", 2, 0.04),
        ("large_sun_inertia", "large_sun", 0.06), ("small_sun_inertia", "small_sun", 0.03))
    transmission = build_transmission(6, clutches, options, gears, inertias; initial_gear)
    push!(transmission.parts, ("pla_sun_case", CaseReference(), ("pla_sun",)))
    return transmission
end

"""
    SevenSpeedLepelletierTransmission(; time_constant_s=0.05, initial_gear=0)

7단 Lepelletier 변속기: 6단에 유성 기어 해를 케이스에 묶는 브레이크 F를 더한다 (r_s = 1.6,
r_sl = 2.35, r_ss = 2.65, 관성 일곱 개). 압력 이득은 [1, 10, 1, 1, 1, 1]·10⁶ Pa다.
"""
function SevenSpeedLepelletierTransmission(; time_constant_s=0.05, initial_gear=0)
    table = ([0, 1, 0, 0, 1, 1], [1, 1, 0, 0, 0, 1], [1, 1, 1, 0, 0, 0], [0, 1, 1, 0, 0, 1], [1, 0, 1, 0, 0, 1],
        [0, 0, 1, 0, 1, 1], [0, 0, 1, 1, 0, 1], [1, 0, 0, 1, 0, 1], [0, 0, 0, 1, 0, 1])
    links = (("pla_carrier", "large_sun"), (1, "rav_carrier"), ("pla_carrier", "small_sun"),
        (:ground, "rav_carrier"), (:ground, "large_sun"), (:ground, "pla_sun"))
    locked = (false, false, false, true, false, true)
    gains = (1e6, 1e7, 1e6, 1e6, 1e6, 1e6)
    clutches = [TransmissionClutchSpec(string('A' + k - 1), links[k][1], links[k][2], schedule_column(table, k),
        locked[k]) for k in 1:6]
    options = [ravigneaux_family_clutch(time_constant_s, gains[k]) for k in 1:6]
    gears = (
        ("planetary", PlanetaryGear(; ring_sun_ratio=1.6), ("pla_carrier", 1, "pla_sun")),
        ("ravigneaux", RavigneauxGear(; ring_large_sun_ratio=2.35, ring_small_sun_ratio=2.65),
            ("large_sun", "rav_carrier", "small_sun", 2)),
    )
    inertias = (("pla_carrier_inertia", "pla_carrier", 0.03), ("pla_ring_inertia", 1, 0.025),
        ("pla_sun_inertia", "pla_sun", 0.04), ("rav_carrier_inertia", "rav_carrier", 0.03),
        ("rav_ring_inertia", 2, 0.03), ("large_sun_inertia", "large_sun", 0.05),
        ("small_sun_inertia", "small_sun", 0.02))
    return build_transmission(7, clutches, options, gears, inertias; initial_gear)
end

"""
    EightSpeedTransmission(; time_constant_s=0.01, initial_gear=0)

8단 변속기: 유성 기어 4개 (링–해 비 77/39, 78/42, 77/39, 103/29), 하중 접촉 브레이크 A, B
(r = 130 mm, μ_s = 0.35, μ_k = 0.3, N_min = 1 N), 원뿔 클러치 C, D, E (지름 0.15/0.1 m, 반각 12°,
같은 마찰 계수), 관성 0.01 kg·m² 두 개다. 하중 이득은 10⁶ N, 작동기 시간 상수는 0.01 s다.
"""
function EightSpeedTransmission(; time_constant_s=0.01, initial_gear=0)
    table = ([1, 0, 0, 1, 1], [1, 0, 1, 1, 0], [0, 0, 1, 1, 1], [0, 1, 1, 1, 0], [0, 1, 0, 1, 1],
        [0, 1, 1, 0, 1], [1, 1, 0, 0, 1], [1, 1, 1, 0, 0], [1, 1, 0, 1, 0], [1, 1, 0, 0, 0])
    names = ("BrakeA", "BrakeB", "ClutchC", "ClutchD", "ClutchE")
    links = ((:ground, "sun23"), (:ground, "pg3_ring"), ("pg4_sun", 1), ("pg4_sun", "pg1_ring"),
        ("pg4_sun", "sun1_ring2"))
    locked = (true, true, false, false, false)
    clutches = [TransmissionClutchSpec(names[k], links[k][1], links[k][2], schedule_column(table, k), locked[k])
        for k in 1:5]
    brake = scheduled_clutch_options(:brake; time_constant_s, load_gain=1e6)
    cone = scheduled_clutch_options(:cone; time_constant_s, load_gain=1e6)
    options = [brake, brake, cone, cone, cone]
    gears = (
        ("pg1", PlanetaryGear(; ring_sun_ratio=77 / 39), (2, "pg1_ring", "sun1_ring2")),
        ("pg2", PlanetaryGear(; ring_sun_ratio=78 / 42), (1, "sun1_ring2", "sun23")),
        ("pg3", PlanetaryGear(; ring_sun_ratio=77 / 39), ("pg3_carrier", "pg3_ring", "sun23")),
        ("pg4", PlanetaryGear(; ring_sun_ratio=103 / 29), (2, "pg3_carrier", "pg4_sun")),
    )
    inertias = (("sun1_ring2_inertia", "sun1_ring2", 0.01), ("pg4_sun_inertia", "pg4_sun", 0.01))
    return build_transmission(8, clutches, options, gears, inertias; initial_gear)
end

"""
    NineSpeedTransmission(; time_constant_s=0.05, initial_gear=0)

9단 변속기: 유성 기어 4개 (링–해 비 86/42, 133/91, 110/42, 110/42), 도그 클러치 A, F (마찰 근사, PS 위치 연결,
위치 x = 0.01 y [m], 한계 tK = 1000 (x − 0.006)/0.007 N·m, tP = 1.1 tK), 원뿔 클러치 B, E (지름 0.15/0.1 m,
반각 12°, 하중 이득 1e4, 1e5 N), 하중 접촉 브레이크 C, D (r = 130 mm, 하중 이득 1e5 N), 관성 0.01 kg·m² 두 개다.
마찰 계수는 μ_s = 0.35, μ_k = 0.3이다. 도그 F의 링과 브레이크 C, D는 케이스에 묶인다.
처음 상태는 도그 F와 브레이크 D가 잠김이다. 기어비는 1단 4.700, 2단 2.842, …, 9단 0.479, 후진 −3.805다
(PC MATLAB 탐침 1단 4.7001, 2단 2.8419). 원본의 도그 클러치 위치 이득 0.01과 마찰 근사는 PC 탐침으로 확인했다.
"""
function NineSpeedTransmission(; time_constant_s=0.05, initial_gear=0)
    # 행 순서: 9단, …, 1단, 후진, 중립. 열 순서: A B C D E F.
    table = ([0, 1, 0, 1, 1, 0], [0, 0, 1, 1, 1, 0], [1, 0, 0, 1, 1, 0], [1, 0, 1, 0, 1, 0], [1, 1, 0, 0, 1, 0],
        [1, 0, 0, 0, 1, 1], [1, 1, 0, 0, 0, 1], [1, 0, 1, 0, 0, 1], [1, 0, 0, 1, 0, 1], [0, 1, 0, 1, 0, 1],
        [0, 0, 0, 1, 0, 1])
    names = ("DogClutchA", "ClutchB", "BrakeC", "BrakeD", "ClutchE", "DogClutchF")
    # 마디: B 입력 (1), F 출력 (2). 도그 A는 입력 (링)과 n13 (허브), 도그 F는 케이스 (링)와 n17 (허브).
    links = ((1, "n13"), (1, "n3"), (:ground, "n3"), (:ground, "n6"), (1, "n10"), (:ground, "n17"))
    locked = (false, false, false, true, false, true)
    clutches = [TransmissionClutchSpec(names[k], links[k][1], links[k][2], schedule_column(table, k), locked[k])
        for k in 1:6]
    dog = scheduled_clutch_options(:dog; time_constant_s, load_gain=0.01)
    options = [dog, scheduled_clutch_options(:cone; time_constant_s, load_gain=1e4),
        scheduled_clutch_options(:brake; time_constant_s, load_gain=1e5),
        scheduled_clutch_options(:brake; time_constant_s, load_gain=1e5),
        scheduled_clutch_options(:cone; time_constant_s, load_gain=1e5), dog]
    gears = (
        ("pg1", PlanetaryGear(; ring_sun_ratio=86 / 42), ("n18", "n13", "n3")),
        ("pg2", PlanetaryGear(; ring_sun_ratio=133 / 91), ("n18", "n6", "n13")),
        ("pg3", PlanetaryGear(; ring_sun_ratio=110 / 42), ("n10", "n18", "n17")),
        ("pg4", PlanetaryGear(; ring_sun_ratio=110 / 42), (2, "n10", "n17")),
    )
    inertias = (("n13_inertia", "n13", 0.01), ("n17_inertia", "n17", 0.01))
    return build_transmission(9, clutches, options, gears, inertias; initial_gear)
end
