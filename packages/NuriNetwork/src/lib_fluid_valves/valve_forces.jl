# 유압 밸브 힘 (H): Valve Hydraulic Force, Spool Orifice Hydraulic Force.
# 두 블록 모두 힘 [N]을 신호로 내보낸다. 힘을 기계 망에 걸려면 Ideal Force Source에 잇는다.

"""
    ValveHydraulicForceH(; initial_opening_m=0, opening_orientation=:positive,
        opening_table_m=[0, 0.001, 0.002, 0.003, 0.004], pressure_table_Pa=[-1e7, -7.5e6, -5e6, -2.5e6, 0, 2.5e6, 5e6,
        7.5e6, 1e7], force_table_N=VALVE_FORCE_TABLE_N, extrapolation=:linear)

오리피스를 지나는 흐름이 밸브에 거는 축 방향 정적 힘 (표). 포트 A, B는 압력만 재고 흐름이 없다.
입력 S [m]는 밸브 조절 부재 위치, 출력 F [N]이다.

    F = T(Δp, h),  Δp = p_A − p_B,  h = x₀ + ε S

T는 2차원 표 (행: 압력차, 열: 열림)의 쌍선형 보간이다. 검사: 표 격자점 증가, 표 크기 = (압력 수, 열림 수).
"""
struct ValveHydraulicForceH <: Component
    initial_opening_m::Float64
    orientation::Float64
    opening_table_m::Vector{Float64}
    pressure_table_Pa::Vector{Float64}
    force_table_N::Matrix{Float64}
    extrapolation::Symbol
end

# 문서 기본 힘 표 [N] (행: 압력차 9개, 열: 열림 5개).
const VALVE_FORCE_TABLE_N = [
    0.0 -127.3576 -27.8944 227.2513 575.3104
    0.0 -95.5182 -20.9208 170.4385 431.4828
    0.0 -63.6788 -13.9472 113.6256 287.6552
    0.0 -31.8394 -6.9736 56.8128 143.8276
    0.0 0.0 0.0 0.0 0.0
    196.3495 120.7506 97.5709 111.9898 150.9306
    392.6991 241.5013 195.1418 223.9797 301.8613
    589.0486 362.2519 292.7126 335.9695 452.7919
    785.3982 483.0025 390.2835 447.9594 603.7225
]

function ValveHydraulicForceH(; initial_opening_m=0, opening_orientation=:positive,
        opening_table_m=[0, 0.001, 0.002, 0.003, 0.004],
        pressure_table_Pa=[-1e7, -7.5e6, -5e6, -2.5e6, 0, 2.5e6, 5e6, 7.5e6, 1e7],
        force_table_N=VALVE_FORCE_TABLE_N, extrapolation=:linear)
    initial_opening_m = valve_parameter(initial_opening_m, :initial_opening_m)
    orientation = orientation_sign(opening_orientation)
    openings_m = increasing_breakpoints(opening_table_m, :opening_table_m)
    pressures_Pa = increasing_breakpoints(pressure_table_Pa, :pressure_table_Pa)
    forces_N = Float64.(force_table_N)
    if size(forces_N) != (length(pressures_Pa), length(openings_m))
        throw(ArgumentError("force_table_N must have one row per pressure and one column per opening"))
    end
    extrapolation = table_extrapolation(extrapolation)
    return ValveHydraulicForceH(initial_opening_m, orientation, openings_m, pressures_Pa, forces_N, extrapolation)
end

"""
    increasing_breakpoints(values, name)

표 격자점을 검사한다 (2개 이상, 엄격히 증가).
"""
function increasing_breakpoints(values, name)
    breakpoints = Float64[valve_parameter(value, name) for value in values]
    if length(breakpoints) < 2
        throw(ArgumentError("$name must have at least two points"))
    end
    for i in 1:(length(breakpoints) - 1)
        if breakpoints[i + 1] <= breakpoints[i]
            throw(ArgumentError("$name must be strictly increasing"))
        end
    end
    return breakpoints
end

port_domains(::ValveHydraulicForceH) = (Hydraulic, Hydraulic)
component_inputs(::ValveHydraulicForceH) = 1
component_outputs(::ValveHydraulicForceH) = 1
is_linear(::ValveHydraulicForceH) = false

# 포트로 흐름이 없다.
@inline evaluate!(residual, jacobian, ::ValveHydraulicForceH, view, point, mode) = nothing

@inline function component_outputs!(y, component::ValveHydraulicForceH, view, point, mode)
    drop_Pa = across(point, view, 1) - across(point, view, 2)
    opening_m = component.initial_opening_m + component.orientation * input(point, view, 1)
    force_N, _ = table_value_2d(component.pressure_table_Pa, component.opening_table_m, component.force_table_N,
        drop_Pa, opening_m, component.extrapolation)
    y[view.outputs[1]] = force_N
    return nothing
end

"""
    SpoolOrificeHydraulicForceH(; geometry=:rectangular_slot, slot_width_m=0.01, radial_clearance_m=1e-5,
        hole_diameter_m=0.005, hole_count=4, initial_opening_m=0, opening_orientation=:positive)

날카로운 스풀 모서리 오리피스의 정상 축 방향 유동력 (H). 오리피스와 직렬로 잇는다. 포트 A, B 사이에서
p_A = p_B를 두고 흐르는 부피 유량 q (내부 미지수)를 잰다. 입력 S [m], 출력 F [N]. ε = 1이면 F < 0 (닫는 쪽)이다.

    F = −ε ρ q²/A cos θ,  θ = 0.3663 + 0.8373 (1 − exp(−x/(1.848 δ))),  x = x₀ + ε S

- 사각 슬롯: A = w √(x² + δ²) (x > 0), A = w δ (x ≤ 0).
- 둥근 구멍: A = A_min + Z d²/8 (α − sin α), α = 2 acos(1 − 2x/d) (0 ≤ x ≤ d), A_min = Z d δ,
  x < 0이면 A_min, x > d이면 A_min + Z π d²/4.

부호, 분류각 식의 δ, 둥근 구멍의 Z는 Simscape R2026a 수치와 맞춰 확인했다 (6자리 일치).
"""
struct SpoolOrificeHydraulicForceH <: Component
    round_holes::Bool
    slot_width_m::Float64
    radial_clearance_m::Float64
    hole_diameter_m::Float64
    hole_count::Int
    initial_opening_m::Float64
    orientation::Float64
    fluid::HydraulicFluid
end

function SpoolOrificeHydraulicForceH(; geometry=:rectangular_slot, slot_width_m=0.01, radial_clearance_m=1e-5,
        hole_diameter_m=0.005, hole_count=4, initial_opening_m=0, opening_orientation=:positive)
    geometry = liquid_choice(geometry, :geometry, (:rectangular_slot, :round_holes))
    slot_width_m = positive_valve_parameter(slot_width_m, :slot_width_m)
    radial_clearance_m = positive_valve_parameter(radial_clearance_m, :radial_clearance_m)
    hole_diameter_m = positive_valve_parameter(hole_diameter_m, :hole_diameter_m)
    hole_count = hole_count_parameter(hole_count)
    initial_opening_m = valve_parameter(initial_opening_m, :initial_opening_m)
    orientation = orientation_sign(opening_orientation)
    return SpoolOrificeHydraulicForceH(geometry === :round_holes, slot_width_m, radial_clearance_m, hole_diameter_m,
        hole_count, initial_opening_m, orientation, DEFAULT_HYDRAULIC_FLUID)
end

with_domain_parameters(component::SpoolOrificeHydraulicForceH, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::SpoolOrificeHydraulicForceH) = (Hydraulic, Hydraulic)
component_internals(::SpoolOrificeHydraulicForceH) = 1
component_inputs(::SpoolOrificeHydraulicForceH) = 1
component_outputs(::SpoolOrificeHydraulicForceH) = 1

# 흐름 센서처럼 p_A = p_B를 두고 유량 q를 내부 미지수로 둔다.
@inline function evaluate!(residual, jacobian, ::SpoolOrificeHydraulicForceH, view, point, mode)
    return evaluate_across_source!(residual, jacobian, view, point, 0.0)
end

"""
    spool_hydraulic_force_area(component, opening_m)

유동력 식의 오리피스 면적 A [m²]이다 (슬롯 또는 둥근 구멍, 반지름 틈새 δ 포함).
"""
function spool_hydraulic_force_area(component::SpoolOrificeHydraulicForceH, opening_m)
    clearance_m = component.radial_clearance_m
    if !component.round_holes
        if opening_m <= 0
            return component.slot_width_m * clearance_m
        end
        return component.slot_width_m * sqrt(opening_m^2 + clearance_m^2)
    end
    diameter_m = component.hole_diameter_m
    count = component.hole_count
    minimum_m2 = count * diameter_m * clearance_m
    if opening_m <= 0
        return minimum_m2
    end
    if opening_m >= diameter_m
        return minimum_m2 + count * π * diameter_m^2 / 4
    end
    angle_rad = 2 * acos(1 - 2 * opening_m / diameter_m)
    return minimum_m2 + count * diameter_m^2 / 8 * (angle_rad - sin(angle_rad))
end

@inline function component_outputs!(y, component::SpoolOrificeHydraulicForceH, view, point, mode)
    opening_m = component.initial_opening_m + component.orientation * input(point, view, 1)
    flow_m3_s = internal(point, view, 1)
    area_m2 = spool_hydraulic_force_area(component, opening_m)
    jet_angle = spool_jet_angle(max(opening_m, 0.0), component.radial_clearance_m)
    density = component.fluid.density_kg_m3
    y[view.outputs[1]] = -component.orientation * density * flow_m3_s^2 / area_m2 * cos(jet_angle)
    return nothing
end
