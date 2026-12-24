# 등온 액체 (IL) 오리피스 블록: Orifice (IL), Spool Orifice (IL), Variable Overlapping Orifice (IL),
# Annular Leakage (IL). 압력-유량 식은 `liquid_orifice_mass_flow`이고, 블록마다 면적 식만 다르다.

"""
    check_below_port_area(largest_area_m2, port_area_m2, name)

가장 큰 열림 면적이 포트 면적보다 작은지 검사한다. r = S/A_port ≥ 1이면 유량 식의 √(1 − r²)가 정의되지 않는다.
"""
function check_below_port_area(largest_area_m2, port_area_m2, name)
    if largest_area_m2 >= port_area_m2
        throw(ArgumentError("$name must be less than port_area_m2"))
    end
    return nothing
end

"""
    OrificeIL(; orifice_type=:variable, parameterization=:linear, area_m2=1e-5, discharge_coefficient=0.64,
        critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false, closed_position_m=0,
        opening_orientation=:positive, travel_m=5e-3, maximum_area_m2=1e-5, leakage_area_m2=1e-10,
        smoothing_factor=0.01, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-5],
        pressure_drop_table_Pa=[-1e6, 1e6], flow_table_m3_s=[0 0; -1e-4 1e-4], extrapolation=:nearest)

A와 B 사이 오리피스. 질량 유량은 `liquid_orifice_mass_flow`다.

- `:constant`: 면적 S = area_m2.
- `:variable`: 입력 u [m] (조절 부재 위치)에서 열림 h = o (u − u_closed), o = ±1을 쓴다.
  - `:linear`: S = S_leak + λ_s (S_max − S_leak), λ = h/Δh (`linear_opening_area`).
  - `:area_table`: S = T(h) (표 보간, 결과는 S_leak 이상으로 자른다).
  - `:flow_table`: 부피 유량 표 q = T(h, Δp)에서 ṁ = ρ̄ q다.

검사: C_d, Re_c, A_port, Δh, S_max > 0, 0 < S_leak < S_max, 0 ≤ f ≤ 1, 표 격자점 증가, 가장 큰 면적 < A_port
(면적 표의 선형 외삽은 A_port = Inf일 때만).
"""
struct OrificeIL <: Component
    variable_area::Bool
    parameterization::Symbol
    area_m2::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    port_area_m2::Float64
    pressure_recovery::Bool
    closed_position_m::Float64
    orientation::Float64
    travel_m::Float64
    maximum_area_m2::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    opening_table_m::Vector{Float64}
    area_table_m2::Vector{Float64}
    pressure_drop_table_Pa::Vector{Float64}
    flow_table_m3_s::Matrix{Float64}
    extrapolation::Symbol
    fluid::IsothermalLiquidFluid
end

"""
    smoothing_parameter(value)

매끈하게 하는 계수 f를 검사한다 (0 ≤ f ≤ 1).
"""
function smoothing_parameter(value)
    factor = valve_parameter(value, :smoothing_factor)
    if factor < 0 || factor > 1
        throw(ArgumentError("smoothing_factor must be in [0, 1]"))
    end
    return factor
end

"""
    leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)

누설 면적과 최대 면적을 검사한다: 0 < S_leak < S_max.
"""
function leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    maximum_area_m2 = positive_valve_parameter(maximum_area_m2, :maximum_area_m2)
    if leakage_area_m2 >= maximum_area_m2
        throw(ArgumentError("leakage_area_m2 must be less than maximum_area_m2"))
    end
    return leakage_area_m2, maximum_area_m2
end

"""
    flow_table_parameters(opening_table_m, pressure_drop_table_Pa, flow_table_m3_s)

2차원 유량 표를 검사한다. 행은 열림 격자점, 열은 압력차 격자점이다.
"""
function flow_table_parameters(opening_table_m, pressure_drop_table_Pa, flow_table_m3_s)
    openings, _ = valve_table(opening_table_m, zeros(length(opening_table_m)), :opening_table_m)
    drops, _ = valve_table(pressure_drop_table_Pa, zeros(length(pressure_drop_table_Pa)), :pressure_drop_table_Pa)
    if size(flow_table_m3_s) != (length(openings), length(drops))
        throw(ArgumentError("flow_table_m3_s must have size (openings, pressure drops)"))
    end
    flows = Matrix{Float64}(undef, size(flow_table_m3_s)...)
    for i in axes(flow_table_m3_s, 1)
        for j in axes(flow_table_m3_s, 2)
            flows[i, j] = valve_parameter(flow_table_m3_s[i, j], :flow_table_m3_s)
        end
    end
    return openings, drops, flows
end

function OrificeIL(; orifice_type=:variable, parameterization=:linear, area_m2=1e-5, discharge_coefficient=0.64,
        critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false, closed_position_m=0,
        opening_orientation=:positive, travel_m=5e-3, maximum_area_m2=1e-5, leakage_area_m2=1e-10,
        smoothing_factor=0.01, opening_table_m=[0, 5e-3], area_table_m2=[1e-10, 1e-5],
        pressure_drop_table_Pa=[-1e6, 1e6], flow_table_m3_s=[0 0; -1e-4 1e-4], extrapolation=:nearest)
    orifice_type = liquid_choice(orifice_type, :orifice_type, (:constant, :variable))
    parameterization = liquid_choice(parameterization, :parameterization, (:linear, :area_table, :flow_table))
    discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery =
        liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    area_m2 = positive_valve_parameter(area_m2, :area_m2)
    closed_position_m = valve_parameter(closed_position_m, :closed_position_m)
    orientation = orientation_sign(opening_orientation)
    travel_m = positive_valve_parameter(travel_m, :travel_m)
    leakage_area_m2, maximum_area_m2 = leakage_and_maximum_area(leakage_area_m2, maximum_area_m2)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    extrapolation = table_extrapolation(extrapolation)
    if orifice_type === :constant
        if area_m2 >= port_area_m2
            throw(ArgumentError("area_m2 must be less than port_area_m2"))
        end
    end
    if orifice_type === :variable && parameterization === :linear
        if maximum_area_m2 >= port_area_m2
            throw(ArgumentError("maximum_area_m2 must be less than port_area_m2"))
        end
    end
    # 표는 고른 매개변수화에서만 검사한다. 쓰지 않는 표는 자리만 채운다.
    opening_m = Float64[0.0, 1.0]
    area_values_m2 = Float64[leakage_area_m2, leakage_area_m2]
    drops_Pa = Float64[-1.0, 1.0]
    flows_m3_s = zeros(2, 2)
    if orifice_type === :variable && parameterization === :area_table
        opening_m, area_values_m2 = valve_table(opening_table_m, area_table_m2, :area_table_m2)
        for value in area_values_m2
            if value <= 0
                throw(ArgumentError("area_table_m2 must be positive"))
            end
        end
        # 선형 외삽은 면적 상한이 없어 포트 면적과 함께 쓸 수 없다.
        if extrapolation === :linear && !isinf(port_area_m2)
            throw(ArgumentError("area table with linear extrapolation needs port_area_m2 = Inf"))
        end
        check_below_port_area(maximum(area_values_m2), port_area_m2, "area_table_m2")
    end
    if orifice_type === :variable && parameterization === :flow_table
        opening_m, drops_Pa, flows_m3_s = flow_table_parameters(opening_table_m, pressure_drop_table_Pa,
            flow_table_m3_s)
    end
    return OrificeIL(orifice_type === :variable, parameterization, area_m2, discharge_coefficient,
        critical_reynolds, port_area_m2, pressure_recovery, closed_position_m, orientation, travel_m,
        maximum_area_m2, leakage_area_m2, smoothing_factor, opening_m, area_values_m2, drops_Pa, flows_m3_s,
        extrapolation, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::OrificeIL, port_parameters) = replace_valve_fluid(component, port_parameters[1])
port_domains(::OrificeIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(component::OrificeIL) = component.variable_area ? 1 : 0
is_linear(::OrificeIL) = false

"""
    orifice_il_area(component, position_m)

조절 부재 위치 u [m]에서 Orifice (IL)의 면적 S [m²]를 반환한다.
"""
function orifice_il_area(component::OrificeIL, position_m)
    if !component.variable_area
        return component.area_m2
    end
    opening_m = component.orientation * (position_m - component.closed_position_m)
    if component.parameterization === :linear
        return linear_opening_area(opening_m, component.travel_m, component.maximum_area_m2,
            component.leakage_area_m2, component.smoothing_factor)
    end
    area_m2, _ = table_value(component.opening_table_m, component.area_table_m2, opening_m,
        component.extrapolation)
    return max(area_m2, component.leakage_area_m2)
end

@inline function evaluate!(residual, jacobian, component::OrificeIL, view, point, mode)
    fluid = component.fluid
    pressure_a_Pa = across(point, view, 1)
    pressure_b_Pa = across(point, view, 2)
    position_m = component.variable_area ? input(point, view, 1) : 0.0
    if component.variable_area && component.parameterization === :flow_table
        opening_m = component.orientation * (position_m - component.closed_position_m)
        difference_Pa = pressure_a_Pa - pressure_b_Pa
        flow_m3_s, flow_slope = table_value_2d(component.opening_table_m, component.pressure_drop_table_Pa,
            component.flow_table_m3_s, opening_m, difference_Pa, component.extrapolation)
        density_a = liquid_density(fluid, pressure_a_Pa)
        density_b = liquid_density(fluid, pressure_b_Pa)
        average_density = (density_a + density_b) / 2
        # ṁ = ρ̄ q(h, Δp): ∂ṁ/∂p_A = ρ̄ ∂q/∂Δp + q ρ′(p_A)/2.
        mass_flow_kg_s = average_density * flow_m3_s
        slope_a = average_density * flow_slope + flow_m3_s * liquid_density_slope(fluid, pressure_a_Pa) / 2
        slope_b = -average_density * flow_slope + flow_m3_s * liquid_density_slope(fluid, pressure_b_Pa) / 2
        return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
    end
    area_m2 = orifice_il_area(component, position_m)
    mass_flow_kg_s, slope_a, slope_b = liquid_orifice_mass_flow(fluid, area_m2, component.port_area_m2,
        component.discharge_coefficient, component.critical_reynolds, component.pressure_recovery,
        pressure_a_Pa, pressure_b_Pa)
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

"""
    SpoolOrificeIL(; geometry=:round_holes, hole_diameter_m=5e-3, hole_count=4, slot_width_m=1e-2,
        maximum_opening_m=5e-3, closed_position_m=0, opening_orientation=:positive, leakage_area_m2=1e-10,
        smoothing_factor=0.01, discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)

스풀이 슬리브의 구멍을 여는 오리피스. 입력 u [m]는 스풀 위치, 열림 h = o (u − u_closed)다.

- `:round_holes`: 지름 d인 구멍 n개. λ = h/d를 매끈하게 자른 h_s = λ_s d로 S = n S_hole(h_s) + S_leak,
  S_hole은 `round_hole_area`다.
- `:rectangular_slot`: 폭 w의 슬롯. λ = h/h_max로 S = S_leak + λ_s w h_max다.

유량은 `liquid_orifice_mass_flow`다. 검사: d, w, h_max > 0, n ≥ 1 정수, S_leak > 0.
"""
struct SpoolOrificeIL <: Component
    round_holes::Bool
    hole_diameter_m::Float64
    hole_count::Int
    slot_width_m::Float64
    maximum_opening_m::Float64
    closed_position_m::Float64
    orientation::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    port_area_m2::Float64
    pressure_recovery::Bool
    fluid::IsothermalLiquidFluid
end

"""
    hole_count_parameter(value)

구멍 개수를 검사한다 (1 이상의 정수).
"""
function hole_count_parameter(value)
    if !isa(value, Integer) || value < 1
        throw(ArgumentError("hole_count must be a positive integer"))
    end
    return Int(value)
end

function SpoolOrificeIL(; geometry=:round_holes, hole_diameter_m=5e-3, hole_count=4, slot_width_m=1e-2,
        maximum_opening_m=5e-3, closed_position_m=0, opening_orientation=:positive, leakage_area_m2=1e-10,
        smoothing_factor=0.01, discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false)
    geometry = liquid_choice(geometry, :geometry, (:round_holes, :rectangular_slot))
    hole_diameter_m = positive_valve_parameter(hole_diameter_m, :hole_diameter_m)
    hole_count = hole_count_parameter(hole_count)
    slot_width_m = positive_valve_parameter(slot_width_m, :slot_width_m)
    maximum_opening_m = positive_valve_parameter(maximum_opening_m, :maximum_opening_m)
    closed_position_m = valve_parameter(closed_position_m, :closed_position_m)
    orientation = orientation_sign(opening_orientation)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery =
        liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    # 다 열린 면적: 둥근 구멍 n π d²/4, 사각 슬롯 w h_max (+ 누설).
    open_area_m2 = slot_width_m * maximum_opening_m
    if geometry === :round_holes
        open_area_m2 = hole_count * π * hole_diameter_m^2 / 4
    end
    check_below_port_area(open_area_m2 + leakage_area_m2, port_area_m2, "spool orifice area")
    return SpoolOrificeIL(geometry === :round_holes, hole_diameter_m, hole_count, slot_width_m, maximum_opening_m,
        closed_position_m, orientation, leakage_area_m2, smoothing_factor, discharge_coefficient,
        critical_reynolds, port_area_m2, pressure_recovery, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::SpoolOrificeIL, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::SpoolOrificeIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(::SpoolOrificeIL) = 1
is_linear(::SpoolOrificeIL) = false

"""
    spool_orifice_area(component, position_m)

스풀 위치 u [m]에서 Spool Orifice의 면적 S [m²]를 반환한다.
"""
function spool_orifice_area(component, position_m)
    opening_m = component.orientation * (position_m - component.closed_position_m)
    if component.round_holes
        diameter_m = component.hole_diameter_m
        fraction = smoothed_opening_fraction(opening_m / diameter_m, component.smoothing_factor)
        hole_area_m2 = round_hole_area(diameter_m, fraction * diameter_m)
        return component.hole_count * hole_area_m2 + component.leakage_area_m2
    end
    open_area_m2 = component.slot_width_m * component.maximum_opening_m
    fraction = smoothed_opening_fraction(opening_m / component.maximum_opening_m, component.smoothing_factor)
    return component.leakage_area_m2 + fraction * open_area_m2
end

@inline function evaluate!(residual, jacobian, component::SpoolOrificeIL, view, point, mode)
    area_m2 = spool_orifice_area(component, input(point, view, 1))
    mass_flow_kg_s, slope_a, slope_b = liquid_orifice_mass_flow(component.fluid, area_m2, component.port_area_m2,
        component.discharge_coefficient, component.critical_reynolds, component.pressure_recovery,
        across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

"""
    VariableOverlappingOrificeIL(; sleeve_hole_diameter_m=5e-3, spool_hole_diameter_m=5e-3, hole_count=1,
        closed_position_m=0, opening_orientation=:positive, leakage_area_m2=1e-10, smoothing_factor=0.01,
        discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false)

슬리브 구멍 (지름 d₁)과 스풀 구멍 (지름 d₂)이 겹친 오리피스. 입력 u [m]는 스풀 위치다.
겹침 h = o (u − u_closed)에서 두 중심 거리 c = |r₁ + r₂ − h|이고 (동심 위치를 지나면 다시 닫힌다),
S = n S_overlap(r₁, r₂, c) + S_leak (`circle_overlap_area`)다. 겹침은 λ = h/(2 min(r₁, r₂) )를
매끈하게 잘라 쓴다. 유량은 `liquid_orifice_mass_flow`다.
"""
struct VariableOverlappingOrificeIL <: Component
    sleeve_hole_diameter_m::Float64
    spool_hole_diameter_m::Float64
    hole_count::Int
    closed_position_m::Float64
    orientation::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    discharge_coefficient::Float64
    critical_reynolds::Float64
    port_area_m2::Float64
    pressure_recovery::Bool
    fluid::IsothermalLiquidFluid
end

function VariableOverlappingOrificeIL(; sleeve_hole_diameter_m=5e-3, spool_hole_diameter_m=5e-3, hole_count=1,
        closed_position_m=0, opening_orientation=:positive, leakage_area_m2=1e-10, smoothing_factor=0.01,
        discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf, pressure_recovery=false)
    sleeve_hole_diameter_m = positive_valve_parameter(sleeve_hole_diameter_m, :sleeve_hole_diameter_m)
    spool_hole_diameter_m = positive_valve_parameter(spool_hole_diameter_m, :spool_hole_diameter_m)
    hole_count = hole_count_parameter(hole_count)
    closed_position_m = valve_parameter(closed_position_m, :closed_position_m)
    orientation = orientation_sign(opening_orientation)
    leakage_area_m2 = positive_valve_parameter(leakage_area_m2, :leakage_area_m2)
    smoothing_factor = smoothing_parameter(smoothing_factor)
    discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery =
        liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    # 다 겹친 면적: n π min(d₁, d₂)²/4 (+ 누설).
    overlap_area_m2 = hole_count * π * min(sleeve_hole_diameter_m, spool_hole_diameter_m)^2 / 4
    check_below_port_area(overlap_area_m2 + leakage_area_m2, port_area_m2, "overlapping orifice area")
    return VariableOverlappingOrificeIL(sleeve_hole_diameter_m, spool_hole_diameter_m, hole_count,
        closed_position_m, orientation, leakage_area_m2, smoothing_factor, discharge_coefficient,
        critical_reynolds, port_area_m2, pressure_recovery, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::VariableOverlappingOrificeIL, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::VariableOverlappingOrificeIL) = (IsothermalLiquid, IsothermalLiquid)
component_inputs(::VariableOverlappingOrificeIL) = 1
is_linear(::VariableOverlappingOrificeIL) = false

"""
    overlapping_orifice_area(sleeve_diameter_m, spool_diameter_m, hole_count, opening_m, leakage_area_m2,
        smoothing_factor)

두 둥근 구멍이 겹침 h [m]만큼 겹쳤을 때의 전체 면적 [m²]이다. 완전 겹침 거리는 h_full = 2 min(r₁, r₂)다.
동심 위치 h = r₁ + r₂를 지나면 다시 닫힌다: 겹침은 r₁ + r₂ − |r₁ + r₂ − h|로 접어서 쓴다 (좌우 대칭).
"""
function overlapping_orifice_area(sleeve_diameter_m, spool_diameter_m, hole_count, opening_m, leakage_area_m2,
        smoothing_factor)
    sleeve_radius_m = sleeve_diameter_m / 2
    spool_radius_m = spool_diameter_m / 2
    full_overlap_m = 2 * min(sleeve_radius_m, spool_radius_m)
    # 동심 위치 (h = r₁ + r₂)를 지나면 다시 닫힌다 (좌우 대칭, PC Simscape 비교, 작업 175).
    concentric_m = sleeve_radius_m + spool_radius_m
    mirrored_m = concentric_m - abs(concentric_m - opening_m)
    fraction = smoothed_opening_fraction(mirrored_m / full_overlap_m, smoothing_factor)
    distance_m = sleeve_radius_m + spool_radius_m - fraction * full_overlap_m
    overlap_m2 = circle_overlap_area(sleeve_radius_m, spool_radius_m, distance_m)
    return hole_count * overlap_m2 + leakage_area_m2
end

@inline function evaluate!(residual, jacobian, component::VariableOverlappingOrificeIL, view, point, mode)
    opening_m = component.orientation * (input(point, view, 1) - component.closed_position_m)
    area_m2 = overlapping_orifice_area(component.sleeve_hole_diameter_m, component.spool_hole_diameter_m,
        component.hole_count, opening_m, component.leakage_area_m2, component.smoothing_factor)
    mass_flow_kg_s, slope_a, slope_b = liquid_orifice_mass_flow(component.fluid, area_m2, component.port_area_m2,
        component.discharge_coefficient, component.critical_reynolds, component.pressure_recovery,
        across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

"""
    AnnularLeakageIL(; inner_diameter_m=9.98e-3, outer_diameter_m=1e-2, length_m=1e-2, eccentricity_ratio=0)

두 원통 사이 고리 틈의 층류 누설. A에서 B로 흐르는 질량 유량은

    ṁ = G (1 + 3/2 ε²) Δp/(ν L),  G = π (D⁴ − d⁴ − (D² − d²)²/ln(D/d))/128

D, d [m]는 바깥, 안 지름, L [m]는 고리 길이, ε는 편심비 (편심 거리/반지름 틈, 0 ≤ ε ≤ 1)다.
검사: d, L > 0, D > d, 0 ≤ ε ≤ 1.
"""
struct AnnularLeakageIL <: Component
    geometry_m4::Float64
    length_m::Float64
    eccentricity_factor::Float64
    fluid::IsothermalLiquidFluid
end

function AnnularLeakageIL(; inner_diameter_m=9.98e-3, outer_diameter_m=1e-2, length_m=1e-2, eccentricity_ratio=0)
    inner_diameter_m = positive_valve_parameter(inner_diameter_m, :inner_diameter_m)
    outer_diameter_m = valve_parameter(outer_diameter_m, :outer_diameter_m)
    if outer_diameter_m <= inner_diameter_m
        throw(ArgumentError("outer_diameter_m must exceed inner_diameter_m"))
    end
    length_m = positive_valve_parameter(length_m, :length_m)
    eccentricity_ratio = valve_parameter(eccentricity_ratio, :eccentricity_ratio)
    if eccentricity_ratio < 0 || eccentricity_ratio > 1
        throw(ArgumentError("eccentricity_ratio must be in [0, 1]"))
    end
    # 동심 고리의 하겐-푸아죄유 단면 계수.
    area_term_m4 = (outer_diameter_m^2 - inner_diameter_m^2)^2 / log(outer_diameter_m / inner_diameter_m)
    geometry_m4 = π * (outer_diameter_m^4 - inner_diameter_m^4 - area_term_m4) / 128
    eccentricity_factor = 1 + 1.5 * eccentricity_ratio^2
    return AnnularLeakageIL(geometry_m4, length_m, eccentricity_factor, DEFAULT_ISOTHERMAL_LIQUID)
end

with_domain_parameters(component::AnnularLeakageIL, port_parameters) =
    replace_valve_fluid(component, port_parameters[1])
port_domains(::AnnularLeakageIL) = (IsothermalLiquid, IsothermalLiquid)
is_linear(::AnnularLeakageIL) = true

@inline function evaluate!(residual, jacobian, component::AnnularLeakageIL, view, point, mode)
    # ṁ = ρ Q = G k_ε Δp/(ν L): 동점성 계수를 쓰면 밀도가 약분된다.
    conductance = component.geometry_m4 * component.eccentricity_factor /
        (component.fluid.kinematic_viscosity_m2_s * component.length_m)
    mass_flow_kg_s = conductance * across_difference(point, view)
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, conductance, -conductance)
end
