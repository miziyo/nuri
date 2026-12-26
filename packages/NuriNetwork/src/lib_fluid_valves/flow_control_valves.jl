# 유량 제어 밸브 블록 Ball, Gate, Needle, Poppet Valve (IL, H, G, TL, MA).
# 면적은 `valve_geometries.jl`의 기하 식이고, 압력-유량 식은 분야마다 다르다.
# - IL: `liquid_orifice_mass_flow`, H: `hydraulic_reynolds_orifice_flow`,
# - G, TL, MA: 그 분야의 국부 조임 (Local Restriction)에 면적을 넘긴다.

"""
    LiquidOrificeFlow(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery, fluid)

등온 액체 (IL) 밸브의 압력-유량 식 설정이다 (`liquid_orifice_mass_flow`).
"""
struct LiquidOrificeFlow
    discharge_coefficient::Float64
    critical_reynolds::Float64
    port_area_m2::Float64
    pressure_recovery::Bool
    fluid::IsothermalLiquidFluid
end

"""
    HydraulicOrificeFlow(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds, fluid)

유압 (H) 밸브의 압력-유량 식 설정이다 (`hydraulic_orifice_flow`).

    q = C_d S √(2/ρ) Δp/(Δp² + p_cr²)^(1/4)

층류 전이 압력 p_cr는 `:pressure_ratio` (Simscape 기본)이면 (p_A + p_B + 2 p_atm)/2 (1 − B_lam),
`:reynolds`이면 ρ/2 (Re_cr ν/(C_d D_H))²다.
"""
struct HydraulicOrificeFlow
    discharge_coefficient::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

"""
    GeometryValve(geometry, closed_position, leakage_area_m2, smoothing_factor, flow)

기하로 면적을 정하는 2포트 밸브. 입력 u (위치 [m] 또는 회전각 [rad])에서 열림 h = u − u_closed,
면적 S = S_open(h_s) + S_leak (`geometric_opening_area`)이다. `flow`가 압력-유량 식을 정한다:
`LiquidOrificeFlow`, `HydraulicOrificeFlow`, 또는 국부 조임 (`LocalRestrictionG`, `LocalRestrictionTL`,
`LocalRestrictionMA`).
"""
struct GeometryValve{F, G <: ValveGeometry} <: Component
    geometry::G
    closed_position::Float64
    leakage_area_m2::Float64
    smoothing_factor::Float64
    flow::F
end

const DomainValveRestriction = Union{LocalRestrictionG, LocalRestrictionTL, LocalRestrictionMA}

"""
    geometry_valve(geometry, flow; closed_position=0, leakage_area_m2=1e-10, smoothing_factor=0.01)

매개변수를 검사하고 `GeometryValve`를 만든다. 검사: 0 < S_leak < 최대 면적, 0 ≤ f ≤ 1.
"""
function geometry_valve(geometry, flow; closed_position=0, leakage_area_m2=1e-10, smoothing_factor=0.01)
    closed_position = valve_parameter(closed_position, :closed_position)
    leakage_area_m2, _ = leakage_and_maximum_area(leakage_area_m2, geometry_maximum_area(geometry))
    smoothing_factor = smoothing_parameter(smoothing_factor)
    return GeometryValve(geometry, closed_position, leakage_area_m2, smoothing_factor, flow)
end

"""
    liquid_valve_flow(; discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false, largest_area_m2)

등온 액체 밸브 유량 설정을 검사해 만든다. 검사: 최대 면적 < 포트 면적.
"""
function liquid_valve_flow(; discharge_coefficient=0.64, critical_reynolds=150, port_area_m2=Inf,
        pressure_recovery=false, largest_area_m2)
    discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery =
        liquid_orifice_settings(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery)
    if largest_area_m2 >= port_area_m2
        throw(ArgumentError("valve area must be less than port_area_m2"))
    end
    return LiquidOrificeFlow(discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery,
        DEFAULT_ISOTHERMAL_LIQUID)
end

"""
    hydraulic_valve_flow(; discharge_coefficient=0.7, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999,
        critical_reynolds=12)

유압 밸브 유량 설정을 검사해 만든다. 검사: C_d > 0, `:pressure_ratio`이면 0 < B_lam < 1, `:reynolds`이면 Re_cr > 0.
"""
function hydraulic_valve_flow(; discharge_coefficient=0.7, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999,
        critical_reynolds=12)
    discharge_coefficient = positive_valve_parameter(discharge_coefficient, :discharge_coefficient)
    laminar_spec, laminar_pressure_ratio, critical_reynolds = orifice_laminar_parameters(laminar_spec,
        laminar_pressure_ratio, critical_reynolds)
    return HydraulicOrificeFlow(discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds,
        DEFAULT_HYDRAULIC_FLUID)
end

"""
    hydraulic_valve_flow_at(flow, area_m2, pressure_a_Pa, pressure_b_Pa)

유압 유량 설정으로 면적 S에서 부피 유량 q와 (∂q/∂p_A, ∂q/∂p_B)를 반환한다.
"""
function hydraulic_valve_flow_at(flow::HydraulicOrificeFlow, area_m2, pressure_a_Pa, pressure_b_Pa)
    return hydraulic_orifice_flow(flow.fluid, area_m2, flow.discharge_coefficient, flow.laminar_spec,
        flow.laminar_pressure_ratio, flow.critical_reynolds, pressure_a_Pa, pressure_b_Pa)
end

"""
    domain_valve_flow(R; port_area_m2, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        critical_reynolds=150, pressure_recovery=true, largest_area_m2)

분야 R의 국부 조임 틀을 만든다. 검사: 최대 면적 < 포트 면적.
"""
function domain_valve_flow(R; port_area_m2, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        critical_reynolds=150, pressure_recovery=true, largest_area_m2)
    port_area_m2 = positive_valve_parameter(port_area_m2, :port_area_m2)
    if largest_area_m2 >= port_area_m2
        throw(ArgumentError("valve area must be less than port_area_m2"))
    end
    return domain_restriction_template(R; port_area_m2, discharge_coefficient, laminar_pressure_ratio,
        critical_reynolds, pressure_recovery, largest_area_m2)
end

function with_domain_parameters(component::GeometryValve, port_parameters)
    flow = flow_with_domain_parameters(component.flow, port_parameters)
    return GeometryValve(component.geometry, component.closed_position, component.leakage_area_m2,
        component.smoothing_factor, flow)
end

"""
    flow_with_domain_parameters(flow, port_parameters)

유량 설정에 연결 묶음의 물성을 넣는다.
"""
flow_with_domain_parameters(flow::LiquidOrificeFlow, port_parameters) = replace_valve_fluid(flow, port_parameters[1])
flow_with_domain_parameters(flow::HydraulicOrificeFlow, port_parameters) = replace_valve_fluid(flow, port_parameters[1])
flow_with_domain_parameters(flow::DomainValveRestriction, port_parameters) =
    with_domain_parameters(flow, port_parameters)

port_domains(::GeometryValve{LiquidOrificeFlow}) = (IsothermalLiquid, IsothermalLiquid)
port_domains(::GeometryValve{HydraulicOrificeFlow}) = (Hydraulic, Hydraulic)
port_domains(component::GeometryValve{<:DomainValveRestriction}) = port_domains(component.flow)
port_node_suffixes(component::GeometryValve{<:DomainValveRestriction}) = port_node_suffixes(component.flow)
component_internals(component::GeometryValve{<:DomainValveRestriction}) = component_internals(component.flow)
initial_internals(component::GeometryValve{<:DomainValveRestriction}) = initial_internals(component.flow)
component_inputs(::GeometryValve) = 1
is_linear(::GeometryValve) = false

function limit_newton_step!(component::GeometryValve{<:DomainValveRestriction}, view, p, step)
    return limit_newton_step!(component.flow, view, p, step)
end

@inline function newton_step_scale(component::GeometryValve{<:DomainValveRestriction}, view, p, step)
    return newton_step_scale(component.flow, view, p, step)
end

"""
    geometry_valve_area(component, view, point)

입력 1 (조절 부재 위치)에서 밸브 면적 S [m²]를 반환한다.
"""
function geometry_valve_area(component::GeometryValve, view, point)
    opening = input(point, view, 1) - component.closed_position
    return geometric_opening_area(component.geometry, opening, component.leakage_area_m2,
        component.smoothing_factor, smooths_valve_area(component.flow))
end

"""
    smooths_valve_area(flow)

기체와 습공기 밸브는 열림이 아니라 면적의 비를 매끈하게 한다 (`geometric_opening_area`의 `smooth_area`).
"""
smooths_valve_area(flow) = false
smooths_valve_area(::Union{LocalRestrictionG, LocalRestrictionMA}) = true

@inline function evaluate!(residual, jacobian, component::GeometryValve{LiquidOrificeFlow}, view, point, mode)
    flow = component.flow
    area_m2 = geometry_valve_area(component, view, point)
    mass_flow_kg_s, slope_a, slope_b = liquid_orifice_mass_flow(flow.fluid, area_m2, flow.port_area_m2,
        flow.discharge_coefficient, flow.critical_reynolds, flow.pressure_recovery, across(point, view, 1),
        across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, mass_flow_kg_s, slope_a, slope_b)
end

@inline function evaluate!(residual, jacobian, component::GeometryValve{HydraulicOrificeFlow}, view, point, mode)
    flow = component.flow
    area_m2 = geometry_valve_area(component, view, point)
    flow_m3_s, slope_a, slope_b = hydraulic_valve_flow_at(flow, area_m2, across(point, view, 1), across(point, view, 2))
    return evaluate_liquid_flow!(residual, jacobian, view, flow_m3_s, slope_a, slope_b)
end

@inline function evaluate!(residual, jacobian, component::GeometryValve{<:DomainValveRestriction}, view, point,
        mode)
    area_m2 = geometry_valve_area(component, view, point)
    restriction = fixed_area_restriction(component.flow, area_m2)
    return evaluate!(residual, jacobian, restriction, view, point, mode)
end

# ---------------------------------------------------------------- 기하 선택 도우미

"""
    gate_geometry(orifice_diameter_m)

게이트 기하를 검사해 만든다 (d₀ > 0).
"""
gate_geometry(orifice_diameter_m) = GateGeometry(positive_valve_parameter(orifice_diameter_m, :orifice_diameter_m))

"""
    needle_geometry(orifice_diameter_m, cone_angle_deg)

니들 기하를 검사해 만든다 (d₀ > 0, 0 < θ < 180°).
"""
function needle_geometry(orifice_diameter_m, cone_angle_deg)
    return NeedleGeometry(positive_valve_parameter(orifice_diameter_m, :orifice_diameter_m),
        cone_angle_parameter(cone_angle_deg))
end

# ---------------------------------------------------------------- 등온 액체 (IL)

"""
    BallValveIL(; valve_port_area_m2=π*0.025^2/4, bore_area_m2=π*0.02^2/4, leakage_area_m2=1e-10,
        discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01)

회전 볼 밸브 (IL). 입력 φ [rad] (0 닫힘, π/2 열림), 면적은 `RotaryBallGeometry`, 유량은
`liquid_orifice_mass_flow` (압력 회복 없음)다.
"""
function BallValveIL(; valve_port_area_m2=π * 0.025^2 / 4, bore_area_m2=π * 0.02^2 / 4, leakage_area_m2=1e-10,
        discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01)
    geometry = rotary_ball_geometry(valve_port_area_m2, bore_area_m2)
    flow = liquid_valve_flow(; discharge_coefficient, critical_reynolds, largest_area_m2=geometry_maximum_area(geometry))
    return geometry_valve(geometry, flow; leakage_area_m2, smoothing_factor)
end

"""
    GateValveIL(; orifice_diameter_m=5e-3, closed_position_m=0, leakage_area_m2=1e-10, port_area_m2=Inf,
        discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01, pressure_recovery=false)

게이트 밸브 (IL). 입력 u [m], 열림 h = u − u_closed, 면적은 `GateGeometry`다.
"""
function GateValveIL(; orifice_diameter_m=5e-3, closed_position_m=0, leakage_area_m2=1e-10, port_area_m2=Inf,
        discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01, pressure_recovery=false)
    geometry = gate_geometry(orifice_diameter_m)
    flow = liquid_valve_flow(; discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery,
        largest_area_m2=geometry_maximum_area(geometry))
    return geometry_valve(geometry, flow; closed_position=closed_position_m, leakage_area_m2, smoothing_factor)
end

"""
    NeedleValveIL(; orifice_diameter_m=5e-3, cone_angle_deg=90, closed_position_m=0, leakage_area_m2=1e-10,
        port_area_m2=Inf, discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01,
        pressure_recovery=false)

니들 밸브 (IL). 입력 u [m], 열림 h = u − u_closed, 면적은 `NeedleGeometry`다.
"""
function NeedleValveIL(; orifice_diameter_m=5e-3, cone_angle_deg=90, closed_position_m=0, leakage_area_m2=1e-10,
        port_area_m2=Inf, discharge_coefficient=0.64, critical_reynolds=150, smoothing_factor=0.01,
        pressure_recovery=false)
    geometry = needle_geometry(orifice_diameter_m, cone_angle_deg)
    flow = liquid_valve_flow(; discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery,
        largest_area_m2=geometry_maximum_area(geometry))
    return geometry_valve(geometry, flow; closed_position=closed_position_m, leakage_area_m2, smoothing_factor)
end

"""
    PoppetValveIL(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120, closed_position_m=0,
        leakage_area_m2=1e-10, port_area_m2=Inf, discharge_coefficient=0.64, critical_reynolds=150,
        smoothing_factor=0.01, pressure_recovery=false)

포핏 밸브 (IL). 입력 u [m], 열림 h = u − u_closed, 면적은 `select_poppet_geometry`가 고른 기하다.
"""
function PoppetValveIL(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120, closed_position_m=0,
        leakage_area_m2=1e-10, port_area_m2=Inf, discharge_coefficient=0.64, critical_reynolds=150,
        smoothing_factor=0.01, pressure_recovery=false)
    geometry = select_poppet_geometry(; poppet_geometry, seat, stem_diameter_m, ball_diameter_m,
        orifice_diameter_m, cone_angle_deg)
    flow = liquid_valve_flow(; discharge_coefficient, critical_reynolds, port_area_m2, pressure_recovery,
        largest_area_m2=geometry_maximum_area(geometry))
    return geometry_valve(geometry, flow; closed_position=closed_position_m, leakage_area_m2, smoothing_factor)
end

# ---------------------------------------------------------------- 유압 (H)

"""
    BallValveH(; seat=:sharp_edged, ball_diameter_m=0.01, orifice_diameter_m=5e-3, cone_angle_deg=120,
        initial_opening_m=0, leakage_area_m2=1e-12, discharge_coefficient=0.65, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=10, smoothing_factor=0)

공 포핏 밸브 (H). 입력 x [m], 열림 h = x₀ + x, 면적은 공 포핏 기하, 유량은
`hydraulic_valve_flow_at`이다. 기하 식은 Ball Valve (IL)의 포핏 식을 가정했다 (.ssc 확인 대기).
"""
function BallValveH(; seat=:sharp_edged, ball_diameter_m=0.01, orifice_diameter_m=5e-3, cone_angle_deg=120,
        initial_opening_m=0, leakage_area_m2=1e-12, discharge_coefficient=0.65, laminar_spec=:pressure_ratio,
        laminar_pressure_ratio=0.999, critical_reynolds=10, smoothing_factor=0)
    seat = liquid_choice(seat, :seat, (:sharp_edged, :conical))
    geometry = ball_poppet_geometry(seat, ball_diameter_m, orifice_diameter_m, cone_angle_parameter(cone_angle_deg))
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    closed_position = -valve_parameter(initial_opening_m, :initial_opening_m)
    return geometry_valve(geometry, flow; closed_position, leakage_area_m2, smoothing_factor)
end

"""
    GateValveH(; orifice_diameter_m=5e-3, initial_opening_m=0, leakage_area_m2=1e-12, discharge_coefficient=0.65,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10, smoothing_factor=0)

게이트 밸브 (H). 입력 x [m], 열림 h = x₀ + x, 면적은 `HydraulicGateGeometry`다.
"""
function GateValveH(; orifice_diameter_m=5e-3, initial_opening_m=0, leakage_area_m2=1e-12,
        discharge_coefficient=0.65, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        smoothing_factor=0)
    geometry = HydraulicGateGeometry(positive_valve_parameter(orifice_diameter_m, :orifice_diameter_m))
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    closed_position = -valve_parameter(initial_opening_m, :initial_opening_m)
    return geometry_valve(geometry, flow; closed_position, leakage_area_m2, smoothing_factor)
end

"""
    NeedleValveH(; orifice_diameter_m=5e-3, cone_angle_deg=90, initial_opening_m=0, leakage_area_m2=1e-12,
        discharge_coefficient=0.65, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        smoothing_factor=0)

니들 밸브 (H). 입력 x [m], 열림 h = x₀ + x, 면적은 `NeedleGeometry`다.
"""
function NeedleValveH(; orifice_diameter_m=5e-3, cone_angle_deg=90, initial_opening_m=0, leakage_area_m2=1e-12,
        discharge_coefficient=0.65, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        smoothing_factor=0)
    geometry = needle_geometry(orifice_diameter_m, cone_angle_deg)
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    closed_position = -valve_parameter(initial_opening_m, :initial_opening_m)
    return geometry_valve(geometry, flow; closed_position, leakage_area_m2, smoothing_factor)
end

"""
    PoppetValveH(; stem_diameter_m=0.01, cone_angle_deg=120, initial_opening_m=0, leakage_area_m2=1e-12,
        discharge_coefficient=0.65, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        smoothing_factor=0)

원통 줄기 포핏 밸브 (H). 입력 x [m], 열림 h = x₀ + x, 면적은 `StemPoppetGeometry`다.
"""
function PoppetValveH(; stem_diameter_m=0.01, cone_angle_deg=120, initial_opening_m=0, leakage_area_m2=1e-12,
        discharge_coefficient=0.65, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=10,
        smoothing_factor=0)
    geometry = StemPoppetGeometry(positive_valve_parameter(stem_diameter_m, :stem_diameter_m),
        cone_angle_parameter(cone_angle_deg))
    flow = hydraulic_valve_flow(; discharge_coefficient, laminar_spec, laminar_pressure_ratio, critical_reynolds)
    closed_position = -valve_parameter(initial_opening_m, :initial_opening_m)
    return geometry_valve(geometry, flow; closed_position, leakage_area_m2, smoothing_factor)
end

# ---------------------------------------------------------------- 기체 (G), 열 액체 (TL), 습공기 (MA)

"""
    domain_ball_valve(R; valve_port_area_m2, bore_area_m2, leakage_fraction, smoothing_factor, restriction...)

분야 R의 회전 볼 밸브. 누설 면적은 S_leak = ε S_max (ε는 누설 비)다. 포트 면적은 밸브 포트 면적이다.
"""
function domain_ball_valve(R; valve_port_area_m2=π * 0.025^2 / 4, bore_area_m2=π * 0.02^2 / 4,
        leakage_fraction=1e-6, smoothing_factor=0.01, restriction...)
    geometry = rotary_ball_geometry(valve_port_area_m2, bore_area_m2)
    largest_area_m2 = geometry_maximum_area(geometry)
    leakage_fraction = positive_valve_parameter(leakage_fraction, :leakage_fraction)
    flow = domain_valve_flow(R; port_area_m2=valve_port_area_m2, largest_area_m2, restriction...)
    return geometry_valve(geometry, flow; leakage_area_m2=leakage_fraction * largest_area_m2, smoothing_factor)
end

"""
    domain_gate_valve(R; orifice_diameter_m, closed_position_m, leakage_fraction, smoothing_factor, port_area_m2,
        restriction...)

분야 R의 게이트 밸브 (`GateGeometry`). 누설 면적은 S_leak = ε S_max다.
"""
function domain_gate_valve(R; orifice_diameter_m=5e-3, closed_position_m=0, leakage_fraction=1e-6,
        smoothing_factor=0.01, port_area_m2=0.01, restriction...)
    geometry = gate_geometry(orifice_diameter_m)
    largest_area_m2 = geometry_maximum_area(geometry)
    leakage_fraction = positive_valve_parameter(leakage_fraction, :leakage_fraction)
    flow = domain_valve_flow(R; port_area_m2, largest_area_m2, restriction...)
    return geometry_valve(geometry, flow; closed_position=closed_position_m,
        leakage_area_m2=leakage_fraction * largest_area_m2, smoothing_factor)
end

"""
    domain_poppet_valve(R; poppet_geometry, seat, stem_diameter_m, ball_diameter_m, orifice_diameter_m,
        cone_angle_deg, closed_position_m, leakage_fraction, smoothing_factor, port_area_m2, restriction...)

분야 R의 포핏 밸브 (`poppet_geometry`). 누설 면적은 S_leak = ε S_max다.
"""
function domain_poppet_valve(R; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120, closed_position_m=0,
        leakage_fraction=1e-6, smoothing_factor=0.01, port_area_m2=0.01, restriction...)
    geometry = select_poppet_geometry(; poppet_geometry, seat, stem_diameter_m, ball_diameter_m,
        orifice_diameter_m, cone_angle_deg)
    largest_area_m2 = geometry_maximum_area(geometry)
    leakage_fraction = positive_valve_parameter(leakage_fraction, :leakage_fraction)
    flow = domain_valve_flow(R; port_area_m2, largest_area_m2, restriction...)
    return geometry_valve(geometry, flow; closed_position=closed_position_m,
        leakage_area_m2=leakage_fraction * largest_area_m2, smoothing_factor)
end

"""
    BallValveG(; valve_port_area_m2=π*0.025^2/4, bore_area_m2=π*0.02^2/4, leakage_fraction=1e-6,
        discharge_coefficient=0.64, laminar_pressure_ratio=0.999, smoothing_factor=0.01)

회전 볼 밸브 (G). 유량은 `LocalRestrictionG` (막힘 흐름 포함)다. 면적 매개변수화만 지원한다.
"""
BallValveG(; keywords...) = domain_ball_valve(LocalRestrictionG; keywords...)

"""
    BallValveMA(; valve_port_area_m2=π*0.025^2/4, bore_area_m2=π*0.02^2/4, leakage_fraction=1e-6,
        discharge_coefficient=0.64, laminar_pressure_ratio=0.999, smoothing_factor=0.01)

회전 볼 밸브 (MA). 유량은 `LocalRestrictionMA`다. 면적 매개변수화만 지원한다.
"""
BallValveMA(; keywords...) = domain_ball_valve(LocalRestrictionMA; keywords...)

"""
    GateValveG(; orifice_diameter_m=5e-3, closed_position_m=0, leakage_fraction=1e-6, port_area_m2=0.01,
        discharge_coefficient=0.64, laminar_pressure_ratio=0.999, smoothing_factor=0.01)

게이트 밸브 (G). 유량은 `LocalRestrictionG`다.
"""
GateValveG(; keywords...) = domain_gate_valve(LocalRestrictionG; keywords...)

"""
    GateValveTL(; orifice_diameter_m=5e-3, closed_position_m=0, leakage_fraction=1e-6, port_area_m2=0.01,
        discharge_coefficient=0.64, critical_reynolds=150, pressure_recovery=true, smoothing_factor=0.01)

게이트 밸브 (TL). 유량은 `LocalRestrictionTL`다.
"""
GateValveTL(; keywords...) = domain_gate_valve(LocalRestrictionTL; keywords...)

"""
    GateValveMA(; orifice_diameter_m=5e-3, closed_position_m=0, leakage_fraction=1e-6, port_area_m2=0.01,
        discharge_coefficient=0.64, laminar_pressure_ratio=0.999, smoothing_factor=0.01)

게이트 밸브 (MA). 유량은 `LocalRestrictionMA`다.
"""
GateValveMA(; keywords...) = domain_gate_valve(LocalRestrictionMA; keywords...)

"""
    PoppetValveG(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120, closed_position_m=0,
        leakage_fraction=1e-6, port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        smoothing_factor=0.01)

포핏 밸브 (G). 유량은 `LocalRestrictionG`다.
"""
PoppetValveG(; keywords...) = domain_poppet_valve(LocalRestrictionG; keywords...)

"""
    PoppetValveTL(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120, closed_position_m=0,
        leakage_fraction=1e-6, port_area_m2=0.01, discharge_coefficient=0.64, critical_reynolds=150,
        pressure_recovery=true, smoothing_factor=0.01)

포핏 밸브 (TL). 유량은 `LocalRestrictionTL`다.
"""
PoppetValveTL(; keywords...) = domain_poppet_valve(LocalRestrictionTL; keywords...)

"""
    PoppetValveMA(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120, closed_position_m=0,
        leakage_fraction=1e-6, port_area_m2=0.01, discharge_coefficient=0.64, laminar_pressure_ratio=0.999,
        smoothing_factor=0.01)

포핏 밸브 (MA). 유량은 `LocalRestrictionMA`다.
"""
PoppetValveMA(; keywords...) = domain_poppet_valve(LocalRestrictionMA; keywords...)
