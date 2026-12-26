# 유량 제어 밸브 (Ball, Gate, Needle, Poppet)의 열림 면적 식을 정의한다.
# 모든 기하는 이동 거리 h_max와 면적 S_open(h) (0 ≤ h ≤ h_max)을 준다. h = h_max에서 S_open은 최대 면적이다.

"""
    ValveGeometry

유량 제어 밸브 기하의 상위 타입이다. 하위 타입은 `geometry_travel`과 `geometry_area`를 정의한다.
"""
abstract type ValveGeometry end

"""
    GateGeometry(diameter_m)

지름 d₀ 구멍을 막는 게이트. h는 게이트가 구멍에서 비켜난 거리다.

    S_open = π d₀²/4 − (d₀²/2 acos(h/d₀) − h/2 √(d₀² − h²)),  h_max = d₀
"""
struct GateGeometry <: ValveGeometry
    diameter_m::Float64
end

"""
    HydraulicGateGeometry(diameter_m)

유압 게이트 (Gate Valve (H)). 면적은 지름 d₀가 같은 두 원 (구멍과 게이트 구멍)의 겹친 면적이고 중심 거리는 |d₀ − h|다.
h = d₀에서 최대 (π d₀²/4)이고 더 열면 다시 줄어 h = 2d₀에서 0이다 (PC Simscape 비교, 작업 175).

    S_open = d₀²/2 acos(l/d₀) − l/2 √(d₀² − l²),  l = |d₀ − h|,  h_max = 2d₀
"""
struct HydraulicGateGeometry <: ValveGeometry
    diameter_m::Float64
end

"""
    NeedleGeometry(diameter_m, cone_angle_rad)

원뿔각 θ의 니들이 지름 d₀ 시트에서 h만큼 물러난 밸브.

    S_open = π h sin(θ/2) (d₀ − h/2 sin θ),  h_max = d₀ (1 − √(1 − cos(θ/2)))/sin θ
"""
struct NeedleGeometry <: ValveGeometry
    diameter_m::Float64
    cone_angle_rad::Float64
end

"""
    StemPoppetGeometry(stem_diameter_m, cone_angle_rad)

지름 d_s 원통 줄기 포핏과 원뿔각 θ 시트.

    S_open = π h sin(θ/2) (d_s + h/2 sin θ),  h_max = d_s (√(1 + cos(θ/2)) − 1)/sin θ
"""
struct StemPoppetGeometry <: ValveGeometry
    stem_diameter_m::Float64
    cone_angle_rad::Float64
end

"""
    SharpBallPoppetGeometry(ball_radius_m, orifice_radius_m)

반지름 r_B 공과 날카로운 모서리 시트 (구멍 반지름 r_O).

    G = √(r_B² − r_O²),  S_open = π r_O √((G + h)² + r_O²) (1 − r_B²/((G + h)² + r_O²))
    h_max = √((2 r_B² − r_O² + r_O √(r_O² + 4 r_B²))/2) − G
"""
struct SharpBallPoppetGeometry <: ValveGeometry
    ball_radius_m::Float64
    orifice_radius_m::Float64
end

"""
    ConicalBallPoppetGeometry(ball_radius_m, orifice_radius_m, cone_angle_rad)

반지름 r_B 공과 원뿔각 θ 시트 (구멍 반지름 r_O).

    S_open = π r_B sin θ h + π/2 sin θ sin(θ/2) h²,  h_max = (√(r_B² + r_O²/cos(θ/2)) − r_B)/sin(θ/2)
"""
struct ConicalBallPoppetGeometry <: ValveGeometry
    ball_radius_m::Float64
    orifice_radius_m::Float64
    cone_angle_rad::Float64
end

"""
    RotaryBallGeometry(port_radius_m, bore_radius_m)

회전 볼 밸브. h = φ [rad]는 볼 회전각이다 (0 닫힘, π/2 완전 열림).

    l = (R_port + R_bore)(1 − 2φ/π)
    λ_b = (R_bore² − R_port² + l²)/(2 R_bore l),  λ_p = (R_port² − R_bore² + l²)/(2 R_port l)
    S_open = sin φ R_bore² (acos λ_b − λ_b √(1 − λ_b²)) + R_port² (acos λ_p − λ_p √(1 − λ_p²))

λ는 [−1, 1]로 자른다. l(φ)는 PC Simscape 비교로 찾았다 (작업 175, 예전 가정 cos φ는 0.46 달랐다).
회전각은 매끈하게 하지 않고 [0, π/2]로 바로 자른다 (`geometric_opening_area`).
"""
struct RotaryBallGeometry <: ValveGeometry
    port_radius_m::Float64
    bore_radius_m::Float64
end

"""
    geometry_travel(geometry)

닫힘에서 완전 열림까지 이동 거리 h_max [m] (회전 볼은 [rad])다.
"""
geometry_travel(geometry::GateGeometry) = geometry.diameter_m

function geometry_travel(geometry::NeedleGeometry)
    cone_angle = geometry.cone_angle_rad
    return geometry.diameter_m * (1 - sqrt(1 - cos(cone_angle / 2))) / sin(cone_angle)
end

function geometry_travel(geometry::StemPoppetGeometry)
    cone_angle = geometry.cone_angle_rad
    return geometry.stem_diameter_m * (sqrt(1 + cos(cone_angle / 2)) - 1) / sin(cone_angle)
end

function geometry_travel(geometry::SharpBallPoppetGeometry)
    r_ball = geometry.ball_radius_m
    r_orifice = geometry.orifice_radius_m
    offset = sqrt(r_ball^2 - r_orifice^2)
    return sqrt((2 * r_ball^2 - r_orifice^2 + r_orifice * sqrt(r_orifice^2 + 4 * r_ball^2)) / 2) - offset
end

function geometry_travel(geometry::ConicalBallPoppetGeometry)
    r_ball = geometry.ball_radius_m
    half_angle = geometry.cone_angle_rad / 2
    return (sqrt(r_ball^2 + geometry.orifice_radius_m^2 / cos(half_angle)) - r_ball) / sin(half_angle)
end

geometry_travel(::RotaryBallGeometry) = π / 2

"""
    geometry_area(geometry, opening)

열림 h (0 ≤ h ≤ h_max)에서 열린 면적 S_open [m²]이다. 누설 면적은 넣지 않는다.
"""
function geometry_area(geometry::GateGeometry, opening_m)
    diameter_m = geometry.diameter_m
    # 게이트가 가린 활꼴 면적이다.
    shielded_m2 = diameter_m^2 / 2 * acos(opening_m / diameter_m) -
        opening_m / 2 * sqrt(max(diameter_m^2 - opening_m^2, 0.0))
    return max(π * diameter_m^2 / 4 - shielded_m2, 0.0)
end

geometry_travel(geometry::HydraulicGateGeometry) = 2 * geometry.diameter_m
geometry_maximum_area(geometry::HydraulicGateGeometry) = π * geometry.diameter_m^2 / 4

function geometry_area(geometry::HydraulicGateGeometry, opening_m)
    diameter_m = geometry.diameter_m
    distance_m = abs(diameter_m - opening_m)
    if distance_m >= diameter_m
        return zero(opening_m)
    end
    return diameter_m^2 / 2 * acos(distance_m / diameter_m) - distance_m / 2 * sqrt(diameter_m^2 - distance_m^2)
end

function geometry_area(geometry::NeedleGeometry, opening_m)
    cone_angle = geometry.cone_angle_rad
    return π * opening_m * sin(cone_angle / 2) * (geometry.diameter_m - opening_m / 2 * sin(cone_angle))
end

function geometry_area(geometry::StemPoppetGeometry, opening_m)
    cone_angle = geometry.cone_angle_rad
    return π * opening_m * sin(cone_angle / 2) * (geometry.stem_diameter_m + opening_m / 2 * sin(cone_angle))
end

function geometry_area(geometry::SharpBallPoppetGeometry, opening_m)
    r_ball = geometry.ball_radius_m
    r_orifice = geometry.orifice_radius_m
    offset = sqrt(r_ball^2 - r_orifice^2)
    # 공 중심에서 시트 모서리까지 거리의 제곱이다.
    squared_m2 = (offset + opening_m)^2 + r_orifice^2
    return π * r_orifice * sqrt(squared_m2) * (1 - r_ball^2 / squared_m2)
end

function geometry_area(geometry::ConicalBallPoppetGeometry, opening_m)
    cone_angle = geometry.cone_angle_rad
    linear_term = π * geometry.ball_radius_m * sin(cone_angle) * opening_m
    quadratic_term = π / 2 * sin(cone_angle) * sin(cone_angle / 2) * opening_m^2
    return linear_term + quadratic_term
end

function geometry_area(geometry::RotaryBallGeometry, angle_rad)
    r_port = geometry.port_radius_m
    r_bore = geometry.bore_radius_m
    distance_m = (r_port + r_bore) * (1 - 2 * angle_rad / π)
    if distance_m <= abs(r_port - r_bore)
        # 작은 원이 큰 원 안에 들어간다. 식의 극한값 (λ_b = −1, λ_p = 1)을 쓴다.
        return sin(angle_rad) * π * r_bore^2
    end
    bore_ratio = clamp((r_bore^2 - r_port^2 + distance_m^2) / (2 * r_bore * distance_m), -1.0, 1.0)
    port_ratio = clamp((r_port^2 - r_bore^2 + distance_m^2) / (2 * r_port * distance_m), -1.0, 1.0)
    bore_segment = acos(bore_ratio) - bore_ratio * sqrt(1 - bore_ratio^2)
    port_segment = acos(port_ratio) - port_ratio * sqrt(1 - port_ratio^2)
    return sin(angle_rad) * r_bore^2 * bore_segment + r_port^2 * port_segment
end

"""
    geometry_maximum_area(geometry)

완전 열림 면적 S_open(h_max) [m²]이다.
"""
geometry_maximum_area(geometry::ValveGeometry) = geometry_area(geometry, geometry_travel(geometry))

"""
    geometric_opening_area(geometry, opening, leakage_area_m2, smoothing_factor, smooth_area=false)

열림 h를 [0, h_max]로 (매끈하게) 자른 h_s로 면적을 반환한다: S = S_open(h_s) + S_leak.
h_s = h_max λ_s(h/h_max), λ_s는 `smoothed_opening_fraction`이다.
`smooth_area`이면 열림은 바로 자르고 면적의 비를 매끈하게 한다: S = S_max λ_s(S_open(h)/S_max) + S_leak
(Simscape의 기체·습공기 게이트와 포핏).
"""
function geometric_opening_area(geometry::RotaryBallGeometry, opening, leakage_area_m2, smoothing_factor,
        smooth_area=false)
    return geometry_area(geometry, clamp(opening, zero(opening), geometry_travel(geometry))) + leakage_area_m2
end

function geometric_opening_area(geometry::ValveGeometry, opening, leakage_area_m2, smoothing_factor, smooth_area=false)
    travel = geometry_travel(geometry)
    if smooth_area
        maximum_m2 = geometry_maximum_area(geometry)
        open_m2 = geometry_area(geometry, clamp(opening, zero(opening), travel))
        return maximum_m2 * smoothed_opening_fraction(open_m2 / maximum_m2, smoothing_factor) + leakage_area_m2
    end
    smoothed = travel * smoothed_opening_fraction(opening / travel, smoothing_factor)
    return geometry_area(geometry, smoothed) + leakage_area_m2
end

"""
    cone_angle_parameter(angle_deg)

원뿔각 [deg]를 검사해 [rad]로 반환한다 (0 < θ < 180).
"""
function cone_angle_parameter(angle_deg)
    angle_deg = valve_parameter(angle_deg, :cone_angle_deg)
    if angle_deg <= 0 || angle_deg >= 180
        throw(ArgumentError("cone_angle_deg must be in (0, 180)"))
    end
    return deg2rad(angle_deg)
end

"""
    select_poppet_geometry(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120)

포핏 밸브 기하를 고른다. `:cylindrical_stem`은 `StemPoppetGeometry`, `:round_ball`은 시트에 따라
`SharpBallPoppetGeometry` (`:sharp_edged`) 또는 `ConicalBallPoppetGeometry` (`:conical`)다.
검사: 지름 > 0, 공 지름 > 구멍 지름, 0 < θ < 180°.
"""
function select_poppet_geometry(; poppet_geometry=:cylindrical_stem, seat=:sharp_edged, stem_diameter_m=0.01,
        ball_diameter_m=0.01, orifice_diameter_m=7e-3, cone_angle_deg=120)
    poppet_geometry = liquid_choice(poppet_geometry, :poppet_geometry, (:cylindrical_stem, :round_ball))
    seat = liquid_choice(seat, :seat, (:sharp_edged, :conical))
    cone_angle_rad = cone_angle_parameter(cone_angle_deg)
    if poppet_geometry === :cylindrical_stem
        return StemPoppetGeometry(positive_valve_parameter(stem_diameter_m, :stem_diameter_m), cone_angle_rad)
    end
    return ball_poppet_geometry(seat, ball_diameter_m, orifice_diameter_m, cone_angle_rad)
end

"""
    ball_poppet_geometry(seat, ball_diameter_m, orifice_diameter_m, cone_angle_rad)

공 포핏 기하를 만든다. 검사: 지름 > 0, 공 지름 > 구멍 지름.
"""
function ball_poppet_geometry(seat, ball_diameter_m, orifice_diameter_m, cone_angle_rad)
    ball_diameter_m = positive_valve_parameter(ball_diameter_m, :ball_diameter_m)
    orifice_diameter_m = positive_valve_parameter(orifice_diameter_m, :orifice_diameter_m)
    if ball_diameter_m <= orifice_diameter_m
        throw(ArgumentError("ball_diameter_m must be greater than orifice_diameter_m"))
    end
    if seat === :sharp_edged
        return SharpBallPoppetGeometry(ball_diameter_m / 2, orifice_diameter_m / 2)
    end
    return ConicalBallPoppetGeometry(ball_diameter_m / 2, orifice_diameter_m / 2, cone_angle_rad)
end

"""
    rotary_ball_geometry(port_area_m2, bore_area_m2)

회전 볼 기하를 포트 면적과 볼 구멍 면적으로 만든다. 검사: 0 < 구멍 면적 < 포트 면적.
"""
function rotary_ball_geometry(port_area_m2, bore_area_m2)
    port_area_m2 = positive_valve_parameter(port_area_m2, :valve_port_area_m2)
    bore_area_m2 = positive_valve_parameter(bore_area_m2, :bore_area_m2)
    if bore_area_m2 >= port_area_m2
        throw(ArgumentError("bore_area_m2 must be less than valve_port_area_m2"))
    end
    return RotaryBallGeometry(sqrt(port_area_m2 / π), sqrt(bore_area_m2 / π))
end
