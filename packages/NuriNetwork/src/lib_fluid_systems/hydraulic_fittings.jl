# 구형 유압 이음. 압력은 게이지 압력 [Pa], A에서 B로 흐르는 체적 유량 q [m³/s]가 양이다.
struct HydraulicFitting{Kind} <: Component
    area_m2::Float64
    forward_loss::Float64
    reverse_loss::Float64
    laminar_spec::Symbol
    laminar_pressure_ratio::Float64
    critical_reynolds::Float64
    fluid::HydraulicFluid
end

"""
    LocalResistanceH(; area_m2=1e-4, forward_loss=2, reverse_loss=2, laminar_spec=:pressure_ratio, ...)

국부 저항이다. 단면적 S [m²]와 정·역방향의 손실 계수로 체적 유량을 구한다.
q = S √(2/(ρ K)) Δp/(Δp² + p_cr²)^(1/4). 두 손실 계수는 tanh(3 Δp/p_cr)로 잇는다.
"""
const LocalResistanceH = HydraulicFitting{:local}

"""
    ElbowH(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90, ...)

매끈한 엘보의 K = 30 f_T C(θ), 꺾인 엘보의 K = f_T K_m(θ)다.
관 지름 [m]과 꺾임 각도 [deg]로 Crane 표를 조회한다. 꺾인 엘보는 `:miter`로 지정한다.
"""
const ElbowH = HydraulicFitting{:elbow}

"""
    SuddenAreaChangeH(; small_diameter_m=0.01, large_diameter_m=0.02, correction=1, ...)

급확대와 급축소다. 작은 쪽 A에서 큰 쪽 B로 흐르면 K = C (1 − S_A/S_B)²,
반대 방향이면 K = 0.5 C (1 − S_A/S_B)^0.75이다. 유속의 기준은 작은 단면이다.
"""
const SuddenAreaChangeH = HydraulicFitting{:sudden}

"""
    GradualAreaChangeH(; small_diameter_m=0.01, large_diameter_m=0.02, angle_deg=30, correction=1, ...)

원뿔형 점진 확대와 축소다. 원뿔각 θ [deg]가 45° 이하면 급확대 계수에 2.6 sin(θ/2),
급축소 계수에 1.6 sin(θ/2)를 곱한다. 45°를 넘으면 각각 1과 √sin(θ/2)를 곱한다.
"""
const GradualAreaChangeH = HydraulicFitting{:gradual}

function hydraulic_fitting(model, area, forward, reverse, spec, ratio, reynolds)
    area = positive_liquid_parameter(area, :area_m2)
    forward = positive_liquid_parameter(forward, :forward_loss)
    reverse = positive_liquid_parameter(reverse, :reverse_loss)
    spec, ratio, reynolds = orifice_laminar_parameters(spec, ratio, reynolds)
    return model(area, forward, reverse, spec, ratio, reynolds, DEFAULT_HYDRAULIC_FLUID)
end

function HydraulicFitting{:local}(; area_m2=1e-4, forward_loss=2, reverse_loss=2,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=150)
    return hydraulic_fitting(LocalResistanceH, area_m2, forward_loss, reverse_loss,
        laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

function HydraulicFitting{:elbow}(; elbow_type=:smooth, diameter_m=0.01, angle_deg=90,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=80)
    kind = liquid_choice(elbow_type, :elbow_type, (:smooth, :miter))
    diameter = positive_liquid_parameter(diameter_m, :diameter_m)
    angle = check_liquid_angle(angle_deg, :angle_deg, 90)
    loss = elbow_loss_coefficient(kind, diameter, angle)
    return hydraulic_fitting(ElbowH, π * diameter^2 / 4, loss, loss,
        laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

function hydraulic_area_change(model, small, large, correction, angle, spec, ratio, reynolds)
    small = positive_liquid_parameter(small, :small_diameter_m)
    large = positive_liquid_parameter(large, :large_diameter_m)
    correction = positive_liquid_parameter(correction, :correction)
    if small >= large
        throw(ArgumentError("small_diameter_m must be less than large_diameter_m"))
    end
    reduction = 1 - (small / large)^2
    expansion = correction * reduction^2
    contraction = 0.5 * correction * reduction^0.75
    if model === GradualAreaChangeH
        angle = check_liquid_angle(angle, :angle_deg, 180)
        sine = sind(angle / 2)
        if angle <= 45
            expansion *= 2.6 * sine
            contraction *= 1.6 * sine
        else
            contraction *= sqrt(sine)
        end
    end
    return hydraulic_fitting(model, π * small^2 / 4, expansion, contraction, spec, ratio, reynolds)
end

function HydraulicFitting{:sudden}(; small_diameter_m=0.01, large_diameter_m=0.02, correction=1,
        laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=110)
    return hydraulic_area_change(SuddenAreaChangeH, small_diameter_m, large_diameter_m, correction,
        180, laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

function HydraulicFitting{:gradual}(; small_diameter_m=0.01, large_diameter_m=0.02, angle_deg=30,
        correction=1, laminar_spec=:pressure_ratio, laminar_pressure_ratio=0.999, critical_reynolds=350)
    return hydraulic_area_change(GradualAreaChangeH, small_diameter_m, large_diameter_m, correction,
        angle_deg, laminar_spec, laminar_pressure_ratio, critical_reynolds)
end

port_domains(::HydraulicFitting) = (Hydraulic, Hydraulic)
with_domain_parameters(c::HydraulicFitting, ports) = replace_valve_fluid(c, ports[1])
is_linear(::HydraulicFitting) = false

@inline function hydraulic_fitting_flow(c::HydraulicFitting, pressure_a, pressure_b)
    density = c.fluid.density_kg_m3
    difference = pressure_a - pressure_b
    if c.laminar_spec === :pressure_ratio
        mean_absolute = (pressure_a + pressure_b) / 2 + HYDRAULIC_ATMOSPHERIC_PRESSURE_PA
        transition = mean_absolute * (1 - c.laminar_pressure_ratio)
    else
        diameter = sqrt(4 * c.area_m2 / π)
        mean_loss = (c.forward_loss + c.reverse_loss) / 2
        transition = fitting_critical_pressure(density, mean_loss, c.fluid.kinematic_viscosity_m2_s,
            c.critical_reynolds, diameter)
    end
    weight = (1 + tanh(3 * difference / transition)) / 2
    loss = c.reverse_loss + (c.forward_loss - c.reverse_loss) * weight
    return fitting_mass_flow(difference, density, c.area_m2, loss, transition) / density
end

@inline function evaluate!(residual, jacobian, c::HydraulicFitting, view, point, mode)
    pressure_a, pressure_b = seed_duals((across(point, view, 1), across(point, view, 2)))
    flow = hydraulic_fitting_flow(c, pressure_a, pressure_b)
    return stamp_liquid_flow_dual!(residual, jacobian, view, flow)
end

"""
    PipeBendH(; diameter_m=0.01, radius_m=0.04, angle_deg=90, roughness_m=15e-6, critical_reynolds=350)

비압축성 유압 굽은 관이다. 길이 r θ [m]인 관의 마찰 손실과 굽힘 손실을 직렬로 더한다.
굽힘 손실 계수 K = f_T C(r/d) C(θ)이며 곡률에 의한 차압은 국부 저항식을 역으로 풀어 구한다.
"""
struct PipeBendH <: Component
    tube::HydraulicResistiveTube
    bend_loss::Float64
    critical_reynolds::Float64
end

function PipeBendH(; diameter_m=0.01, radius_m=0.04, angle_deg=90, roughness_m=15e-6, critical_reynolds=350)
    diameter = positive_liquid_parameter(diameter_m, :diameter_m)
    radius = positive_liquid_parameter(radius_m, :radius_m)
    angle = check_liquid_angle(angle_deg, :angle_deg, 180)
    reynolds = positive_liquid_parameter(critical_reynolds, :critical_reynolds)
    tube = HydraulicResistiveTube(; diameter_m=diameter, roughness_m,
        length_m=radius * deg2rad(angle), added_length_m=0)
    curvature = fitting_table_lookup(CRANE_BEND_RADIUS_RATIOS, CRANE_BEND_LOSS_RATIOS, radius / diameter)
    loss = crane_friction_factor(diameter) * curvature * keller_angle_correction(angle)
    return PipeBendH(tube, loss, reynolds)
end

port_domains(::PipeBendH) = (Hydraulic, Hydraulic)
is_linear(::PipeBendH) = false

function with_domain_parameters(c::PipeBendH, ports)
    return PipeBendH(with_domain_parameters(c.tube, ports), c.bend_loss, c.critical_reynolds)
end

# X = K ρ q²/(2 S²)로 두면 굽힘 차압의 제곱은 X (X + √(X² + 4 p_cr²))/2이다.
# 부호 있는 q를 제곱근 밖에 두어 q = 0에서도 미분값이 유한하게 한다.
@inline function hydraulic_bend_pressure(c::PipeBendH, flow)
    tube = c.tube
    density = tube.fluid.density_kg_m3
    critical = fitting_critical_pressure(density, c.bend_loss, tube.fluid.kinematic_viscosity_m2_s,
        c.critical_reynolds, tube.hydraulic_diameter_m)
    factor = c.bend_loss * density / (2 * tube.area_m2^2)
    dynamic = factor * flow^2
    root = hypot(dynamic, 2 * critical)
    scale = sqrt(factor * (dynamic + root) / 2)
    friction, slope, _ = pipe_friction_loss(tube, density * flow, density, tube.effective_length_m)
    return friction + flow * scale, density * slope + scale * (1 + dynamic / root)
end

# 전역 압력 잔차가 작아도 저유량 구간의 상대 오차는 클 수 있다.
# 굽힘 손실만으로 구한 유량을 상한으로 삼고 국소 단조식을 이분법과 Newton 법으로 푼다.
@inline function hydraulic_bend_flow(c::PipeBendH, difference)
    target = abs(difference)
    if iszero(target)
        _, slope = hydraulic_bend_pressure(c, 0.0)
        return 0.0, inv(slope)
    end
    tube = c.tube
    lower = 0.0
    upper = tube.area_m2 * sqrt(2 * target / (tube.fluid.density_kg_m3 * c.bend_loss))
    flow = upper
    for i in 1:80
        pressure, slope = hydraulic_bend_pressure(c, flow)
        residual = pressure - target
        if abs(residual) <= 32 * eps(target)
            return copysign(flow, difference), inv(slope)
        end
        if residual > 0
            upper = flow
        else
            lower = flow
        end
        trial = flow - residual / slope
        if trial <= lower || trial >= upper
            trial = (lower + upper) / 2
        end
        flow = trial
    end
    throw(ErrorException("PipeBendH local pressure solve did not converge"))
end

@inline function evaluate!(residual, jacobian, c::PipeBendH, view, point, mode)
    flow, slope = hydraulic_bend_flow(c, across_difference(point, view))
    return evaluate_liquid_flow!(residual, jacobian, view, flow, slope, -slope)
end

register_network_component!("local_resistance_h", LocalResistanceH,
    (area=:area_m2, kp_d=:forward_loss, kp_r=:reverse_loss, lam_spec=:laminar_spec,
        B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds); symbol_keywords=(:laminar_spec,))
register_network_component!("elbow_h", ElbowH,
    (elbow_diam=:diameter_m, elbow_type=:elbow_type, elbow_angle=:angle_deg, lam_spec=:laminar_spec,
        B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds); symbol_keywords=(:elbow_type, :laminar_spec))
register_network_component!("sudden_area_change_h", SuddenAreaChangeH,
    (small_diam=:small_diameter_m, large_diam=:large_diameter_m, kp_c=:correction,
        lam_spec=:laminar_spec, B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds);
    symbol_keywords=(:laminar_spec,))
register_network_component!("gradual_area_change_h", GradualAreaChangeH,
    (small_diam=:small_diameter_m, large_diam=:large_diameter_m, kp_c=:correction, angle=:angle_deg,
        lam_spec=:laminar_spec, B_lam=:laminar_pressure_ratio, Re_cr=:critical_reynolds);
    symbol_keywords=(:laminar_spec,))
register_network_component!("pipe_bend_h", PipeBendH,
    (pipe_diam=:diameter_m, bend_rad=:radius_m, bend_angle=:angle_deg,
        roughness=:roughness_m, Re_cr=:critical_reynolds))
