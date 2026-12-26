# Driveline 타이어: Magic Formula 노면 상호작용, Magic Formula 타이어, 단순 (미끄럼 없는) 타이어.
#
# 구성은 `.ssc`와 같다 (작업 206):
#   축 A (회전) — 굴림 반지름 (V_P = R Ω) — [선택 유연부: 스프링 + 감쇠기] — 트레드 T — Magic Formula — 허브 H
# 트레드 속도 V_T, 허브 속도 V_H로 미끄럼 S를 정하고 견인력 F_x [N]가 허브를 앞으로 민다:
# q_T = F_x, q_H = −F_x (+ 선택 구름 저항). 일률 F_x (V_T − V_H)는 미끄럼으로 사라진다.

"""
    smooth_saturation(x, lower, upper, width)

`.ssc`의 smoothSat: x를 [lower, upper]로 자르되 경계 양쪽 폭 width 안은 2차식으로 잇는다.
값과 기울기 d/dx를 반환한다.
"""
@inline function smooth_saturation(x, lower, upper, width)
    half = width / 2
    if x <= lower - half
        return lower, 0.0
    elseif x < lower + half
        value = (x * (width - 2 * lower) + x^2) / (2 * width) + (width + 2 * lower)^2 / (8 * width)
        return value, (width - 2 * lower + 2 * x) / (2 * width)
    elseif x <= upper - half
        return x, 1.0
    elseif x < upper + half
        value = (x * (width + 2 * upper) - x^2) / (2 * width) - (width - 2 * upper)^2 / (8 * width)
        return value, (width + 2 * upper - 2 * x) / (2 * width)
    end
    return upper, 0.0
end

"""
    magic_curve(stiffness, shape, peak, curvature, slip)

D sin(C atan(B κ − E (B κ − atan(B κ))))와 κ 기울기를 반환한다 (B 강성, C 형상, D 최댓값, E 곡률).
"""
@inline function magic_curve(stiffness, shape, peak, curvature, slip)
    scaled = stiffness * slip
    # φ = B κ − E (B κ − atan(B κ)), dφ/dκ = B − E (B − B / (1 + (B κ)²)).
    phase = scaled - curvature * (scaled - atan(scaled))
    phase_slope = stiffness - curvature * (stiffness - stiffness / (1 + scaled^2))
    angle = shape * atan(phase)
    value = peak * sin(angle)
    slope = peak * cos(angle) * shape / (1 + phase^2) * phase_slope
    return value, slope
end

"""
    MagicFormulaCoefficients(; stiffness_factor=10, shape_factor=1.9, peak_factor=1, curvature_factor=0.97)

일정한 Magic Formula 계수 (B, C, D, E)다 (`.ssc`의 constant 매개변수화). F_x = F_z D sin(C atan(B S − E (B S − atan(B S))))다.
"""
struct MagicFormulaCoefficients
    stiffness_factor::Float64
    shape_factor::Float64
    peak_factor::Float64
    curvature_factor::Float64

    function MagicFormulaCoefficients(; stiffness_factor=10, shape_factor=1.9, peak_factor=1, curvature_factor=0.97)
        stiffness_factor = finite_mechanical_parameter(stiffness_factor, :stiffness_factor)
        shape_factor = finite_mechanical_parameter(shape_factor, :shape_factor)
        peak_factor = finite_mechanical_parameter(peak_factor, :peak_factor)
        curvature_factor = finite_mechanical_parameter(curvature_factor, :curvature_factor)
        return new(stiffness_factor, shape_factor, peak_factor, curvature_factor)
    end
end

"""
    magic_formula(coefficients, slip)

정규화 견인력 f(S) = F_x / F_z와 기울기 df/dS를 반환한다 (일정 계수).
"""
@inline function magic_formula(coefficients::MagicFormulaCoefficients, slip)
    return magic_curve(coefficients.stiffness_factor, coefficients.shape_factor, coefficients.peak_factor,
        coefficients.curvature_factor, slip)
end

"""
    MagicFormulaPeak(; normal_force_N=3000, peak_force_N=3500, peak_slip_percent=10)

`.ssc`의 기본 매개변수화 (peak)다. 기준 타이어 (F_z0 3139.2 N, F_x0 3381.3 N, κ₀ 10.93 %)의 경험식
계수 a₁…a₈을 정격 하중 F_z1, 최대 견인력 F_x1, 그때 미끄럼 κ₁ [%]로 비례시킨다.
"""
struct MagicFormulaPeak
    load_scale::Float64
    force_scale::Float64
    slip_scale::Float64

    function MagicFormulaPeak(; normal_force_N=3000, peak_force_N=3500, peak_slip_percent=10)
        normal_force_N = checked_positive_parameter(normal_force_N, :normal_force_N)
        peak_force_N = checked_positive_parameter(peak_force_N, :peak_force_N)
        peak_slip_percent = checked_positive_parameter(peak_slip_percent, :peak_slip_percent)
        return new(normal_force_N / 3139.2, peak_force_N / 3381.3, peak_slip_percent / 10.93)
    end
end

"""
    MagicFormulaPacejka(; nominal_load_N=4000, p_Cx1=1.685, p_Dx1=1.21, p_Dx2=-0.037, p_Ex1=0.344, p_Ex2=0.095,
                        p_Ex3=-0.02, p_Ex4=0, p_Kx1=21.51, p_Kx2=-0.163, p_Kx3=0.245, p_Hx1=-0.002, p_Hx2=0.002,
                        p_Vx1=0, p_Vx2=0)

`.ssc`의 하중 의존 (Pacejka 2002) 매개변수화다. 배율 λ는 모두 1이다. dF_z = (F_z − F_z0)/F_z0로

    S_Hx = p_Hx1 + p_Hx2 dF_z,  κ_x = S + S_Hx,  C = p_Cx1,  D = (p_Dx1 + p_Dx2 dF_z) F_z
    E = (p_Ex1 + p_Ex2 dF_z + p_Ex3 dF_z²)(1 − sign(κ_x) p_Ex4),  K = F_z (p_Kx1 + p_Kx2 dF_z) exp(p_Kx3 dF_z)
    B = K / max(C D, 1e-8),  S_Vx = F_z (p_Vx1 + p_Vx2 dF_z),  F_x = D sin(C atan(B κ_x − E (B κ_x − atan(B κ_x)))) + S_Vx
"""
struct MagicFormulaPacejka
    nominal_load_N::Float64
    p_Cx1::Float64
    p_Dx1::Float64
    p_Dx2::Float64
    p_Ex1::Float64
    p_Ex2::Float64
    p_Ex3::Float64
    p_Ex4::Float64
    p_Kx1::Float64
    p_Kx2::Float64
    p_Kx3::Float64
    p_Hx1::Float64
    p_Hx2::Float64
    p_Vx1::Float64
    p_Vx2::Float64

    function MagicFormulaPacejka(; nominal_load_N=4000, p_Cx1=1.685, p_Dx1=1.21, p_Dx2=-0.037, p_Ex1=0.344,
                                 p_Ex2=0.095, p_Ex3=-0.02, p_Ex4=0, p_Kx1=21.51, p_Kx2=-0.163, p_Kx3=0.245,
                                 p_Hx1=-0.002, p_Hx2=0.002, p_Vx1=0, p_Vx2=0)
        nominal_load_N = checked_positive_parameter(nominal_load_N, :nominal_load_N)
        p_Cx1 = finite_mechanical_parameter(p_Cx1, :p_Cx1)
        p_Dx1 = finite_mechanical_parameter(p_Dx1, :p_Dx1)
        p_Dx2 = finite_mechanical_parameter(p_Dx2, :p_Dx2)
        p_Ex1 = finite_mechanical_parameter(p_Ex1, :p_Ex1)
        p_Ex2 = finite_mechanical_parameter(p_Ex2, :p_Ex2)
        p_Ex3 = finite_mechanical_parameter(p_Ex3, :p_Ex3)
        p_Ex4 = finite_mechanical_parameter(p_Ex4, :p_Ex4)
        p_Kx1 = finite_mechanical_parameter(p_Kx1, :p_Kx1)
        p_Kx2 = finite_mechanical_parameter(p_Kx2, :p_Kx2)
        p_Kx3 = finite_mechanical_parameter(p_Kx3, :p_Kx3)
        p_Hx1 = finite_mechanical_parameter(p_Hx1, :p_Hx1)
        p_Hx2 = finite_mechanical_parameter(p_Hx2, :p_Hx2)
        p_Vx1 = finite_mechanical_parameter(p_Vx1, :p_Vx1)
        p_Vx2 = finite_mechanical_parameter(p_Vx2, :p_Vx2)
        return new(nominal_load_N, p_Cx1, p_Dx1, p_Dx2, p_Ex1, p_Ex2, p_Ex3, p_Ex4,
            p_Kx1, p_Kx2, p_Kx3, p_Hx1, p_Hx2, p_Vx1, p_Vx2)
    end
end

"""
    MagicFormulaSignal()

Magic Formula 계수 (B, C, D, E)를 신호로 받는다 (`.ssc`의 physical signal 매개변수화). 트레드의 입력 u₂…u₅가 계수다.
"""
struct MagicFormulaSignal end

"""
    magic_formula_force(parameters, normal_force_N, slip)

견인력 F_x [N]와 ∂F_x/∂S를 반환한다. F_z = max(N, 0)이다.
"""
@inline function magic_formula_force(coefficients::MagicFormulaCoefficients, normal_force_N, slip)
    load_N = max(normal_force_N, 0.0)
    value, slope = magic_formula(coefficients, slip)
    return load_N * value, load_N * slope
end

@inline function magic_formula_force(peak::MagicFormulaPeak, normal_force_N, slip)
    load_N = max(normal_force_N, 0.0) / peak.load_scale
    # 경험식 계수 (κ는 % 단위).
    peak_factor = -21.3 * load_N / 1e6 + 1144 / 1000
    shape = 1.65
    stiffness = (49.6 * load_N / 1e6 + 226 / 1000) / (shape * peak_factor * exp(0.069 * load_N / 1000))
    curvature = -0.006 * (load_N / 1000)^2 + 0.056 * load_N / 1000 + 0.486
    slip_percent_per_slip = 100 / peak.slip_scale
    value, slope = magic_curve(stiffness, shape, peak_factor, curvature, slip_percent_per_slip * slip)
    force_factor = peak.force_scale * load_N
    return force_factor * value, force_factor * slope * slip_percent_per_slip
end

@inline function magic_formula_force(pacejka::MagicFormulaPacejka, normal_force_N, slip)
    load_N = max(normal_force_N, 0.0)
    load_change = (load_N - pacejka.nominal_load_N) / pacejka.nominal_load_N
    shifted = slip + pacejka.p_Hx1 + pacejka.p_Hx2 * load_change
    shape = pacejka.p_Cx1
    peak_N = (pacejka.p_Dx1 + pacejka.p_Dx2 * load_change) * load_N
    curvature = (pacejka.p_Ex1 + pacejka.p_Ex2 * load_change + pacejka.p_Ex3 * load_change^2) *
        (1 - sign(shifted) * pacejka.p_Ex4)
    slip_stiffness = load_N * (pacejka.p_Kx1 + pacejka.p_Kx2 * load_change) * exp(pacejka.p_Kx3 * load_change)
    stiffness = slip_stiffness / max(shape * peak_N, 1e-8)
    value, slope = magic_curve(stiffness, shape, peak_N, curvature, shifted)
    vertical_shift_N = load_N * (pacejka.p_Vx1 + pacejka.p_Vx2 * load_change)
    return value + vertical_shift_N, slope
end

"""
    tire_slip(tread_m_s, hub_m_s; low_speed_m_s=1, transition_m_s=0.1, slip_min=-1.5, slip_max=1.5)

`.ssc`의 미끄럼 S와 편미분 (∂S/∂V_T, ∂S/∂V_H)을 반환한다.

    |V_x| = smoothSat(|V_H|, V_low, 1e8, w),  S = smoothSat((V_T − V_H) / |V_x|, S_min, S_max, w)
"""
@inline function tire_slip(tread_m_s, hub_m_s; low_speed_m_s=1.0, transition_m_s=0.1, slip_min=-1.5,
                           slip_max=1.5)
    speed_m_s, speed_slope = smooth_saturation(abs(hub_m_s), low_speed_m_s, 1e8, transition_m_s)
    speed_by_hub = speed_slope * sign(hub_m_s)
    raw = (tread_m_s - hub_m_s) / speed_m_s
    raw_by_tread = 1 / speed_m_s
    raw_by_hub = -1 / speed_m_s - raw / speed_m_s * speed_by_hub
    slip, slip_slope = smooth_saturation(raw, slip_min, slip_max, transition_m_s)
    return slip, slip_slope * raw_by_tread, slip_slope * raw_by_hub
end

"""
    MagicFormulaTread(; coefficients=MagicFormulaPeak(), low_speed_m_s=1, transition_m_s=0.1, slip_min=-1.5,
                      slip_max=1.5, rolling_resistance=0, resistance_velocity_m_s=1e-3, resistance_exponent=1)

트레드 T와 허브 H (둘 다 병진) 사이의 Magic Formula 힘이다. 입력 u₁ = 수직 하중 N [N], 출력 y₁ = 미끄럼 S다.
q_T = F_x, q_H = −F_x + f_R이다. 구름 저항 계수 c_R > 0이면 f_R = c_R max(N, 0) tanh(4 V_H / v_th)
(`.ssc`의 constant 구름 저항, N < 1e-4이면 0)다. `resistance_exponent` e가 1이 아니면 N 대신 N^e를 쓴다.
"""
struct MagicFormulaTread{P} <: Component
    coefficients::P
    low_speed_m_s::Float64
    transition_m_s::Float64
    slip_min::Float64
    slip_max::Float64
    rolling_resistance::Float64
    resistance_velocity_m_s::Float64
    resistance_exponent::Float64

    function MagicFormulaTread(; coefficients=MagicFormulaPeak(), low_speed_m_s=1, transition_m_s=0.1,
                               slip_min=-1.5, slip_max=1.5, rolling_resistance=0, resistance_velocity_m_s=1e-3,
                               resistance_exponent=1)
        low_speed_m_s = checked_positive_parameter(low_speed_m_s, :low_speed_m_s)
        transition_m_s = checked_positive_parameter(transition_m_s, :transition_m_s)
        slip_min = finite_mechanical_parameter(slip_min, :slip_min)
        slip_max = finite_mechanical_parameter(slip_max, :slip_max)
        if slip_min >= slip_max
            throw(ArgumentError("slip_min must be less than slip_max"))
        end
        rolling_resistance = checked_nonnegative_parameter(rolling_resistance, :rolling_resistance)
        resistance_velocity_m_s = checked_positive_parameter(resistance_velocity_m_s, :resistance_velocity_m_s)
        return new{typeof(coefficients)}(coefficients, low_speed_m_s, transition_m_s, slip_min, slip_max,
            rolling_resistance, resistance_velocity_m_s,
            finite_mechanical_parameter(resistance_exponent, :resistance_exponent))
    end
end

port_domains(::MagicFormulaTread) = (MechanicalTranslational, MechanicalTranslational)
component_inputs(::MagicFormulaTread) = 1
component_inputs(::MagicFormulaTread{MagicFormulaSignal}) = 5
component_outputs(::MagicFormulaTread) = 1
is_linear(::MagicFormulaTread) = false

@inline function tread_force(tread::MagicFormulaTread, view, point, normal_force_N, slip)
    return magic_formula_force(tread.coefficients, normal_force_N, slip)
end

@inline function tread_force(::MagicFormulaTread{MagicFormulaSignal}, view, point, normal_force_N, slip)
    load_N = max(normal_force_N, 0.0)
    value, slope = magic_curve(input(point, view, 2), input(point, view, 3), input(point, view, 4), input(point, view, 5), slip)
    return load_N * value, load_N * slope
end

@inline function tread_slip(tread::MagicFormulaTread, view, point)
    return tire_slip(across(point, view, 1), across(point, view, 2); low_speed_m_s=tread.low_speed_m_s,
        transition_m_s=tread.transition_m_s, slip_min=tread.slip_min, slip_max=tread.slip_max)
end

@inline function evaluate!(residual, jacobian, tread::MagicFormulaTread, view, point, mode)
    normal_force_N = input(point, view, 1)
    slip, slip_by_tread, slip_by_hub = tread_slip(tread, view, point)
    traction_N, traction_slope = tread_force(tread, view, point, normal_force_N, slip)
    tread_node = port_node(view, 1)
    hub_node = port_node(view, 2)
    add_flow!(residual, view, 1, traction_N)
    add_flow!(residual, view, 2, -traction_N)
    add_jacobian!(jacobian, tread_node, tread_node, traction_slope * slip_by_tread)
    add_jacobian!(jacobian, tread_node, hub_node, traction_slope * slip_by_hub)
    add_jacobian!(jacobian, hub_node, tread_node, -traction_slope * slip_by_tread)
    add_jacobian!(jacobian, hub_node, hub_node, -traction_slope * slip_by_hub)
    if tread.rolling_resistance > 0 && normal_force_N >= 1e-4
        scale_N = tread.rolling_resistance * normal_force_N^tread.resistance_exponent
        argument = 4 * across(point, view, 2) / tread.resistance_velocity_m_s
        add_flow!(residual, view, 2, scale_N * tanh(argument))
        add_jacobian!(jacobian, hub_node, hub_node, scale_N * (1 - tanh(argument)^2) * 4 / tread.resistance_velocity_m_s)
    end
    return nothing
end

@inline function component_outputs!(y, tread::MagicFormulaTread, view, point, mode)
    y[view.outputs[1]] = tread_slip(tread, view, point)[1]
    return nothing
end

"""
    WheelAxle(; radius_m=0.3)

굴림 반지름 R의 바퀴와 축이다. 포트 (A 회전, P 병진)이고 V_P = R Ω_A를 구속한다 (`.ssc`의 t + R f = 0).
내부 미지수 F [N]로 q_A = R F, q_P = −F다 (일률 손실 없음).
"""
struct WheelAxle <: Component
    radius_m::Float64

    WheelAxle(; radius_m=0.3) = new(checked_positive_parameter(radius_m, :radius_m))
end

port_domains(::WheelAxle) = (MechanicalRotational, MechanicalTranslational)
component_internals(::WheelAxle) = 1

@inline function evaluate!(residual, jacobian, wheel::WheelAxle, view, point, mode)
    radius_m = wheel.radius_m
    traction_N = internal(point, view, 1)
    axle_node = port_node(view, 1)
    hub_node = port_node(view, 2)
    row = view.internals[1]
    add_flow!(residual, view, 1, radius_m * traction_N)
    add_flow!(residual, view, 2, -traction_N)
    add_jacobian!(jacobian, axle_node, row, radius_m)
    add_jacobian!(jacobian, hub_node, row, -1.0)
    # 구속식 V_P − R Ω_A = 0.
    add_equation!(residual, view, 1, across(point, view, 2) - radius_m * across(point, view, 1))
    add_jacobian!(jacobian, row, hub_node, 1.0)
    add_jacobian!(jacobian, row, axle_node, -radius_m)
    return nothing
end

# 타이어 합성의 공통 부분: 굴림 반지름, 선택 유연부, 트레드 힘, 선택 관성.
"""
    LoadedWheelAxle(; free_radius_m=0.3, growth=0, nominal_velocity_m_s=16.67, nominal_load_N=4000,
                    vertical_stiffness_N_m=2e5, radius_stiffness_factor=8.4, radius_peak_factor=0.27,
                    radius_load_factor=0.07, radius_factor=1)

굴림 반지름이 하중과 회전 속도에 따라 달라지는 바퀴와 축이다 (Simscape의 Magic Formula 굴림 반지름).
포트 (A 회전, P 병진), 입력 u₁ = 수직 하중 N [N]이고 V_P = R Ω_A다. f = N / F_z0로

    R = R₀ (q₀ + q₁ (Ω R₀ / V₀)²) − (F_z0 / c_z) (D atan(B f) + F f)

이다. R₀ = `free_radius_m`, q₀ = `radius_factor`, q₁ = `growth`, V₀ = `nominal_velocity_m_s`,
c_z = `vertical_stiffness_N_m`, B, D, F = `radius_stiffness_factor`, `radius_peak_factor`, `radius_load_factor`다.
"""
struct LoadedWheelAxle <: Component
    free_radius_m::Float64
    growth::Float64
    nominal_velocity_m_s::Float64
    nominal_load_N::Float64
    vertical_stiffness_N_m::Float64
    radius_stiffness_factor::Float64
    radius_peak_factor::Float64
    radius_load_factor::Float64
    radius_factor::Float64

    function LoadedWheelAxle(; free_radius_m=0.3, growth=0, nominal_velocity_m_s=16.67, nominal_load_N=4000,
                             vertical_stiffness_N_m=2e5, radius_stiffness_factor=8.4, radius_peak_factor=0.27,
                             radius_load_factor=0.07, radius_factor=1)
        return new(checked_positive_parameter(free_radius_m, :free_radius_m), finite_mechanical_parameter(growth, :growth),
            checked_positive_parameter(nominal_velocity_m_s, :nominal_velocity_m_s),
            checked_positive_parameter(nominal_load_N, :nominal_load_N),
            checked_positive_parameter(vertical_stiffness_N_m, :vertical_stiffness_N_m),
            finite_mechanical_parameter(radius_stiffness_factor, :radius_stiffness_factor),
            finite_mechanical_parameter(radius_peak_factor, :radius_peak_factor),
            finite_mechanical_parameter(radius_load_factor, :radius_load_factor),
            checked_positive_parameter(radius_factor, :radius_factor))
    end
end

port_domains(::LoadedWheelAxle) = (MechanicalRotational, MechanicalTranslational)
component_internals(::LoadedWheelAxle) = 1
component_inputs(::LoadedWheelAxle) = 1
is_linear(::LoadedWheelAxle) = false

"굴림 반지름 R [m]과 dR/dΩ."
@inline function loaded_rolling_radius(wheel::LoadedWheelAxle, speed_rad_s, normal_force_N)
    radius_m = wheel.free_radius_m
    load = normal_force_N / wheel.nominal_load_N
    growth = wheel.growth * (radius_m / wheel.nominal_velocity_m_s)^2
    sink_m = wheel.nominal_load_N / wheel.vertical_stiffness_N_m *
        (wheel.radius_peak_factor * atan(wheel.radius_stiffness_factor * load) + wheel.radius_load_factor * load)
    return radius_m * (wheel.radius_factor + growth * speed_rad_s^2) - sink_m, 2 * radius_m * growth * speed_rad_s
end

@inline function evaluate!(residual, jacobian, wheel::LoadedWheelAxle, view, point, mode)
    speed_rad_s = across(point, view, 1)
    radius_m, slope = loaded_rolling_radius(wheel, speed_rad_s, input(point, view, 1))
    traction_N = internal(point, view, 1)
    axle_node = port_node(view, 1)
    hub_node = port_node(view, 2)
    row = view.internals[1]
    add_flow!(residual, view, 1, radius_m * traction_N)
    add_flow!(residual, view, 2, -traction_N)
    add_jacobian!(jacobian, axle_node, row, radius_m)
    add_jacobian!(jacobian, axle_node, axle_node, slope * traction_N)
    add_jacobian!(jacobian, hub_node, row, -1.0)
    # V_P − R(Ω) Ω = 0.
    add_equation!(residual, view, 1, across(point, view, 2) - radius_m * speed_rad_s)
    add_jacobian!(jacobian, row, hub_node, 1.0)
    add_jacobian!(jacobian, row, axle_node, -radius_m - slope * speed_rad_s)
    return nothing
end

function magic_tire_parts(wheel, tread, compliance, stiffness_N_m, damping_N_s_m, inertia, inertia_kg_m2,
                          initial_velocity_rad_s)
    parts = Tuple{String, Component, Tuple}[]
    if inertia
        push!(parts, ("inertia", Inertia(; inertia_kg_m2=inertia_kg_m2, initial_velocity_rad_s=initial_velocity_rad_s),
            (1,)))
    end
    if compliance
        push!(parts, ("rolling_radius", wheel, (1, "contact")))
        push!(parts, ("spring", TranslationalSpring(; stiffness_N_m=stiffness_N_m), ("contact", "tread")))
        push!(parts, ("damper", TranslationalDamper(; damping_N_s_m=damping_N_s_m), ("contact", "tread")))
    else
        push!(parts, ("rolling_radius", wheel, (1, "tread")))
    end
    push!(parts, ("road", tread, ("tread", 2)))
    return parts
end

"""
    TireRoadInteractionMagicFormula(; radius_m=0.3, coefficients=MagicFormulaPeak(), low_speed_m_s=1,
                                    transition_m_s=0.1, slip_min=-1.5, slip_max=1.5)

Simscape Driveline Tire-Road Interaction (Magic Formula). 포트 (A 축, H 허브), 입력 u₁ = 수직 하중 N [N],
출력 y₁ = 미끄럼 S다. 굴림 반지름 R로 트레드 속도 V_T = R Ω이고 `MagicFormulaTread`가 힘을 낸다.
"""
struct TireRoadInteractionMagicFormula <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function TireRoadInteractionMagicFormula(; radius_m=0.3, coefficients=MagicFormulaPeak(), low_speed_m_s=1,
                                             transition_m_s=0.1, slip_min=-1.5, slip_max=1.5)
        tread = MagicFormulaTread(; coefficients=coefficients, low_speed_m_s=low_speed_m_s,
            transition_m_s=transition_m_s, slip_min=slip_min, slip_max=slip_max)
        return new(magic_tire_parts(WheelAxle(; radius_m), tread, false, 1.0, 0.0, false, 1.0, 0.0))
    end
end

composite_parts(tire::TireRoadInteractionMagicFormula) = tire.parts
composite_port_domains(::TireRoadInteractionMagicFormula) = (MechanicalRotational, MechanicalTranslational)

"""
    TireMagicFormula(; radius_m=0.3, coefficients=MagicFormulaPeak(), compliance=false, stiffness_N_m=1e6,
                     damping_N_s_m=1000, inertia=false, inertia_kg_m2=1, initial_velocity_rad_s=0,
                     rolling_resistance=0, resistance_velocity_m_s=1e-3, low_speed_m_s=1, transition_m_s=0.1,
                     slip_min=-1.5, slip_max=1.5, resistance_exponent=1, wheel=nothing)

Simscape Driveline Tire (Magic Formula). 포트 (A, H), 입력 u₁ = 수직 하중 N [N], 출력 y₁ = 미끄럼 S다.
축 — 굴림 반지름 — (선택) 세로 유연부 스프링 k + 감쇠기 c — 트레드 — Magic Formula — 허브의 순서이고,
선택 관성 J (기본 끔)를 축에 단다. 구름 저항 계수 c_R > 0이면 허브에 c_R N tanh(4 V_H / v_th)를 더한다.
`wheel`에 `LoadedWheelAxle`을 주면 굴림 반지름이 하중을 따르고, 하중을 받는 입력이 앞에 하나 더 생긴다 (둘에 같은 N을 준다).
"""
struct TireMagicFormula <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function TireMagicFormula(; radius_m=0.3, coefficients=MagicFormulaPeak(), compliance=false, stiffness_N_m=1e6,
                              damping_N_s_m=1000, inertia=false, inertia_kg_m2=1, initial_velocity_rad_s=0,
                              rolling_resistance=0, resistance_velocity_m_s=1e-3, low_speed_m_s=1,
                              transition_m_s=0.1, slip_min=-1.5, slip_max=1.5, resistance_exponent=1, wheel=nothing)
        tread = MagicFormulaTread(; coefficients=coefficients, low_speed_m_s=low_speed_m_s,
            transition_m_s=transition_m_s, slip_min=slip_min, slip_max=slip_max, resistance_exponent,
            rolling_resistance=rolling_resistance, resistance_velocity_m_s=resistance_velocity_m_s)
        return new(magic_tire_parts(isnothing(wheel) ? WheelAxle(; radius_m) : wheel, tread, compliance, stiffness_N_m, damping_N_s_m, inertia,
            inertia_kg_m2, initial_velocity_rad_s))
    end
end

composite_parts(tire::TireMagicFormula) = tire.parts
composite_port_domains(::TireMagicFormula) = (MechanicalRotational, MechanicalTranslational)

# Magic Formula 구름 저항 f_R = F_z0 q₁ (N / F_z0)^q₇ (p / p₀)^q₈를 c N^e로 쓴 계수 (c, e). 속도와 견인력에 따른 항
# (q₂ ~ q₆)은 식을 확인하지 못해 받지 않는다.
function magic_rolling_resistance(coefficients, nominal_load_N, pressure_ratio)
    if length(coefficients) != 8
        throw(ArgumentError("resistance_coefficients must have 8 values"))
    elseif any(!iszero, coefficients[2:6])
        throw(ArgumentError("resistance_coefficients 2 to 6 must be 0"))
    end
    exponent = coefficients[7]
    return nominal_load_N^(1 - exponent) * coefficients[1] * pressure_ratio^coefficients[8], exponent
end

# 케이스의 값으로 타이어를 만든다. 하중 의존 계수는 Simscape처럼 벡터로 받는다.
function tire_magic_formula_from_case(; parameterization=:peak, normal_force_N=3000, peak_force_N=3500,
        peak_slip_percent=10, stiffness_factor=10, shape_factor=1.9, peak_factor=1, curvature_factor=0.97,
        nominal_load_N=4000, load_shape=1.685, load_peak=[1.21, -0.037], load_curvature=[0.344, 0.095, -0.02, 0],
        load_stiffness=[21.51, -0.163, 0.245], load_slip_shift=[-0.002, 0.002], load_force_shift=[0, 0],
        rolling_resistance=false, rolling_coefficient=0.015, resistance_model=:constant,
        resistance_nominal_load_N=4000, resistance_coefficients=[0.007, 0, 0, 0, 0, 0, 0.9, -0.4],
        pressure_Pa=2.2e5, nominal_pressure_Pa=2.2e5, radius_model=:constant, free_radius_m=0.3, radius_growth=0,
        nominal_velocity_m_s=16.67, vertical_stiffness_N_m=2e5, radius_stiffness_factor=8.4, radius_peak_factor=0.27,
        radius_load_factor=0.07, radius_factor=1, keywords...)
    if parameterization == :peak
        coefficients = MagicFormulaPeak(; normal_force_N, peak_force_N, peak_slip_percent)
    elseif parameterization == :constant
        coefficients = MagicFormulaCoefficients(; stiffness_factor, shape_factor, peak_factor, curvature_factor)
    elseif parameterization == :load
        coefficients = MagicFormulaPacejka(; nominal_load_N, p_Cx1=load_shape, p_Dx1=load_peak[1], p_Dx2=load_peak[2],
            p_Ex1=load_curvature[1], p_Ex2=load_curvature[2], p_Ex3=load_curvature[3], p_Ex4=load_curvature[4],
            p_Kx1=load_stiffness[1], p_Kx2=load_stiffness[2], p_Kx3=load_stiffness[3], p_Hx1=load_slip_shift[1],
            p_Hx2=load_slip_shift[2], p_Vx1=load_force_shift[1], p_Vx2=load_force_shift[2])
    elseif parameterization == :signal
        coefficients = MagicFormulaSignal()
    else
        throw(ArgumentError("parameterization must be :peak, :constant, :load or :signal"))
    end
    if radius_model ∉ (:constant, :magic)
        throw(ArgumentError("radius_model must be :constant or :magic"))
    end
    wheel = radius_model == :constant ? nothing : LoadedWheelAxle(; free_radius_m, growth=radius_growth, nominal_velocity_m_s,
        nominal_load_N, vertical_stiffness_N_m, radius_stiffness_factor, radius_peak_factor, radius_load_factor, radius_factor)
    exponent = 1
    if !rolling_resistance
        rolling_coefficient = 0
    elseif resistance_model == :magic
        rolling_coefficient, exponent = magic_rolling_resistance(resistance_coefficients, resistance_nominal_load_N,
            pressure_Pa / nominal_pressure_Pa)
    elseif resistance_model != :constant
        throw(ArgumentError("resistance_model must be :constant or :magic"))
    end
    return TireMagicFormula(; coefficients, rolling_resistance=rolling_coefficient, resistance_exponent=exponent, wheel,
        keywords...)
end

"""
    TireSimple(; radius_m=0.3, compliance=false, stiffness_N_m=1e6, damping_N_s_m=1000, inertia=false,
               inertia_kg_m2=1, initial_velocity_rad_s=0)

Simscape Driveline Tire (Simple)의 미끄럼 없는 굴림이다. 포트 (A, H)이고 바퀴 축과 허브는 V_H = r Ω를 지킨다.
유연부를 켜면 A와 바퀴 축 사이에 회전 스프링 k r²와 감쇠기 c r²를 둔다 (`.ssc`와 같다).
관성을 켜면 바퀴 축 (유연부가 없으면 A)에 J를 단다.
"""
struct TireSimple <: CompositeComponent
    parts::Vector{Tuple{String, Component, Tuple}}

    function TireSimple(; radius_m=0.3, compliance=false, stiffness_N_m=1e6, damping_N_s_m=1000, inertia=false,
                        inertia_kg_m2=1, initial_velocity_rad_s=0)
        wheel = WheelAxle(; radius_m=radius_m)
        radius_m = wheel.radius_m
        parts = Tuple{String, Component, Tuple}[]
        axle = compliance ? "wheel" : 1
        if compliance
            push!(parts, ("spring", RotationalSpring(; stiffness_N_m_rad=stiffness_N_m * radius_m^2), (1, "wheel")))
            push!(parts, ("damper", RotationalDamper(; damping_N_m_s_rad=damping_N_s_m * radius_m^2), (1, "wheel")))
        end
        if inertia
            push!(parts, ("inertia", Inertia(; inertia_kg_m2=inertia_kg_m2,
                initial_velocity_rad_s=initial_velocity_rad_s), (axle,)))
        end
        push!(parts, ("wheel_axle", wheel, (axle, 2)))
        return new(parts)
    end
end

composite_parts(tire::TireSimple) = tire.parts
composite_port_domains(::TireSimple) = (MechanicalRotational, MechanicalTranslational)
