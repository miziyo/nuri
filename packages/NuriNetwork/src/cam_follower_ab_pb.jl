# 각도 기반 캠 축과 위치 기반 종동절을 잇는 마찰 없는 캠 기구를 정의한다.

const CAM_DEFAULT_ANGLES_RAD = collect(range(0, 0.98 * 2π; length=50))
const CAM_DEFAULT_LENGTHS_M = 0.25 .+ 0.1 .* sin.(CAM_DEFAULT_ANGLES_RAD)

function cam_table_vector(values, name)
    if !isa(values, AbstractVector) || !all(value -> isa(value, Real), values)
        throw(ArgumentError("$name must be a vector of real numbers"))
    end
    table = Float64.(values)
    if !all(isfinite, table)
        throw(ArgumentError("$name must be finite"))
    end
    return table
end

"""
    cam_weighted_central_difference(angles_rad, lengths_m)

간격이 고르지 않은 3점 중심 차분 dL/dθ [m/rad]를 안쪽 점마다 구한다. 결과는 입력보다 2개 짧다.
h₁ = θᵢ − θᵢ₋₁, h₂ = θᵢ₊₁ − θᵢ일 때
`Dᵢ = h₁/(h₁ + h₂) · (Lᵢ₊₁ − Lᵢ)/h₂ + h₂/(h₁ + h₂) · (Lᵢ − Lᵢ₋₁)/h₁`다.
"""
function cam_weighted_central_difference(angles_rad, lengths_m)
    point_count = length(angles_rad)
    rates = zeros(point_count - 2)
    for i in 2:(point_count - 1)
        step_before = angles_rad[i] - angles_rad[i - 1]
        step_after = angles_rad[i + 1] - angles_rad[i]
        slope_before = (lengths_m[i] - lengths_m[i - 1]) / step_before
        slope_after = (lengths_m[i + 1] - lengths_m[i]) / step_after
        total_step = step_before + step_after
        rates[i - 1] = step_before / total_step * slope_after + step_after / total_step * slope_before
    end
    return rates
end

"""
    CamAndFollowerABPB(; angles_rad, lengths_m, eccentricity_m=0)

포트 순서는 Br, Fr (각도 기반 회전, 캠 축), Bt, Ft (위치 기반 병진, 축과 접촉점)다.
Br과 Fr은 같은 축이다: ω_Br = ω_Fr, 시작 각 차이 θ_Fr − θ_Br = 0.
표 (θᵢ [rad], Lᵢ [m])는 캠 각과 종동절 길이 x_Ft − x_Bt다. 기본 표는 θᵢ = 0..0.98·2π의 50점, Lᵢ = 0.25 + 0.1 sin θᵢ다.

식 (상태는 축 각 θ = θ_Br, dθ/dt = ω_Br):
1. 감은 각 θ_w = θ mod 2π.
2. 길이 표의 양쪽에 2점씩 감아 붙인 표 (θ − 2π, θ + 2π)를 makima로 보간해 L(θ_w)를 구한다.
3. 길이 표의 양쪽에 3점씩 감아 붙인 표로 가중 중심 차분 Dᵢ를 구하고, 2의 각에서 makima로 보간해 D(θ_w) [m/rad]를 구한다.
   D는 L 보간의 미분이 아니다 (Simscape 블록과 같다).
4. 속도: v_Ft − v_Bt = D(θ_w) ω_Br.
5. 힘: f [N]는 Bt에서 들어가 Ft로 나간다. Br로 들어가는 토크는 τ = f D(θ_w) [N·m]다. 그래서 τ ω + f v_Bt − f v_Ft = 0 (일률 보존).
   Simscape R2026a 블록은 τ = −f D로 일률을 보존하지 않는다 (문제 기록 057e, 사용자 결정 2026-12-14로 보존 부호를 쓴다).
6. 시작: x_Ft − x_Bt = L(θ_w(0)). θ(0)은 Br의 시작 각이다. 이 연결은 다른 상수 연결을 먼저 푼 뒤 더한다.

편심 e [m]는 압력각에만 쓰이고 운동을 바꾸지 않는다. 검사: 표 점 3개 이상, 같은 길이, 0 ≤ θᵢ < 2π, 순증가,
Lᵢ > 0, √(Lᵢ² − e²) > |e|. 접촉력 f < 0의 경고와 보이는 포트 선택은 두지 않는다 (ROADMAP 옵션 목록).
"""
struct CamAndFollowerABPB <: Component
    eccentricity_m::Float64
    wrapped_angles_rad::Vector{Float64}
    wrapped_lengths_m::Vector{Float64}
    length_slopes::Vector{Float64}
    wrapped_rates_m_rad::Vector{Float64}
    rate_slopes::Vector{Float64}

    function CamAndFollowerABPB(; angles_rad=CAM_DEFAULT_ANGLES_RAD, lengths_m=CAM_DEFAULT_LENGTHS_M, eccentricity_m=0)
        angles_rad = cam_table_vector(angles_rad, :angles_rad)
        lengths_m = cam_table_vector(lengths_m, :lengths_m)
        eccentricity_m = pb_parameter(eccentricity_m, :eccentricity_m)
        if length(angles_rad) != length(lengths_m)
            throw(ArgumentError("angles_rad and lengths_m must have the same length"))
        end
        if length(angles_rad) < 3
            throw(ArgumentError("angles_rad must have at least 3 points"))
        end
        if any(angle -> angle < 0, angles_rad) || any(angle -> angle >= 2π, angles_rad)
            throw(ArgumentError("angles_rad must be in [0, 2π)"))
        end
        if any(i -> angles_rad[i + 1] <= angles_rad[i], 1:(length(angles_rad) - 1))
            throw(ArgumentError("angles_rad must be strictly increasing"))
        end
        if any(length_m -> length_m <= 0, lengths_m)
            throw(ArgumentError("lengths_m must be positive"))
        end
        for length_m in lengths_m
            # 피치 곡선 반지름 √(L² − e²)는 |e|보다 커야 한다.
            if length_m^2 <= 2 * eccentricity_m^2
                throw(ArgumentError("pitch radius sqrt(L^2 - e^2) must be greater than |eccentricity_m|"))
            end
        end

        full_period_rad = 2π
        # 2점씩 감아 붙인 각과 길이 표.
        wrapped_angles_rad = vcat(angles_rad[(end - 1):end] .- full_period_rad, angles_rad, angles_rad[1:2] .+ full_period_rad)
        wrapped_lengths_m = vcat(lengths_m[(end - 1):end], lengths_m, lengths_m[1:2])
        # 3점씩 감아 붙인 표의 중심 차분은 2점씩 감아 붙인 각과 같은 개수다.
        wide_angles_rad = vcat(angles_rad[(end - 2):end] .- full_period_rad, angles_rad, angles_rad[1:3] .+ full_period_rad)
        wide_lengths_m = vcat(lengths_m[(end - 2):end], lengths_m, lengths_m[1:3])
        wrapped_rates_m_rad = cam_weighted_central_difference(wide_angles_rad, wide_lengths_m)
        length_slopes = makima_slopes(wrapped_angles_rad, wrapped_lengths_m)
        rate_slopes = makima_slopes(wrapped_angles_rad, wrapped_rates_m_rad)
        return new(eccentricity_m, wrapped_angles_rad, wrapped_lengths_m, length_slopes, wrapped_rates_m_rad, rate_slopes)
    end
end

"""
    cam_hermite_value(positions, values, slopes, x)

makima 기울기 sᵢ를 쓰는 3차 에르미트 보간. 구간 [xᵢ, xᵢ₊₁], h = xᵢ₊₁ − xᵢ, t = (x − xᵢ)/h일 때
`p = (2t³ − 3t² + 1) yᵢ + (t³ − 2t² + t) h sᵢ + (−2t³ + 3t²) yᵢ₊₁ + (t³ − t²) h sᵢ₊₁`다.
"""
function cam_hermite_value(positions, values, slopes, x)
    interval = clamp(searchsortedlast(positions, x), 1, length(positions) - 1)
    step = positions[interval + 1] - positions[interval]
    t = (x - positions[interval]) / step
    t2 = t * t
    t3 = t2 * t
    start_weight = 2 * t3 - 3 * t2 + 1
    start_slope_weight = (t3 - 2 * t2 + t) * step
    end_weight = -2 * t3 + 3 * t2
    end_slope_weight = (t3 - t2) * step
    return start_weight * values[interval] + start_slope_weight * slopes[interval] +
        end_weight * values[interval + 1] + end_slope_weight * slopes[interval + 1]
end

"""
    cam_length(cam, angle_rad)

종동절 길이 L(θ mod 2π) [m].
"""
function cam_length(cam::CamAndFollowerABPB, angle_rad)
    wrapped_angle_rad = mod(angle_rad, 2π)
    return cam_hermite_value(cam.wrapped_angles_rad, cam.wrapped_lengths_m, cam.length_slopes, wrapped_angle_rad)
end

"""
    cam_rate(cam, angle_rad)

속도 비 D(θ mod 2π) [m/rad] (중심 차분 표의 makima 보간).
"""
function cam_rate(cam::CamAndFollowerABPB, angle_rad)
    wrapped_angle_rad = mod(angle_rad, 2π)
    return cam_hermite_value(cam.wrapped_angles_rad, cam.wrapped_rates_m_rad, cam.rate_slopes, wrapped_angle_rad)
end

port_domains(::CamAndFollowerABPB) = (MechanicalRotationalAB, MechanicalRotationalAB,
    MechanicalTranslationalPB, MechanicalTranslationalPB)
component_states(::CamAndFollowerABPB) = 1
component_internals(::CamAndFollowerABPB) = 2
is_linear(::CamAndFollowerABPB) = false
initial_displacement_links(::CamAndFollowerABPB) = ((1, 2, 0.0),)
derived_displacement_links(cam::CamAndFollowerABPB, port_displacements) = ((3, 4, cam_length(cam, port_displacements[1])),)
initial_states(::CamAndFollowerABPB, port_displacements) = [port_displacements[1]]

@inline function evaluate!(residual, jacobian, cam::CamAndFollowerABPB, view, point, mode)
    base_axle_node = port_node(view, 1)
    follower_axle_node = port_node(view, 2)
    base_translational_node = port_node(view, 3)
    follower_translational_node = port_node(view, 4)
    force_row = view.internals[1]
    link_row = view.internals[2]
    rate_m_rad = cam_rate(cam, state(point, view, 1))

    # 힘 f는 Bt에서 들어가 Ft로 나가고, Br에는 토크 f D로 들어간다.
    force_N = internal(point, view, 1)
    add_flow!(residual, view, 3, force_N)
    add_jacobian!(jacobian, base_translational_node, force_row, 1.0)
    add_flow!(residual, view, 4, -force_N)
    add_jacobian!(jacobian, follower_translational_node, force_row, -1.0)
    add_flow!(residual, view, 1, rate_m_rad * force_N)
    add_jacobian!(jacobian, base_axle_node, force_row, rate_m_rad)

    # 축의 연결 토크는 Br에서 나가 Fr로 들어간다.
    link_torque_N_m = internal(point, view, 2)
    add_flow!(residual, view, 1, link_torque_N_m)
    add_jacobian!(jacobian, base_axle_node, link_row, 1.0)
    add_flow!(residual, view, 2, -link_torque_N_m)
    add_jacobian!(jacobian, follower_axle_node, link_row, -1.0)

    # 식 1: v_Ft − v_Bt − D ω_Br = 0.
    axle_velocity_rad_s = across(point, view, 1)
    relative_velocity_m_s = across(point, view, 4) - across(point, view, 3)
    add_equation!(residual, view, 1, relative_velocity_m_s - rate_m_rad * axle_velocity_rad_s)
    add_jacobian!(jacobian, force_row, follower_translational_node, 1.0)
    add_jacobian!(jacobian, force_row, base_translational_node, -1.0)
    add_jacobian!(jacobian, force_row, base_axle_node, -rate_m_rad)

    # 식 2: ω_Br − ω_Fr = 0.
    add_equation!(residual, view, 2, axle_velocity_rad_s - across(point, view, 2))
    add_jacobian!(jacobian, link_row, base_axle_node, 1.0)
    add_jacobian!(jacobian, link_row, follower_axle_node, -1.0)
    return nothing
end

@inline function state_derivatives!(dx, ::CamAndFollowerABPB, view, point, mode)
    dx[view.states[1]] = across(point, view, 1)
    return nothing
end
