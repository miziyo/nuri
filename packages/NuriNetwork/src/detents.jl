# Simscape Driveline Rotational Detent와 Translational Detent를 두 포트 회로망 부품으로 정의한다.
# 소스가 암호화되어 있어 법칙은 검은 상자 시험으로 정했다 (작업 037, prototypes/037-detents/notes.md).
# 노치 곡선 q_d(φ)는 "점마다 감은 표 하나"다. 노치 중심마다 표 점을 옮기고 (회전은 점마다 [−π, π)로 감고),
# 위치 오름차순으로 정렬한 합친 표를 보간한다. 꺾이는 점은 합친 표의 위치 점이므로 구간 번호를 모드에 쓰고
# 감시 함수 2개로 구간 경계를 찾는다 (표 구간 모드).
# 회전 Detent의 모드에는 회전 수 n도 넣는다 (작업 039): 모드 = s + S n (s 구간 번호, S 구간 수, n 정수).
# 구간 안의 위치 d = φ − 2π n은 모드 안에서 φ의 1차식이라 뛰지 않는다. φ를 round로 2π 안에 접으면
# 구간 가운데에서 π 떨어진 곳에서 d가 뛰어, 큰 걸음이 그 뜀을 넘을 때 감시 함수가 거꾸로 불린다.

# peak 방식 노치 하나의 표 점 비율이다. x_j = ξ_j W/2, y_j = η_j q_pk (13점, 보간은 언제나 linear).
const DETENT_NOTCH_POSITION_RATIOS = [-1, -5 / 6, -2 / 3, -1 / 2, -1 / 3, -1 / 6, 0, 1 / 6, 1 / 3, 1 / 2, 2 / 3, 5 / 6, 1]
const DETENT_NOTCH_VALUE_RATIOS = [0, -0.25, -0.75, -1, -0.75, -0.25, 0, 0.25, 0.75, 1, 0.75, 0.25, 0]

# Simscape 기본 표다. 회전은 deg 값에 π/180을 곱한 값 [rad], 직선은 m 값이다.
const DETENT_DEFAULT_ANGLES_RAD = [-5, -4, -3, -1, 1, 3, 4, 5] .* (pi / 180)
const DETENT_DEFAULT_TORQUES_N_M = [0, 0, -0.25, -0.1, 0.1, 0.25, 0, 0]
const DETENT_DEFAULT_CENTERS_RAD = [-40, 0, 30, 85] .* (pi / 180)
const DETENT_DEFAULT_POSITIONS_M = [-0.015, -0.0123, -0.0076, -0.0011, 0.0011, 0.0076, 0.0123, 0.015]
const DETENT_DEFAULT_FORCES_N = [0, 0, -8.365, -5.87, 5.87, 8.365, 0, 0]

# 합친 표와 구간 정보다.
# positions, values: 합친 표의 위치 점 X (오름차순, 회전은 감음)와 표 값 Y [N·m 또는 N].
# slopes: makima 기울기. linear이면 빈 벡터다.
# boundaries: 구간 경계 P_1 < … < P_{S+1}. 직선은 양 끝이 ∓Inf다.
# intervals: 구간 s의 표 구간 번호. 0이면 Y_1, 점 수 n이면 Y_n (상수)이다.
struct DetentTable
    wrapped::Bool
    positions::Vector{Float64}
    values::Vector{Float64}
    slopes::Vector{Float64}
    boundaries::Vector{Float64}
    intervals::Vector{Int}
end

# 점마다 감는 함수 w(a) = mod(a + π, 2π) − π. 결과는 [−π, π)이다.
function wrap_detent_angle(angle_rad)
    return mod(angle_rad + pi, 2pi) - pi
end

# 값들이 실수 벡터이고 모두 유한한지 확인하고 Float64 벡터로 바꾼다. 정수가 섞여도 받는다.
function detent_vector(values, name)
    if !isa(values, AbstractVector)
        throw(ArgumentError("$name must be a vector"))
    end
    numbers = Float64[]
    for value in values
        if !isa(value, Real)
            throw(ArgumentError("$name must contain numbers"))
        end
        push!(numbers, finite_mechanical_parameter(value, Symbol(name)))
    end
    return numbers
end

# 상수 기호가 허용 목록 안에 있는지 확인한다.
function validate_detent_symbol(value, allowed, name)
    if !isa(value, Symbol) || value ∉ allowed
        throw(ArgumentError("$name must be one of: $(join(allowed, ", "))"))
    end
    return nothing
end

# 점성 계수 μ_v ≥ 0, 마찰 비 r_f ≥ 0, 마찰 속도 문턱 v_thr > 0을 확인한다.
function validate_detent_friction(viscous, friction_ratio, threshold_velocity)
    if viscous < 0
        throw(ArgumentError("viscous coefficient must be nonnegative"))
    end
    if friction_ratio < 0
        throw(ArgumentError("friction ratio must be nonnegative"))
    end
    if threshold_velocity <= 0
        throw(ArgumentError("threshold velocity must be positive"))
    end
    return nothing
end

# 표 방식의 상대 위치와 값을 확인한다: 점 3개 이상, 길이 같음, 상대 위치 순오름차순.
function validate_detent_table(table_positions, table_values)
    if length(table_positions) != length(table_values)
        throw(ArgumentError("table vectors must have the same length"))
    end
    if length(table_positions) < 3
        throw(ArgumentError("table must have at least 3 points"))
    end
    for i in 1:(length(table_positions) - 1)
        if table_positions[i + 1] <= table_positions[i]
            throw(ArgumentError("table positions must be strictly increasing"))
        end
    end
    return nothing
end

# 노치 하나의 표 점 (x_j, y_j)와 마찰 기준 q_pk를 `(positions, values, q_pk)`로 반환한다.
# peak 방식은 x_j = ξ_j W/2, y_j = η_j q_pk이고 q_pk는 peak다. 표 방식은 사용자 표이고 q_pk = max_j |y_j|이다.
# 쓰지 않는 방식의 매개변수는 검사하지 않고 무시한다.
function detent_notch_knots(peak_method, peak_value, width_value, table_positions, table_values)
    if peak_method
        peak = finite_mechanical_parameter(peak_value, :peak)
        width = finite_mechanical_parameter(width_value, :notch_width)
        if peak <= 0
            throw(ArgumentError("peak must be positive"))
        end
        if width <= 0
            throw(ArgumentError("notch width must be positive"))
        end
        return DETENT_NOTCH_POSITION_RATIOS .* (width / 2), DETENT_NOTCH_VALUE_RATIOS .* peak, peak
    end
    positions = detent_vector(table_positions, "table positions")
    values = detent_vector(table_values, "table values")
    validate_detent_table(positions, values)
    return positions, values, maximum(abs, values)
end

# 회전 `:regular` 간격의 노치 중심 c_k = 2π (k − 1)/K [rad]와 중심 간격 s = 2π/K [rad]를 반환한다.
function regular_detent_centers(detent_count)
    requested_count = finite_mechanical_parameter(detent_count, :detent_count)
    if requested_count < 1 || !isinteger(requested_count)
        throw(ArgumentError("detent_count must be an integer of at least 1"))
    end
    notch_count = Int(requested_count)
    centers = [2pi * (k - 1) / notch_count for k in 1:notch_count]
    return centers, 2pi / notch_count
end

# 회전 `:vector` 간격의 노치 중심 [rad]와 중심 간격 s [rad]를 반환한다.
# 중심은 비어 있지 않고, 원소마다 −π ≤ c < π이고, 순오름차순이다. s = min(이웃 차이, 2π + c_1 − c_K)이다.
function vector_detent_centers(centers_rad)
    centers = detent_vector(centers_rad, "centers")
    if isempty(centers)
        throw(ArgumentError("centers must not be empty"))
    end
    for center in centers
        if center < -pi || center >= pi
            throw(ArgumentError("centers must satisfy -pi <= c < pi"))
        end
    end
    center_gap = 2pi + centers[1] - centers[end]
    for i in 1:(length(centers) - 1)
        if centers[i + 1] <= centers[i]
            throw(ArgumentError("centers must be strictly increasing"))
        end
        center_gap = min(center_gap, centers[i + 1] - centers[i])
    end
    return centers, center_gap
end

"""
    makima_slopes(positions, values)

점 (x_i, y_i), i = 1..n (n ≥ 3, x 순오름차순)의 MATLAB `makima` 기울기 s_i를 반환한다.
구간 기울기 δ_i = (y_{i+1} − y_i)/(x_{i+1} − x_i)를 양 끝에서 두 개씩 늘이고
(δ_0 = 2δ_1 − δ_2, δ_{−1} = 3δ_1 − 2δ_2, 끝도 같은 방식), 가중치
w_1 = |δ_{i+1} − δ_i| + |δ_{i+1} + δ_i|/2, w_2 = |δ_{i−1} − δ_{i−2}| + |δ_{i−1} + δ_{i−2}|/2에서
s_i = (w_1 δ_{i−1} + w_2 δ_i)/(w_1 + w_2)이다. w_1 + w_2 = 0이면 s_i = 0이다.
"""
function makima_slopes(positions, values)
    knot_count = length(positions)
    secants = zeros(knot_count - 1)
    for i in 1:(knot_count - 1)
        secants[i] = (values[i + 1] - values[i]) / (positions[i + 1] - positions[i])
    end
    # 늘인 기울기 열: 앞 두 개, 구간 기울기 n − 1개, 뒤 두 개.
    extended = vcat(3 * secants[1] - 2 * secants[2], 2 * secants[1] - secants[2], secants,
        2 * secants[end] - secants[end - 1], 3 * secants[end] - 2 * secants[end - 1])
    slopes = zeros(knot_count)
    for i in 1:knot_count
        two_before = extended[i]
        before = extended[i + 1]
        after = extended[i + 2]
        two_after = extended[i + 3]
        weight_after = abs(two_after - after) + abs(two_after + after) / 2
        weight_before = abs(before - two_before) + abs(before + two_before) / 2
        total_weight = weight_after + weight_before
        if total_weight == 0
            slopes[i] = 0.0
        else
            slopes[i] = (weight_after * before + weight_before * after) / total_weight
        end
    end
    return slopes
end

# 모든 노치 중심 c_k와 표 점 (x_j, y_j)에서 X = w(c_k + x_j), Y = y_j를 모아 X의 오름차순으로 정렬한다.
# 회전(wrapped)은 점마다 따로 감는다. 직선은 감지 않는다.
function merge_detent_knots(notch_positions, notch_values, centers, wrapped)
    merged_positions = Float64[]
    merged_values = Float64[]
    for center in centers
        for position in notch_positions
            shifted_position = center + position
            if wrapped
                shifted_position = wrap_detent_angle(shifted_position)
            end
            push!(merged_positions, shifted_position)
        end
        append!(merged_values, notch_values)
    end
    order = sortperm(merged_positions)
    return merged_positions[order], merged_values[order]
end

# 구간 경계 P_1 < … < P_{S+1}을 만든다. 회전은 (−π, ±π 안쪽의 서로 다른 X들, π), 직선은 (−Inf, 서로 다른 X들, +Inf)다.
# 중복된 X는 하나만 쓴다. 회전에서 X = −π인 점은 경계 −π와 같으므로 따로 넣지 않는다.
function detent_boundaries(positions, wrapped)
    inner = Float64[]
    for position in unique(positions)
        if !wrapped || (position > -pi && position < pi)
            push!(inner, position)
        end
    end
    if wrapped
        return vcat(-pi, inner, pi)
    end
    return vcat(-Inf, inner, Inf)
end

# 구간 s의 표 구간 번호 i_s를 구한다. 구간 가운데 점의 `searchsortedlast(X, ·)`이고,
# 무한 구간은 유한 끝에서 1만큼 안쪽 점을 쓴다. i_s = 0이면 Y_1, i_s = n이면 Y_n (상수)이다.
function detent_segment_intervals(positions, boundaries)
    intervals = zeros(Int, length(boundaries) - 1)
    for segment in eachindex(intervals)
        lower = boundaries[segment]
        upper = boundaries[segment + 1]
        if isfinite(lower) && isfinite(upper)
            probe = (lower + upper) / 2
        elseif isfinite(lower)
            probe = lower + 1.0
        else
            probe = upper - 1.0
        end
        intervals[segment] = searchsortedlast(positions, probe)
    end
    return intervals
end

# 노치 하나의 표와 노치 중심으로 합친 표, 기울기, 구간 정보를 만든다. smooth가 참이면 makima 보간이다.
function build_detent_table(notch_positions, notch_values, centers, wrapped, smooth)
    positions, values = merge_detent_knots(notch_positions, notch_values, centers, wrapped)
    slopes = Float64[]
    if smooth
        slopes = makima_slopes(positions, values)
    end
    boundaries = detent_boundaries(positions, wrapped)
    intervals = detent_segment_intervals(positions, boundaries)
    return DetentTable(wrapped, positions, values, slopes, boundaries, intervals)
end

"""
    RotationalDetent(; parameterization=:torque, peak_torque_N_m=0.25, notch_width_rad=5π/180,
                     relative_angles_rad=[−5, −4, −3, −1, 1, 3, 4, 5]°, torques_N_m=[0, 0, −0.25, −0.1, 0.1, 0.25, 0, 0],
                     interpolation=:linear, spacing=:regular, detent_count=1,
                     centers_rad=[−40, 0, 30, 85]°, viscous_N_m_s_rad=0.1, friction_ratio=0.01,
                     threshold_velocity_rad_s=10 rpm, initial_angle_rad=0)

회전 포트 순서는 (R, C)이다. 상태는 상대 각 φ [rad]이고 φ' = v = ω_R − ω_C [rad/s]이며 처음값은 φ0이다.
R에서 C로 전달하는 토크 [N·m]는 다음과 같다.

    τ = τ_d(φ) + μ_v v + r_f τ_pk tanh(4 v / v_thr)

μ_v [N·m·s/rad]는 점성 계수, r_f는 마찰 비, v_thr [rad/s]는 마찰 속도 문턱이다.
τ_pk는 `:torque` 방식에서 `peak_torque_N_m`, `:tlu` 방식에서 max_j |τ_j|이다.

노치 곡선 τ_d는 합친 표의 보간이다.
1. 노치 하나의 표 점 (x_j, y_j)를 정한다. `:torque` 방식은 13점이고 x_j = ξ_j W/2, y_j = η_j τ_pk이다
   (ξ = −1, −5/6, …, 5/6, 1, η = 0, −1/4, −3/4, −1, −3/4, −1/4, 0, 1/4, 3/4, 1, 3/4, 1/4, 0, W는 노치 폭).
   보간은 언제나 linear다. `:tlu` 방식은 (`relative_angles_rad`, `torques_N_m`)이고 보간은 `:linear` 또는 `:smooth`(MATLAB makima)다.
2. 노치 중심 c_k, k = 1..K: `spacing=:regular`는 c_k = 2π (k − 1)/K (K = `detent_count`),
   `:vector`는 `centers_rad`이다.
3. 모든 k, j에 대해 X = w(c_k + x_j), Y = y_j를 모아 X의 오름차순으로 정렬한다. w(a) = mod(a + π, 2π) − π이고
   점마다 따로 감는다.
4. τ_d(φ) = 합친 표의 보간 (입력 w(φ)). 범위 밖은 끝 값 Y_1, Y_n이다. makima 기울기는 합친 표 전체로 계산한다.

그 결과 노치 사이는 이웃 노치의 끝 값을 보간으로 잇고, makima 기울기는 이웃 노치의 점에 영향을 받으며,
w(φ) = ±π에서 토크가 불연속일 수 있다 (Simscape와 같다).

꺾이는 점은 합친 표의 X이다. 구간 경계는 (−π, ±π 안쪽의 서로 다른 X들, π)이고 구간은 S개다.
모드는 구간 번호 s (1..S)와 회전 수 n (정수, 음수 가능)을 묶은 정수 하나다.

    mode = s + S n,   s = mod(mode − 1, S) + 1,   n = fld(mode − 1, S)

감시 함수 2개 g_1 = P_s − d, g_2 = d − P_{s+1}이 구간을 떠나는 때를 찾는다. d = φ − 2π n은
구간 안의 위치이고 모드 안에서 φ의 1차식이다. 감시 1이 s = 1에서 일어나면 (S, n − 1)로,
감시 2가 s = S에서 일어나면 (1, n + 1)로 가고 그 밖은 s ∓ 1이다 (n은 그대로).
Jacobian은 ∂τ/∂v = μ_v + r_f τ_pk (4/v_thr)(1 − tanh²(4v/v_thr))이다.

모든 수는 유한해야 한다. `parameterization`은 `:torque` 또는 `:tlu`, `interpolation`은 `:linear` 또는 `:smooth`,
`spacing`은 `:regular` 또는 `:vector`다. 쓰는 방식의 매개변수만 검사한다:
τ_pk > 0, W > 0, 표는 점 3개 이상이고 길이가 같고 상대 각이 순오름차순, `detent_count`는 1 이상의 정수,
`centers_rad`는 비어 있지 않고 −π ≤ c < π이고 순오름차순이다.
노치 범위 (`:torque`는 W, `:tlu`는 x_m − x_1)는 중심 간격 s보다 작아야 한다. s는 `:regular`에서 2π/K,
`:vector`에서 min(이웃 차이, 2π + c_1 − c_K)이다. μ_v ≥ 0, r_f ≥ 0, v_thr > 0이다.
"""
struct RotationalDetent <: Component
    table::DetentTable
    viscous::Float64
    kinetic::Float64
    threshold_velocity::Float64
    initial_position::Float64

    function RotationalDetent(; parameterization=:torque, peak_torque_N_m=0.25, notch_width_rad=5 * pi / 180,
            relative_angles_rad=DETENT_DEFAULT_ANGLES_RAD, torques_N_m=DETENT_DEFAULT_TORQUES_N_M,
            interpolation=:linear, spacing=:regular, detent_count=1, centers_rad=DETENT_DEFAULT_CENTERS_RAD,
            viscous_N_m_s_rad=0.1, friction_ratio=0.01, threshold_velocity_rad_s=10 * 2pi / 60,
            initial_angle_rad=0)
        validate_detent_symbol(parameterization, (:torque, :tlu), "parameterization")
        validate_detent_symbol(interpolation, (:linear, :smooth), "interpolation")
        validate_detent_symbol(spacing, (:regular, :vector), "spacing")
        viscous = finite_mechanical_parameter(viscous_N_m_s_rad, :viscous_N_m_s_rad)
        ratio = finite_mechanical_parameter(friction_ratio, :friction_ratio)
        threshold_velocity = finite_mechanical_parameter(threshold_velocity_rad_s, :threshold_velocity_rad_s)
        initial_angle = finite_mechanical_parameter(initial_angle_rad, :initial_angle_rad)
        validate_detent_friction(viscous, ratio, threshold_velocity)
        peak_method = parameterization == :torque
        notch_positions, notch_values, reference_torque = detent_notch_knots(peak_method, peak_torque_N_m,
            notch_width_rad, relative_angles_rad, torques_N_m)
        if spacing == :regular
            centers, center_gap = regular_detent_centers(detent_count)
        else
            centers, center_gap = vector_detent_centers(centers_rad)
        end
        notch_extent = notch_positions[end] - notch_positions[1]
        if notch_extent >= center_gap
            throw(ArgumentError("notch range must be less than the center spacing"))
        end
        smooth = !peak_method && interpolation == :smooth
        table = build_detent_table(notch_positions, notch_values, centers, true, smooth)
        return new(table, viscous, ratio * reference_torque, threshold_velocity, initial_angle)
    end
end

"""
    TranslationalDetent(; parameterization=:force, peak_force_N=10, notch_width_m=0.03,
                        relative_positions_m=[−15, −12.3, −7.6, −1.1, 1.1, 7.6, 12.3, 15] mm,
                        forces_N=[0, 0, −8.365, −5.87, 5.87, 8.365, 0, 0], interpolation=:linear,
                        viscous_N_s_m=0.1, friction_ratio=0.01, threshold_velocity_m_s=0.05, initial_position_m=0)

직선 포트 순서는 (R, C)이다. 상태는 상대 위치 x [m]이고 x' = v = v_R − v_C [m/s]이며 처음값은 x0이다.
R에서 C로 전달하는 힘 [N]은 다음과 같다.

    F = F_d(x) + μ_v v + r_f F_pk tanh(4 v / v_thr)

μ_v [N·s/m]는 점성 계수, r_f는 마찰 비, v_thr [m/s]는 마찰 속도 문턱이다.
F_pk는 `:force` 방식에서 `peak_force_N`, `:tlu` 방식에서 max_j |F_j|이다.

노치는 하나 (K = 1, 중심 0)이고 감지 않는다. 노치 곡선 F_d는 노치 하나의 표 (`:force`는 x_j = ξ_j W/2,
y_j = η_j F_pk의 13점 linear, `:tlu`는 (`relative_positions_m`, `forces_N`)와 `interpolation`)의 보간이고,
범위 밖은 끝 값이다. 꺾이는 점 (표의 위치 점)이 구간 경계이고, 구간은 (−∞, X들, +∞)이다.
모드는 구간 번호 s이고 (회전 수는 없다) 감시 함수 2개 g_1 = P_s − x, g_2 = x − P_{s+1}이 구간을 떠나는 때를 찾는다.
Jacobian은 ∂F/∂v = μ_v + r_f F_pk (4/v_thr)(1 − tanh²(4v/v_thr))이다.

`:geometry` 방식은 지원하지 않는다. 검사는 `RotationalDetent`와 같다 (노치 범위와 중심 간격의 검사는 없다).
"""
struct TranslationalDetent <: Component
    table::DetentTable
    viscous::Float64
    kinetic::Float64
    threshold_velocity::Float64
    initial_position::Float64

    function TranslationalDetent(; parameterization=:force, peak_force_N=10, notch_width_m=0.03,
            relative_positions_m=DETENT_DEFAULT_POSITIONS_M, forces_N=DETENT_DEFAULT_FORCES_N,
            interpolation=:linear, viscous_N_s_m=0.1, friction_ratio=0.01, threshold_velocity_m_s=0.05,
            initial_position_m=0)
        if parameterization == :geometry
            throw(ArgumentError("geometry parameterization is not supported"))
        end
        validate_detent_symbol(parameterization, (:force, :tlu), "parameterization")
        validate_detent_symbol(interpolation, (:linear, :smooth), "interpolation")
        viscous = finite_mechanical_parameter(viscous_N_s_m, :viscous_N_s_m)
        ratio = finite_mechanical_parameter(friction_ratio, :friction_ratio)
        threshold_velocity = finite_mechanical_parameter(threshold_velocity_m_s, :threshold_velocity_m_s)
        initial_position = finite_mechanical_parameter(initial_position_m, :initial_position_m)
        validate_detent_friction(viscous, ratio, threshold_velocity)
        peak_method = parameterization == :force
        notch_positions, notch_values, reference_force = detent_notch_knots(peak_method, peak_force_N,
            notch_width_m, relative_positions_m, forces_N)
        smooth = !peak_method && interpolation == :smooth
        table = build_detent_table(notch_positions, notch_values, [0.0], false, smooth)
        return new(table, viscous, ratio * reference_force, threshold_velocity, initial_position)
    end
end

const MechanicalDetent = Union{RotationalDetent, TranslationalDetent}

port_domains(::RotationalDetent) = (MechanicalRotational, MechanicalRotational)
port_domains(::TranslationalDetent) = (MechanicalTranslational, MechanicalTranslational)
component_states(::MechanicalDetent) = 1
initial_states(component::MechanicalDetent) = [component.initial_position]
is_linear(::MechanicalDetent) = false
component_guards(::MechanicalDetent) = 2
guard_directions(::MechanicalDetent) = (1, 1)

# 표 구간 번호 i (X_i ≤ d ≤ X_{i+1})에서 위치 d의 보간 값 [N·m 또는 N]이다.
# i = 0은 첫 점 아래, i = n은 끝 점 위라서 끝 값이다.
# linear: y_i + t (y_{i+1} − y_i), t = (d − X_i)/h. makima: 에르미트 3차식 (끝 기울기는 합친 표의 makima 기울기).
@inline function detent_interval_value(table::DetentTable, position, interval)
    knot_count = length(table.positions)
    if interval <= 0
        return table.values[1]
    end
    if interval >= knot_count
        return table.values[knot_count]
    end
    interval_width = table.positions[interval + 1] - table.positions[interval]
    ratio = (position - table.positions[interval]) / interval_width
    lower_value = table.values[interval]
    upper_value = table.values[interval + 1]
    if isempty(table.slopes)
        return lower_value + ratio * (upper_value - lower_value)
    end
    lower_basis = 2 * ratio^3 - 3 * ratio^2 + 1
    lower_slope_basis = ratio^3 - 2 * ratio^2 + ratio
    upper_basis = -2 * ratio^3 + 3 * ratio^2
    upper_slope_basis = ratio^3 - ratio^2
    return lower_basis * lower_value + lower_slope_basis * interval_width * table.slopes[interval] +
        upper_basis * upper_value + upper_slope_basis * interval_width * table.slopes[interval + 1]
end

# 모드에서 구간 번호 s를 꺼낸다. 회전은 mode = s + S n이라 s = mod(mode − 1, S) + 1이고, 직선은 mode = s이다.
@inline function detent_mode_segment(table::DetentTable, mode)
    if !table.wrapped
        return mode
    end
    segment_count = length(table.boundaries) - 1
    return mod(mode - 1, segment_count) + 1
end

# 모드에서 회전 수 n을 꺼낸다. 회전은 n = fld(mode − 1, S)이고, 직선은 0이다.
@inline function detent_mode_turn(table::DetentTable, mode)
    if !table.wrapped
        return 0
    end
    segment_count = length(table.boundaries) - 1
    return fld(mode - 1, segment_count)
end

# 구간 번호 s와 회전 수 n을 모드 하나로 묶는다. 회전은 mode = s + S n이고, 직선은 mode = s이다 (n은 쓰지 않는다).
@inline function detent_segment_mode(table::DetentTable, segment, turn)
    if !table.wrapped
        return segment
    end
    segment_count = length(table.boundaries) - 1
    return segment + segment_count * turn
end

# 모드의 구간 안 위치 d다. 회전은 d = φ − 2π n (n은 모드의 회전 수)이고 직선은 d = φ이다.
# d는 모드 안에서 φ의 1차식이라 구간 가운데에서 반대쪽으로 뛰지 않는다.
@inline function detent_segment_position(table::DetentTable, position, mode)
    if !table.wrapped
        return position
    end
    turn = detent_mode_turn(table, mode)
    return position - 2pi * turn
end

# R에서 C로 전달하는 흐름 q = q_d(φ) + μ_v v + r_f q_pk tanh(4v/v_thr)를 조립한다.
# 소산형 q = offset + G v로 쓴다. G = ∂q/∂v = μ_v + r_f q_pk (4/v_thr)(1 − tanh²)이고,
# offset = q_d + r_f q_pk tanh + (μ_v − G) v이다. q_d는 상태의 함수라 Jacobian에 넣지 않는다.
@inline function evaluate!(residual, jacobian, component::MechanicalDetent, view, point, mode)
    table = component.table
    relative_velocity = across_difference(point, view)
    segment = detent_mode_segment(table, mode)
    segment_position = detent_segment_position(table, state(point, view, 1), mode)
    notch_flow = detent_interval_value(table, segment_position, table.intervals[segment])
    friction_factor = tanh(4 * relative_velocity / component.threshold_velocity)
    conductance = component.viscous +
        component.kinetic * (4 / component.threshold_velocity) * (1 - friction_factor^2)
    offset = notch_flow + component.kinetic * friction_factor + (component.viscous - conductance) * relative_velocity
    return evaluate_dissipator!(residual, jacobian, view, point, conductance, offset)
end

# tanh 마찰의 Newton 걸음 제한. a = 4 v/v_thr가 포화 구간 (|a| 큼)에 있으면 기울기가 점성 μ_v뿐이라 작아서,
# 마디 속도를 이 식 하나가 정할 때 Newton이 0을 건너 반대쪽 포화 구간으로 뛰고 +v와 −v 사이를 오간다.
# 0 쪽으로 가는 걸음 (a Δa < 0)은 |Δa| ≤ max(2, |a| − 1)로 줄인다. 한 걸음에 |a|를 1만 남기는 곳까지 가고,
# |a| ≤ 3이면 한계가 2다. 0에서 멀어지는 걸음은 줄이지 않는다.
# 수렴한 Newton에서는 걸음이 작아 비율이 1이라 결과를 바꾸지 않는다.
@inline function newton_step_scale(component::MechanicalDetent, view, p, step)
    old_velocity = across_difference(p, view)
    # Newton은 보정량을 빼므로 두 포트 보정량 차에 음수를 붙인다.
    change_velocity = -(node_value(step, view, 1) - node_value(step, view, 2))
    old_argument = 4 * old_velocity / component.threshold_velocity
    change_argument = 4 * change_velocity / component.threshold_velocity
    if old_argument * change_argument >= 0
        return 1.0
    end
    largest_change = max(2.0, abs(old_argument) - 1)
    if abs(change_argument) <= largest_change
        return 1.0
    end
    return largest_change / abs(change_argument)
end

@inline function state_derivatives!(dx, ::MechanicalDetent, view, point, mode)
    dx[view.states[1]] = across_difference(point, view)
    return nothing
end

# 감시 함수 g_1 = P_s − d, g_2 = d − P_{s+1}. 무한 경계는 −1 상수다.
@inline function guards!(guard_values, component::MechanicalDetent, view, point, mode)
    table = component.table
    segment = detent_mode_segment(table, mode)
    segment_position = detent_segment_position(table, state(point, view, 1), mode)
    lower_boundary = table.boundaries[segment]
    upper_boundary = table.boundaries[segment + 1]
    if isfinite(lower_boundary)
        guard_values[view.guards[1]] = lower_boundary - segment_position
    else
        guard_values[view.guards[1]] = -1.0
    end
    if isfinite(upper_boundary)
        guard_values[view.guards[2]] = segment_position - upper_boundary
    else
        guard_values[view.guards[2]] = -1.0
    end
    return nothing
end

# 감시 1 (아래 경계를 지남)은 s − 1이고 s = 1이면 (S, n − 1)이다 (회전만. 직선 s = 1의 감시 1은 상수라 오지 않는다).
# 감시 2 (위 경계를 지남)는 s + 1이고 s = S이면 (1, n + 1)이다. 직선 모드는 구간 번호뿐이라 n을 쓰지 않는다.
function next_mode(component::MechanicalDetent, mode, guard)
    table = component.table
    segment_count = length(table.boundaries) - 1
    segment = detent_mode_segment(table, mode)
    turn = detent_mode_turn(table, mode)
    if guard == 1
        if segment == 1
            segment = segment_count
            turn -= 1
        else
            segment -= 1
        end
    else
        if segment == segment_count
            segment = 1
            turn += 1
        else
            segment += 1
        end
    end
    return detent_segment_mode(table, segment, turn)
end

# 처음 모드는 φ0가 속한 구간이다. 회전은 회전 수 n = fld(φ0 + π, 2π)를 빼고 (d = φ0 − 2π n ∈ [−π, π)) 구간을 찾아
# mode = s + S n으로 묶는다. 경계 위에서 시작하면 시작 시 모드 정리가 맞춘다.
function initial_mode(component::MechanicalDetent)
    table = component.table
    segment_count = length(table.boundaries) - 1
    turn = 0
    start_position = component.initial_position
    if table.wrapped
        turn = Int(fld(component.initial_position + pi, 2pi))
        start_position = component.initial_position - 2pi * turn
    end
    segment = clamp(searchsortedlast(table.boundaries, start_position), 1, segment_count)
    return detent_segment_mode(table, segment, turn)
end
