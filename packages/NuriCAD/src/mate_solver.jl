# 맞춤을 풀어 부품의 자리를 정한다. 형상 엔진을 쓰지 않는다.

"""
    MateFace(point_mm, direction)

맞춤에 쓰는 면. 평면이면 면 위의 점과 바깥 법선, 둥근 면이면 축 위의 점과 축의 방향 (단위 벡터)이다.
"""
struct MateFace
    point_mm::Vector{Float64}
    direction::Vector{Float64}
end

"""
    PartPose(turn, shift_mm)

부품의 자리: x ↦ `turn` x + `shift_mm`. `turn`은 회전 행렬이다.
"""
struct PartPose
    turn::Matrix{Float64}
    shift_mm::Vector{Float64}
end

const STILL = PartPose(Matrix{Float64}(I, 3, 3), zeros(3))

placed_point(pose::PartPose, point_mm) = pose.turn * point_mm + pose.shift_mm
placed(pose::PartPose, face::MateFace) = MateFace(placed_point(pose, face.point_mm), pose.turn * face.direction)

# inner로 옮긴 다음 outer로 옮기는 자리: x ↦ R₂ (R₁ x + s₁) + s₂
joined_pose(outer::PartPose, inner::PartPose) = PartPose(outer.turn * inner.turn, placed_point(outer, inner.shift_mm))

"""
    MatePart(id, is_fixed, center_mm, size_mm, start)

푸는 부품. `center_mm`과 `size_mm`은 부품 좌표에서 본 상자의 가운데와 반지름 (대각선의 반), `start`는 처음 자리다.
"""
struct MatePart
    id::String
    is_fixed::Bool
    center_mm::Vector{Float64}
    size_mm::Float64
    start::PartPose
end

"""
    MateEquation(id, type, parts, faces, distance_mm, angle_deg)

부품 두 개 (번호)의 면 사이의 조건. `faces`는 부품 좌표로 적은 `MateFace` 두 개다.
"""
struct MateEquation
    id::String
    type::String
    parts::NTuple{2, Int}
    faces::NTuple{2, MateFace}
    distance_mm::Float64
    angle_deg::Float64
end

# 맞은 것으로 보는 어긋남 (mm). 다른 CAD가 쓴 STEP의 반올림보다 크고, 해석에서 보는 틈보다 작다.
const MATE_TOLERANCE_MM = 1e-5
# 이만큼 맞으면 더 풀지 않는다 (부품 크기에 대한 비).
const MATE_GOAL = 1e-13
# 이보다 작은 특잇값 (가장 큰 것에 대한 비)의 방향은 움직여도 맞춤이 바뀌지 않는다고 본다.
const LOOSE_SINGULAR_VALUE = 1e-6

skew(v) = [0.0 -v[3] v[2]; v[3] 0.0 -v[1]; -v[2] v[1] 0.0]

# 회전 벡터 w (rad)만큼 도는 행렬: exp([w]×) = I + sin θ [e]× + (1 − cos θ) [e]×², θ = |w|, e = w / θ
function turn_matrix(w)
    angle = norm(w)
    if angle == 0
        return Matrix{Float64}(I, 3, 3)
    end
    cross_axis = skew(w / angle)
    return I + sin(angle) * cross_axis + (1 - cos(angle)) * cross_axis^2
end

function start_pose(at_mm, turn_deg)
    turns = [turn_matrix(deg2rad(turn_deg[axis]) * [Float64(axis == other) for other in 1:3]) for axis in 1:3]
    return PartPose(turns[3] * turns[2] * turns[1], collect(at_mm))
end

"""
    mate_residual(mate, first, second, size_mm) -> (residual, derivatives)

놓인 두 면의 어긋남 (mm)과, 그것을 (p₁, n₁, p₂, n₂)로 미분한 행렬 네 개. S = `size_mm`, d = p₂ − p₁이다.

- 맞대기: S (n₁ + n₂) = 0, n₁·d = 거리.
- 나란히: S (n₁ − n₂) = 0, n₁·d = 거리.
- 축 맞추기: S (n₁ × n₂) = 0, n₁ × d = 0.
- 각도 θ: S (n₁·n₂ − cos θ) / sin θ = 0. θ가 0도나 180도이면 S (n₁ ∓ n₂) = 0.
"""
function mate_residual(mate::MateEquation, first::MateFace, second::MateFace, size_mm::Real)
    n1, n2 = first.direction, second.direction
    d = second.point_mm - first.point_mm
    unit = Matrix{Float64}(I, 3, 3)
    none = zeros(3, 3)
    if mate.type == "coaxial"
        residual = [size_mm * cross(n1, n2); cross(n1, d)]
        return residual, ([none; -skew(n1)], [-size_mm * skew(n2); -skew(d)], [none; skew(n1)], [size_mm * skew(n1); none])
    elseif mate.type == "angle" && 0 < mate.angle_deg < 180
        scale = size_mm / sind(mate.angle_deg)
        return [scale * (dot(n1, n2) - cosd(mate.angle_deg))], (zeros(1, 3), scale * n2', zeros(1, 3), scale * n1')
    end
    faces_away = mate.type == "contact" || (mate.type == "angle" && mate.angle_deg == 180)
    sign = faces_away ? 1.0 : -1.0
    residual = size_mm * (n1 + sign * n2)
    derivatives = (none, size_mm * unit, none, sign * size_mm * unit)
    if mate.type == "angle"
        return residual, derivatives
    end
    rows = (-n1', d', n1', zeros(1, 3))
    return [residual; dot(n1, d) - mate.distance_mm], map(vcat, derivatives, rows)
end

# 모든 맞춤의 어긋남과, 부품의 작은 움직임으로 미분한 행렬.
# 부품마다 변수는 여섯 개다: 가운데의 이동 v (mm)와 회전 w에 부품의 크기를 곱한 것 (mm). 그래서 이동과 회전을 같은 자로 잰다.
function mate_system(parts, mates, poses, columns, size_mm)
    residuals = Vector{Float64}[]
    blocks = Matrix{Float64}[]
    for mate in mates
        faces = [placed(poses[part], face) for (part, face) in zip(mate.parts, mate.faces)]
        residual, derivatives = mate_residual(mate, faces[1], faces[2], size_mm)
        block = zeros(length(residual), 6 * maximum(columns; init=0))
        for side in 1:2
            part = mate.parts[side]
            if columns[part] == 0
                continue
            end
            arm = faces[side].point_mm - (poses[part].turn * parts[part].center_mm + poses[part].shift_mm)
            by_point, by_direction = derivatives[2side - 1], derivatives[2side]
            first_column = 6 * (columns[part] - 1)
            block[:, first_column .+ (1:3)] = by_point
            block[:, first_column .+ (4:6)] = -(by_point * skew(arm) + by_direction * skew(faces[side].direction)) / parts[part].size_mm
        end
        push!(residuals, residual)
        push!(blocks, block)
    end
    return reduce(vcat, residuals; init=Float64[]), reduce(vcat, blocks; init=zeros(0, 6 * maximum(columns; init=0)))
end

# 부품 가운데를 중심으로 돌리고 옮긴다.
function moved_pose(part::MatePart, pose::PartPose, move, turn)
    center = pose.turn * part.center_mm + pose.shift_mm
    new_turn = turn * pose.turn
    return PartPose(new_turn, center + move - new_turn * part.center_mm)
end

function moved_poses(parts, poses, columns, step)
    return map(eachindex(parts)) do index
        if columns[index] == 0
            return poses[index]
        end
        change = step[(6 * columns[index] - 5):(6 * columns[index])]
        return moved_pose(parts[index], poses[index], change[1:3], turn_matrix(change[4:6] / parts[index].size_mm))
    end
end

"""
    closest_fit(parts, mates, poses) -> (poses, error_mm)

지금 자리에서 시작해 맞춤을 푼다 (Levenberg–Marquardt). 걸음마다 δ = Σᵢ sᵢ (uᵢ·(−r)) / (sᵢ² + μ) vᵢ이다 (J = Σ sᵢ uᵢ vᵢᵀ).
sᵢ ≈ 0인 방향으로는 움직이지 않으므로, 맞춤이 정하지 않는 자리는 그대로 남는다. `error_mm`은 가장 큰 어긋남이다.
"""
function closest_fit(parts, mates, poses)
    columns = zeros(Int, length(parts))
    for index in eachindex(parts)
        if !parts[index].is_fixed && any(mate -> index in mate.parts, mates)
            columns[index] = maximum(columns) + 1
        end
    end
    size_mm = maximum(part -> part.size_mm, parts)
    residual, jacobian = mate_system(parts, mates, poses, columns, size_mm)
    damping = 1.0
    for _ in 1:200
        if maximum(columns) == 0 || maximum(abs, residual; init=0.0) <= MATE_GOAL * size_mm
            break
        end
        factors = svd(jacobian)
        kept = factors.S .> LOOSE_SINGULAR_VALUE * max(factors.S[1], floatmin())
        shift = damping * (norm(residual) / size_mm)^2
        weights = [keep ? s / (s^2 + shift) : 0.0 for (s, keep) in zip(factors.S, kept)]
        step = -factors.V * (weights .* (factors.U' * residual))
        next_poses = moved_poses(parts, poses, columns, step)
        next_residual, next_jacobian = mate_system(parts, mates, next_poses, columns, size_mm)
        if norm(next_residual) < norm(residual)
            poses, residual, jacobian = next_poses, next_residual, next_jacobian
            damping = max(damping / 10, 1e-6)
        else
            damping *= 10
            if damping > 1e12 || norm(step) <= MATE_GOAL * size_mm
                break
            end
        end
    end
    return poses, maximum(abs, residual; init=0.0)
end

# 정육면체를 제자리로 돌리는 회전 가운데 가만히 두는 것을 뺀 23개. 조금 도는 것부터 적는다.
# 두 면이 정확히 반대로 서 있으면 어느 쪽으로 돌지 정할 수 없어서, 이만큼 돌려 놓고 다시 푼다.
function restart_turns()
    turns = Matrix{Float64}[]
    for x in -1:1, y in -1:1, z in -1:1
        axis = [x, y, z]
        count_used = count(!=(0), axis)
        angles = count_used == 1 ? (90, 180) : count_used == 2 ? (180,) : count_used == 3 ? (120,) : ()
        for angle in angles
            turn = round.(turn_matrix(deg2rad(angle) * axis / norm(axis)))
            if turn ∉ turns
                push!(turns, turn)
            end
        end
    end
    return sort!(turns; by=turn -> -tr(turn), alg=MergeSort)
end

const RESTART_TURNS = restart_turns()

# 맞춤을 푼 자리. 지금 자리에서 풀리지 않으면 마지막 맞춤의 부품을 돌려 놓고 다시 풀고, 그래도 안 되면 nothing이다.
function fitted_poses(parts, mates, poses)
    found, error_mm = closest_fit(parts, mates, poses)
    if error_mm <= MATE_TOLERANCE_MM
        return found
    end
    for index in reverse(mates[end].parts), turn in RESTART_TURNS
        if parts[index].is_fixed
            continue
        end
        turned = copy(poses)
        turned[index] = moved_pose(parts[index], poses[index], zeros(3), turn)
        found, error_mm = closest_fit(parts, mates, turned)
        if error_mm <= MATE_TOLERANCE_MM
            return found
        end
    end
    return nothing
end

"""
    solve_mates(parts, mates) -> (poses, freedoms)

맞춤을 적힌 차례로 하나씩 더하며 푼다. `freedoms[i]`는 부품 i가 아직 움직일 수 있는 방향의 수 (0~6)다.
맞춤 k를 앞의 맞춤과 함께 지킬 수 없으면 `mate_conflict` 오류를 던지고, 어느 맞춤과 어긋나는지 적는다.
"""
function solve_mates(parts, mates)
    poses = [part.start for part in parts]
    for count in eachindex(mates)
        found = fitted_poses(parts, mates[1:count], poses)
        if found === nothing
            throw(mate_conflict_error(parts, mates[1:count], poses))
        end
        poses = found
    end
    return poses, part_freedoms(parts, mates, poses)
end

# 하나를 뺐을 때 풀리면, 그 맞춤이 새 맞춤과 어긋난다.
function mate_conflict_error(parts, mates, poses)
    added = mates[end]
    against = [mates[index].id for index in 1:(length(mates) - 1)
               if fitted_poses(parts, mates[[1:(index - 1); (index + 1):end]], poses) !== nothing]
    if all(index -> parts[index].is_fixed, added.parts)
        message = "both parts are fixed and the faces do not fit"
    elseif isempty(against)
        message = "this mate does not fit together with the mates before it"
    else
        message = "this mate does not fit together with $(join(against, ", "))"
    end
    return ModelError("mate_conflict", message; where="mate.$(added.id)", hint="Change or switch off one of these mates.")
end

# 맞춤을 지키며 움직이는 방향은 J의 영공간이다. 부품의 여섯 행만 본 영공간의 차원이 그 부품의 남은 움직임이다.
function part_freedoms(parts, mates, poses)
    columns = zeros(Int, length(parts))
    free = findall(part -> !part.is_fixed, parts)
    columns[free] = eachindex(free)
    if isempty(free)
        return zeros(Int, length(parts))
    end
    _, jacobian = mate_system(parts, mates, poses, columns, maximum(part -> part.size_mm, parts))
    loose = isempty(jacobian) ? Matrix{Float64}(I, 6 * length(free), 6 * length(free)) : nullspace(jacobian; rtol=LOOSE_SINGULAR_VALUE)
    return [column == 0 ? 0 : rank(loose[(6column - 5):(6column), :]; rtol=0.0, atol=LOOSE_SINGULAR_VALUE) for column in columns]
end
