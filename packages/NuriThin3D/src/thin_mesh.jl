# 모델의 선을 요소로 나눈다.

# 막대 하나를 나누는 수의 기본값. 끝의 값은 나누지 않아도 정확하고, 나누면 휜 모양과 모멘트의 분포를 본다.
const DEFAULT_BEAM_DIVISIONS = 10

"""
    BeamElement

막대 요소. `nodes`는 두 절점, `part`는 `BeamPart`의 번호, `member`는 이음점 사이의 막대 (`ThinMesh`의 `members`)의 번호,
`length_m`는 길이, `axes`는 막대의 축 (`beam_axes`)이다.
"""
struct BeamElement
    nodes::NTuple{2, Int}
    part::Int
    member::Int
    length_m::Float64
    axes::Matrix{Float64}
end

"""
    ThinMesh

- `coordinates_m`: 절점의 좌표. 모델의 점이 같은 번호로 앞에 오고, `extra_points`가 그 뒤에 온다.
- `beams`: 막대 요소.
- `members`: 이음점 사이의 막대마다 (두 끝의 점 번호).
"""
struct ThinMesh
    coordinates_m::Vector{Point3}
    beams::Vector{BeamElement}
    members::Vector{NTuple{2, Int}}
end

"""
    thin_mesh(model; element_size_m=nothing, extra_points=Point3[]) -> ThinMesh

막대마다 $(DEFAULT_BEAM_DIVISIONS)개의 요소로 나누거나, `element_size_m`보다 길지 않게 나눈다. 핀으로 이은 막대는 나누지 않는다 (나눈 자리가 버티지 못한다).
막대의 중간에 모델의 다른 점이나 `extra_points` (결과를 잴 자리)가 놓이면 거기에 절점을 둔다.
"""
function thin_mesh(model::ThinModel; element_size_m::Union{Nothing, Real}=nothing, extra_points=Point3[])
    if element_size_m !== nothing && element_size_m <= 0
        throw(ArgumentError("element size must be positive, got $(element_size_m)"))
    end
    coordinates = [model.points; Point3[point3(point) for point in extra_points]]
    # 막대의 끝이나 받침이 있는 점. 막대의 중간에 이런 점이 있으면 거기서 막대가 이어지므로 따로따로 좌굴한다.
    joints = Set([number for beam in model.beams for line in beam.lines for number in line])
    union!(joints, [number for support in model.supports for number in support.points])
    mesh = ThinMesh(coordinates, BeamElement[], NTuple{2, Int}[])
    for (part, beam) in enumerate(model.beams), line in beam.lines
        stops = beam.pinned ? collect(line) : points_along(coordinates, line)
        member_start = first(stops)
        for (first_point, last_point) in zip(stops[1:(end - 1)], stops[2:end])
            add_beam_elements!(mesh, model, part, (first_point, last_point), element_size_m)
            if last_point in joints
                push!(mesh.members, (member_start, last_point))
                member_start = last_point
            end
        end
    end
    return mesh
end

# 두 점 사이를 고르게 나눈 요소를 더한다. 요소가 속한 막대는 아직 `members`에 넣지 않은 다음 번호다.
function add_beam_elements!(mesh::ThinMesh, model::ThinModel, part::Integer, line::NTuple{2, Int}, element_size_m)
    beam = model.beams[part]
    start, stop = mesh.coordinates_m[line[1]], mesh.coordinates_m[line[2]]
    length_m = norm3(sub3(stop, start))
    if beam.pinned
        count = 1
    elseif element_size_m === nothing
        count = DEFAULT_BEAM_DIVISIONS
    else
        count = ceil(Int, length_m / element_size_m * (1 - 1e-9))
    end
    axes = beam_axes(start, stop, beam.up)
    nodes = [line[1]; length(mesh.coordinates_m) .+ (1:(count - 1)); line[2]]
    append!(mesh.coordinates_m, [add3(start, scale3(sub3(stop, start), step / count)) for step in 1:(count - 1)])
    member = length(mesh.members) + 1
    append!(mesh.beams, [BeamElement((nodes[step], nodes[step + 1]), part, member, length_m / count, axes) for step in 1:count])
    return mesh
end

# 선의 두 끝과 그 사이에 놓인 점 (선을 따라 차례로)
function points_along(points::Vector{Point3}, line::NTuple{2, Int})
    start, along = points[line[1]], sub3(points[line[2]], points[line[1]])
    squared = dot3(along, along)
    places = Tuple{Float64, Int}[]
    for (number, point) in enumerate(points)
        share = dot3(sub3(point, start), along) / squared
        distance = norm3(sub3(point, add3(start, scale3(along, share))))
        if number ∉ line && 1e-9 < share < 1 - 1e-9 && distance <= 1e-6 * sqrt(squared)
            push!(places, (share, number))
        end
    end
    return [line[1]; last.(sort(places)); line[2]]
end
