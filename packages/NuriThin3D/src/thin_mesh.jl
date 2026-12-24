# 모델의 선과 면을 요소로 나눈다. 면의 격자는 shell_mesh.jl에 있다.

# 막대 하나를 나누는 수의 기본값. 끝의 값은 나누지 않아도 정확하고, 나누면 휜 모양과 모멘트의 분포를 본다.
const DEFAULT_BEAM_DIVISIONS = 10
# 요소 크기를 정하지 않았을 때 껍질 전체를 나누는 대략의 수
const DEFAULT_SHELL_ELEMENTS = 400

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
- `beams`, `shells`: 막대 요소와 껍질 요소.
- `members`: 이음점 사이의 막대마다 (두 끝의 점 번호).
- `edge_nodes`: 껍질의 변 (작은 점 번호, 큰 점 번호)마다 변을 따라 놓인 절점. 요소마다 가운데 절점이 있어 수가 홀수다.
- `end_nodes`: 관의 끝 (이름, `:start`나 `:stop`)마다 원둘레의 절점. 첫 절점이 마지막에 한 번 더 온다.
"""
struct ThinMesh
    coordinates_m::Vector{Point3}
    beams::Vector{BeamElement}
    shells::Vector{ShellElement}
    members::Vector{NTuple{2, Int}}
    edge_nodes::Dict{NTuple{2, Int}, Vector{Int}}
    end_nodes::Dict{Tuple{String, Symbol}, Vector{Int}}
end

"""
    thin_mesh(model; element_size_m=nothing, extra_points=Point3[]) -> ThinMesh

막대마다 $(DEFAULT_BEAM_DIVISIONS)개의 요소로 나누거나, `element_size_m`보다 길지 않게 나눈다. 핀으로 이은 막대는 나누지 않는다 (나눈 자리가 버티지 못한다).
막대의 중간에 모델의 다른 점이나 `extra_points` (결과를 잴 자리)가 놓이면 거기에 절점을 둔다.
껍질은 `element_size_m`보다 길지 않은 요소로 나눈다. 적지 않으면 껍질 전체를 약 $(DEFAULT_SHELL_ELEMENTS)개로 나눈다. 껍질의 변에 놓인 막대는 껍질의 절점을 함께 쓴다.
"""
function thin_mesh(model::ThinModel; element_size_m::Union{Nothing, Real}=nothing, extra_points=Point3[])
    if element_size_m !== nothing && element_size_m <= 0
        throw(ArgumentError("element size must be positive, got $(element_size_m)"))
    end
    coordinates = [model.points; Point3[point3(point) for point in extra_points]]
    mesh = ThinMesh(coordinates, BeamElement[], ShellElement[], NTuple{2, Int}[], Dict{NTuple{2, Int}, Vector{Int}}(), Dict{Tuple{String, Symbol}, Vector{Int}}())
    if !isempty(model.shells)
        add_shells!(mesh, model, something(element_size_m, default_shell_size(model)))
    end
    # 막대의 끝이나 받침이 있는 점. 막대의 중간에 이런 점이 있으면 거기서 막대가 이어지므로 따로따로 좌굴한다.
    joints = Set([number for beam in model.beams for line in beam.lines for number in line])
    union!(joints, [number for support in model.supports for number in support.place.points])
    union!(joints, [number for edge in keys(mesh.edge_nodes) for number in edge])
    line_points = coordinates[1:(length(model.points) + length(extra_points))]
    for (part, beam) in enumerate(model.beams), line in beam.lines
        stops = beam.pinned ? collect(line) : points_along(line_points, line)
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

# 두 점 사이를 나눈 요소를 더한다. 껍질의 변이면 그 절점을, 아니면 고르게 나눈 새 절점을 쓴다. 요소가 속한 막대는 아직 `members`에 넣지 않은 다음 번호다.
function add_beam_elements!(mesh::ThinMesh, model::ThinModel, part::Integer, line::NTuple{2, Int}, element_size_m)
    beam = model.beams[part]
    start, stop = mesh.coordinates_m[line[1]], mesh.coordinates_m[line[2]]
    length_m = norm3(sub3(stop, start))
    axes = beam_axes(start, stop, beam.up)
    if haskey(mesh.edge_nodes, minmax(line...)) && !beam.pinned
        nodes = mesh.edge_nodes[minmax(line...)]
        nodes = first(nodes) == line[1] ? nodes : reverse(nodes)
    else
        count = beam.pinned ? 1 : element_size_m === nothing ? DEFAULT_BEAM_DIVISIONS : division_count(length_m, element_size_m)
        nodes = [line[1]; length(mesh.coordinates_m) .+ (1:(count - 1)); line[2]]
        append!(mesh.coordinates_m, [add3(start, scale3(sub3(stop, start), step / count)) for step in 1:(count - 1)])
    end
    member = length(mesh.members) + 1
    for (first_node, last_node) in zip(nodes[1:(end - 1)], nodes[2:end])
        piece_m = norm3(sub3(mesh.coordinates_m[last_node], mesh.coordinates_m[first_node]))
        push!(mesh.beams, BeamElement((first_node, last_node), part, member, piece_m, axes))
    end
    return mesh
end

division_count(length_m::Real, element_size_m::Real) = max(1, ceil(Int, length_m / element_size_m * (1 - 1e-9)))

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
