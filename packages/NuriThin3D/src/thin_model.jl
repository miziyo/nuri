# 두께 없는 선과 면으로 그린 얇은 부품의 모델: 점, 막대, 껍질, 받침, 하중.

"""
    BeamPart(name, lines, section, material; up=nothing, pinned=false)

단면과 재료가 같은 막대의 묶음. `lines`는 막대마다 두 끝의 점 번호 (`ThinModel`의 `points`)다.
`up`은 단면의 세로 방향이다 (`beam_axes`). `pinned`가 참이면 두 끝이 핀이라 당기거나 미는 힘만 버틴다 (트러스).
"""
struct BeamPart
    name::String
    lines::Vector{NTuple{2, Int}}
    section::BeamSection
    material::LinearElastic
    up::Union{Nothing, Point3}
    pinned::Bool
end

function BeamPart(name::AbstractString, lines, section::BeamSection, material::LinearElastic; up=nothing, pinned::Bool=false)
    pairs = [(Int(line[1]), Int(line[2])) for line in lines]
    if isempty(pairs)
        throw(ArgumentError("beam $(name) needs at least one line"))
    end
    return BeamPart(name, pairs, section, material, up === nothing ? nothing : point3(up), pinned)
end

"""
    CylinderFace(start_m, stop_m, radius_m)

두 끝의 가운데 점과 반지름으로 정한 원통 (막히지 않은 관). 법선은 바깥쪽이다.
"""
struct CylinderFace
    start_m::Point3
    stop_m::Point3
    radius_m::Float64
end

function CylinderFace(start_m, stop_m, radius_m::Real)
    if radius_m <= 0 || norm3(sub3(point3(stop_m), point3(start_m))) <= 0
        throw(ArgumentError("a cylinder needs two different ends and a positive radius"))
    end
    return CylinderFace(point3(start_m), point3(stop_m), Float64(radius_m))
end

"""
    ShellPart(name, shape, layers)
    ShellPart(name, shape, thickness_m, material)

층과 재료가 같은 껍질. `shape`는 네 점 번호의 목록 (사각형마다 하나) 또는 `CylinderFace`다. 적은 면이 두께의 가운데다.
사각형의 법선은 점을 도는 차례의 오른손 방향이다. `layers`의 첫 층이 법선 쪽에 있다.
"""
struct ShellPart
    name::String
    shape::Union{Vector{NTuple{4, Int}}, CylinderFace}
    layers::Vector{ShellLayer}
end

function ShellPart(name::AbstractString, faces::AbstractVector, layers::Vector{ShellLayer})
    wrong = findfirst(face -> length(face) != 4 || !allunique(face), faces)
    if isempty(faces) || wrong !== nothing
        throw(ArgumentError("each face of shell $(name) needs four different points; split other shapes into quadrilaterals that share edges"))
    end
    return ShellPart(String(name), [Tuple(Int.(face)) for face in faces], layers)
end

ShellPart(name::AbstractString, shape, thickness_m::Real, material::LinearElastic) = ShellPart(name, shape, [ShellLayer(thickness_m, material)])

"""
    ThinPlace(; points=[], edges=[], surfaces=[], ends=[])

받치거나 힘을 줄 자리: 점 번호, 껍질의 변 (두 점 번호), 껍질의 이름, 관의 끝 (`("이름", :start)`이나 `("이름", :stop)`). 한 가지만 적는다.
"""
struct ThinPlace
    points::Vector{Int}
    edges::Vector{NTuple{2, Int}}
    surfaces::Vector{String}
    ends::Vector{Tuple{String, Symbol}}
end

function ThinPlace(; points=Int[], edges=[], surfaces=String[], ends=[])
    place = ThinPlace(collect(Int, points), [minmax(Int(edge[1]), Int(edge[2])) for edge in edges], collect(String, surfaces),
                      Tuple{String, Symbol}[(String(name), Symbol(side)) for (name, side) in ends])
    if count(!isempty, (place.points, place.edges, place.surfaces, place.ends)) != 1
        throw(ArgumentError("a support or a load needs exactly one of points, edges, surfaces and ends"))
    end
    return place
end

thin_place(place::ThinPlace) = place
thin_place(points::AbstractVector) = ThinPlace(; points=points)

"""
    ThinSupport(place, displacements)

자리의 자유도를 정한 값으로 묶는다. `place`는 `ThinPlace`나 점 번호의 목록이다. `displacements`는 (u_x, u_y, u_z, θ_x, θ_y, θ_z)이고 (m, rad) 묶지 않을 자리는 `nothing`이다.
"""
struct ThinSupport
    place::ThinPlace
    displacements::NTuple{6, Union{Nothing, Float64}}
end

const CLAMPED = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
ThinSupport(place::Union{ThinPlace, AbstractVector}) = ThinSupport(thin_place(place), CLAMPED)
ThinSupport(points::AbstractVector, displacements) = ThinSupport(thin_place(points), displacements)

"""
    ThinLoad(place, force_n; torque_n_m=(0, 0, 0))

자리에 나눠 주는 전체 힘 (N)과 모멘트 (N·m). 점들에는 똑같이, 변과 관의 끝에는 길이에 고르게, 껍질에는 넓이에 고르게 나눈다.
"""
struct ThinLoad
    place::ThinPlace
    force_n::Point3
    torque_n_m::Point3
end

ThinLoad(place, force_n; torque_n_m=(0.0, 0.0, 0.0)) = ThinLoad(thin_place(place), point3(force_n), point3(torque_n_m))

"""
    ShellPressure(shell, pressure_pa)

이름이 `shell`인 껍질을 법선의 반대 방향으로 미는 압력 (Pa). 음수면 법선 쪽으로 민다.
"""
struct ShellPressure
    shell::String
    pressure_pa::Float64
end

"""
    ShellContact(first, second)

이름이 `first`와 `second`인 두 껍질이 서로 밀 수만 있다. 틈은 두 가운데 면의 거리에서 두께의 절반씩을 뺀 값이다.
마찰은 없다. 닿을 자리는 변형하기 전의 모양에서 정하므로, 옆으로 많이 미끄러지는 접촉에는 맞지 않는다.
"""
struct ShellContact
    first::String
    second::String
end

"""
    BeamLoad(beam, force_per_length_n_m)

이름이 `beam`인 막대의 묶음에 길이마다 고르게 주는 힘 (전체 좌표, N/m).
"""
struct BeamLoad
    beam::String
    force_per_length_n_m::Point3
end

"""
    ThinModel(points; beams=[], shells=[], supports=[], loads=[], beam_loads=[], pressures=[], contacts=[], gravity_m_s2=(0, 0, 0))

막대와 껍질의 모델. `points`는 점의 좌표 (m)다. 막대와 껍질은 점과 변을 함께 쓸 때 이어진다.
"""
struct ThinModel
    points::Vector{Point3}
    beams::Vector{BeamPart}
    shells::Vector{ShellPart}
    supports::Vector{ThinSupport}
    loads::Vector{ThinLoad}
    beam_loads::Vector{BeamLoad}
    pressures::Vector{ShellPressure}
    contacts::Vector{ShellContact}
    gravity_m_s2::Point3
end

function ThinModel(points; beams=BeamPart[], shells=ShellPart[], supports=ThinSupport[], loads=ThinLoad[], beam_loads=BeamLoad[],
                   pressures=ShellPressure[], contacts=ShellContact[], gravity_m_s2=(0.0, 0.0, 0.0))
    model = ThinModel(Point3[point3(point) for point in points], collect(BeamPart, beams), collect(ShellPart, shells), collect(ThinSupport, supports),
                      collect(ThinLoad, loads), collect(BeamLoad, beam_loads), collect(ShellPressure, pressures), collect(ShellContact, contacts), point3(gravity_m_s2))
    check_model(model)
    return model
end

function check_model(model::ThinModel)
    if isempty(model.beams) && isempty(model.shells)
        throw(ArgumentError("the model needs at least one beam or shell"))
    end
    names = [part.name for part in [model.beams; model.shells]]
    if !allunique(names)
        throw(ArgumentError("beam and shell names must differ, got $(names)"))
    end
    for beam in model.beams, line in beam.lines
        check_point_numbers(model, line, "beam $(beam.name)")
        if norm3(sub3(model.points[line[2]], model.points[line[1]])) <= 0
            throw(ArgumentError("beam $(beam.name) joins points $(line[1]) and $(line[2]), which are at the same place"))
        end
    end
    for shell in model.shells
        if shell.shape isa Vector
            foreach(face -> check_point_numbers(model, face, "shell $(shell.name)"), shell.shape)
            foreach(face -> check_face_area(model, face, shell.name), shell.shape)
        end
    end
    foreach(support -> check_place(model, support.place, "a support"), model.supports)
    foreach(load -> check_place(model, load.place, "a load"), model.loads)
    foreach(load -> check_name(load.beam, model.beams, "beam"), model.beam_loads)
    foreach(load -> check_name(load.shell, model.shells, "shell"), model.pressures)
    for contact in model.contacts
        check_name(contact.first, model.shells, "shell"; owner="a contact")
        check_name(contact.second, model.shells, "shell"; owner="a contact")
        if contact.first == contact.second
            throw(ArgumentError("a contact needs two different shells, got $(repr(contact.first)) twice"))
        end
    end
    if norm3(model.gravity_m_s2) > 0
        light = [[beam.name for beam in model.beams if beam.material.density_kg_m3 <= 0];
                 [shell.name for shell in model.shells if any(layer -> layer.material.density_kg_m3 <= 0, shell.layers)]]
        if !isempty(light)
            throw(ArgumentError("gravity needs the density of $(join(light, ", "))"))
        end
    end
    return nothing
end

# 점의 차례가 엇갈리면 (나비 모양) 두 대각선이 나란해져 넓이가 없다.
function check_face_area(model::ThinModel, face::NTuple{4, Int}, name::AbstractString)
    a, b, c, d = (model.points[number] for number in face)
    first_diagonal, second_diagonal = sub3(c, a), sub3(d, b)
    if norm3(cross3(first_diagonal, second_diagonal)) <= 1e-9 * max(norm3(first_diagonal), norm3(second_diagonal))^2
        throw(ArgumentError("the face $(face) of shell $(name) has no area; list its four points in order around it"))
    end
    return nothing
end

function check_name(name::AbstractString, parts, kind::AbstractString; owner::AbstractString="a load")
    names = [part.name for part in parts]
    if name ∉ names
        throw(ArgumentError("$(owner) names $(kind) $(repr(name)); the $(kind)s are $(join(names, ", "))"))
    end
    return nothing
end

function check_place(model::ThinModel, place::ThinPlace, owner::AbstractString)
    check_point_numbers(model, place.points, owner)
    foreach(edge -> check_point_numbers(model, edge, owner), place.edges)
    names = [shell.name for shell in model.shells]
    tubes = [shell.name for shell in model.shells if shell.shape isa CylinderFace]
    for name in place.surfaces
        if name ∉ names
            throw(ArgumentError("$(owner) names shell $(repr(name)); the shells are $(join(names, ", "))"))
        end
    end
    for (name, side) in place.ends
        if name ∉ tubes || side ∉ (:start, :stop)
            throw(ArgumentError("$(owner) names the end $(name).$(side); use start or stop of a cylinder ($(join(tubes, ", ")))"))
        end
    end
    return nothing
end

function check_point_numbers(model::ThinModel, numbers, owner)
    wrong = findfirst(number -> number < 1 || number > length(model.points), collect(numbers))
    if wrong !== nothing
        throw(ArgumentError("$(owner) uses point $(collect(numbers)[wrong]); the points are 1 to $(length(model.points))"))
    end
    return nothing
end
