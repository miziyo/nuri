# 두께 없는 선으로 그린 뼈대의 모델: 점, 막대, 받침, 하중.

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
    PointSupport(points, displacements)

점의 자유도를 정한 값으로 묶는다. `displacements`는 (u_x, u_y, u_z, θ_x, θ_y, θ_z)이고 (m, rad) 묶지 않을 자리는 `nothing`이다.
"""
struct PointSupport
    points::Vector{Int}
    displacements::NTuple{6, Union{Nothing, Float64}}
end

const CLAMPED = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
PointSupport(points) = PointSupport(points, CLAMPED)

"""
    PointLoad(points, force_n; torque_n_m=(0, 0, 0))

전체 힘 (N)과 모멘트 (N·m)를 적은 점들에 똑같이 나눠 준다.
"""
struct PointLoad
    points::Vector{Int}
    force_n::Point3
    torque_n_m::Point3
end

PointLoad(points, force_n; torque_n_m=(0.0, 0.0, 0.0)) = PointLoad(points, point3(force_n), point3(torque_n_m))

"""
    BeamLoad(beam, force_per_length_n_m)

이름이 `beam`인 막대의 묶음에 길이마다 고르게 주는 힘 (전체 좌표, N/m).
"""
struct BeamLoad
    beam::String
    force_per_length_n_m::Point3
end

"""
    ThinModel(points; beams, supports, point_loads=[], beam_loads=[], gravity_m_s2=(0, 0, 0))

뼈대의 모델. `points`는 점의 좌표 (m)다. 막대는 끝의 점을 함께 쓸 때 이어진다.
"""
struct ThinModel
    points::Vector{Point3}
    beams::Vector{BeamPart}
    supports::Vector{PointSupport}
    point_loads::Vector{PointLoad}
    beam_loads::Vector{BeamLoad}
    gravity_m_s2::Point3
end

function ThinModel(points; beams, supports=PointSupport[], point_loads=PointLoad[], beam_loads=BeamLoad[], gravity_m_s2=(0.0, 0.0, 0.0))
    places = Point3[point3(point) for point in points]
    model = ThinModel(places, collect(BeamPart, beams), collect(PointSupport, supports), collect(PointLoad, point_loads),
                      collect(BeamLoad, beam_loads), point3(gravity_m_s2))
    check_model(model)
    return model
end

function check_model(model::ThinModel)
    if isempty(model.beams)
        throw(ArgumentError("the model needs at least one beam"))
    end
    names = [beam.name for beam in model.beams]
    if !allunique(names)
        throw(ArgumentError("beam names must differ, got $(names)"))
    end
    for beam in model.beams, line in beam.lines
        check_point_numbers(model, line, "beam $(beam.name)")
        if norm3(sub3(model.points[line[2]], model.points[line[1]])) <= 0
            throw(ArgumentError("beam $(beam.name) joins points $(line[1]) and $(line[2]), which are at the same place"))
        end
    end
    foreach(support -> check_point_numbers(model, support.points, "a support"), model.supports)
    foreach(load -> check_point_numbers(model, load.points, "a load"), model.point_loads)
    for load in model.beam_loads
        if load.beam ∉ names
            throw(ArgumentError("a load names beam $(repr(load.beam)); the beams are $(join(names, ", "))"))
        end
    end
    if norm3(model.gravity_m_s2) > 0
        light = findfirst(beam -> beam.material.density_kg_m3 <= 0, model.beams)
        if light !== nothing
            throw(ArgumentError("gravity needs the density of beam $(model.beams[light].name)"))
        end
    end
    return nothing
end

function check_point_numbers(model::ThinModel, numbers, owner)
    if isempty(numbers)
        throw(ArgumentError("$(owner) needs at least one point"))
    end
    wrong = findfirst(number -> number < 1 || number > length(model.points), collect(numbers))
    if wrong !== nothing
        throw(ArgumentError("$(owner) uses point $(collect(numbers)[wrong]); the points are 1 to $(length(model.points))"))
    end
    return nothing
end
