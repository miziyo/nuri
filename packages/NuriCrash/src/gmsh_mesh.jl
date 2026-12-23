# STEP 부품의 격자를 바깥 프로그램 Gmsh로 만든다. Gmsh (GPL)는 저장소에 없고 사용자가 설치한다.
# Nuri는 STEP 파일과 요소 크기를 넘기고, Gmsh가 쓴 격자 파일 (MSH 2.2)만 읽는다.

const GMSH_VARIABLE = "NURI_GMSH_PATH"

"""
    find_gmsh(path=nothing) -> String

Gmsh 실행 파일을 찾는다. `path`, 환경 변수 `NURI_GMSH_PATH`, 시스템의 `gmsh` 순서로 본다.
없으면 설치 방법을 담은 `ArgumentError`를 던진다.
"""
function find_gmsh(path=nothing)
    requested = path === nothing ? get(ENV, GMSH_VARIABLE, "") : String(path)
    guide = "Install Gmsh yourself (Linux: `apt install gmsh`, others: https://gmsh.info), " *
            "then put it on PATH or set $(GMSH_VARIABLE) to the executable. See docs/crash.md."
    if !isempty(requested)
        if !isfile(requested)
            throw(ArgumentError("Gmsh was not found at $(repr(requested)). $(guide)"))
        end
        return abspath(requested)
    end
    found = Sys.which("gmsh")
    if found === nothing
        throw(ArgumentError("Gmsh was not found. $(guide)"))
    end
    return found
end

# Gmsh가 쓴 격자: 절점 (파일 단위 mm를 m로 바꿈)과, 요소마다 (형식, CAD 면이나 입체의 번호, 절점들)
struct GmshElements
    nodes_m::Matrix{Float64}
    kinds::Vector{Int}
    entities::Vector{Int}
    corners::Vector{Vector{Int}}
end

const GMSH_TRIANGLE = 2
const GMSH_QUAD = 3
const GMSH_TETRA10 = 11
const GMSH_TRIANGLE6 = 9

"""
    read_gmsh_mesh(path) -> GmshElements

Gmsh의 글자 형식 MSH 2.2를 읽는다. 절점은 새로 1부터 번호를 매기고, 좌표는 x_m = x_mm / 1000이다.
"""
function read_gmsh_mesh(path::AbstractString)
    lines = readlines(path)
    node_start = findfirst(==("\$Nodes"), lines)
    element_start = findfirst(==("\$Elements"), lines)
    if node_start === nothing || element_start === nothing
        throw(ErrorException("Gmsh wrote no mesh in $(path)"))
    end
    node_total = parse(Int, lines[node_start + 1])
    nodes_m = zeros(3, node_total)
    new_number = Dict{Int, Int}()
    for position in 1:node_total
        fields = split(lines[node_start + 1 + position])
        new_number[parse(Int, fields[1])] = position
        for axis in 1:3
            nodes_m[axis, position] = parse(Float64, fields[axis + 1]) / MM_PER_M
        end
    end
    kinds = Int[]
    entities = Int[]
    corners = Vector{Int}[]
    for position in 1:parse(Int, lines[element_start + 1])
        fields = parse.(Int, split(lines[element_start + 1 + position]))
        kind = fields[2]
        tag_total = fields[3]
        push!(kinds, kind)
        push!(entities, tag_total >= 2 ? fields[5] : 0)
        push!(corners, [new_number[node] for node in fields[4 + tag_total:end]])
    end
    return GmshElements(nodes_m, kinds, entities, corners)
end

# Gmsh를 켜서 STEP 파일의 `solid`번째 입체 (모두 `solid_total`개)의 격자를 만든다. dimension 2: 모든 면의 사각형 위주 격자, 3: 절점 10개 사면체.
function run_gmsh(gmsh::AbstractString, step_path::AbstractString, element_size_m::Real, dimension::Integer,
                  folder::AbstractString; solid::Integer=1, solid_total::Integer=1)
    source = abspath(step_path)
    if !isfile(source)
        throw(ArgumentError("STEP file not found: $(step_path)"))
    end
    # 경로의 특수 문자가 Gmsh 명령 글에 들지 않게, 파일을 정한 이름으로 복사한다.
    cp(source, joinpath(folder, "part.step"); force=true)
    size_mm = element_size_m * MM_PER_M
    script = ["SetFactory(\"OpenCASCADE\");", "Geometry.OCCTargetUnit = \"MM\";", "Merge \"part.step\";",
              "Mesh.MeshSizeMax = $(size_mm);", "Mesh.MeshSizeExtendFromBoundary = 0;", "Mesh.MeshSizeFromPoints = 0;"]
    if solid_total > 1
        # 다른 입체를 지우고 하나만 남긴다. Gmsh의 목록은 0부터 센다.
        append!(script, ["v() = Volume \"*\";",
                         "If (#v() != $(solid_total))", "  Error(\"found %g solids\", #v());", "  Abort;", "EndIf",
                         "For i In {0:#v()-1}", "  If (i != $(solid - 1))", "    Recursive Delete { Volume{v(i)}; }",
                         "  EndIf", "EndFor"])
    end
    if dimension == 2
        # 방법 6 (Frontal-Delaunay)으로 삼각형을 만들고 둘씩 합쳐 사각형으로 만든다.
        # 사각형용 방법 8은 Gmsh 4.12.1에서 각관을 만들다가 죽는다.
        append!(script, ["Mesh.MeshSizeFromCurvature = 12;", "Mesh.MeshSizeMin = $(size_mm / 2);",
                         "Mesh.Algorithm = 6;", "Mesh.RecombineAll = 1;", "Mesh.RecombinationAlgorithm = 1;"])
    else
        # 변 가운데 절점을 곧은 변 위에 둔다. 굽은 요소가 뒤집히는 일을 막는다.
        # 곧은 변은 굽은 면을 깎으므로 한 바퀴에 요소 20개를 넣는다 (넓이 오차 1.6 %).
        append!(script, ["Mesh.MeshSizeFromCurvature = 20;", "Mesh.MeshSizeMin = $(size_mm / 4);", "Mesh.ElementOrder = 2;", "Mesh.SecondOrderLinear = 1;", "Mesh.Optimize = 1;"])
    end
    write(joinpath(folder, "mesh.geo"), join(script, "\n") * "\n")
    meshed, log_text = run_program(`$gmsh mesh.geo -$dimension -format msh22 -o part.msh`, folder, copy(ENV), "gmsh.log")
    mesh_path = joinpath(folder, "part.msh")
    if !meshed || !isfile(mesh_path)
        throw(ErrorException("Gmsh could not mesh $(step_path):\n$(join(last(split(log_text, '\n'), 12), "\n"))"))
    end
    return read_gmsh_mesh(mesh_path)
end

element_center(mesh::GmshElements, corners) = point3(vec(sum(mesh.nodes_m[:, corners]; dims=2)) ./ length(corners))

# Gmsh의 CAD 면 번호마다 Nuri의 면 번호를 찾는다. 요소 가운데에서 가장 가까운 삼각형의 면이 가장 많은 것으로 정한다.
function match_faces(catalog::FaceCatalog, mesh::GmshElements, surface_kinds)
    surface = TriangleMesh(catalog.vertices, catalog.triangles)
    votes = Dict{Int, Dict{Int, Int}}()
    for (element, kind) in enumerate(mesh.kinds)
        if kind in surface_kinds
            # 6절점 삼각형도 꼭짓점 3개의 가운데를 쓴다.
            corner_total = kind == GMSH_QUAD ? 4 : 3
            center = element_center(mesh, mesh.corners[element][1:corner_total])
            triangle, _, squared_m2 = closest_triangle(surface.tree, surface.vertices, surface.triangles, center)
            if sqrt(squared_m2) > 0.05 * norm3(box_extent(bounding_box(surface)))
                throw(ErrorException("the Gmsh mesh lies away from the CAD surface; the STEP placement was read differently"))
            end
            face_votes = get!(votes, mesh.entities[element], Dict{Int, Int}())
            face = catalog.triangle_face[triangle]
            face_votes[face] = get(face_votes, face, 0) + 1
        end
    end
    return Dict(entity => last(findmax(face_votes)) for (entity, face_votes) in votes)
end

# 셸을 벽 두께의 가운데로 옮기는 절점 이동 (m). 절점에 닿는 면마다 n · d = −t/2를 만족하는 가장 짧은 d다.
# 거의 나란한 법선 (매끄럽게 이어진 면)은 작은 특이값을 버려 평균으로 다룬다.
function middle_surface_shift(normals::Vector{Vector{Float64}}, thicknesses_m::Vector{Float64})
    matrix = permutedims(reduce(hcat, normals))
    return pinv(matrix; rtol=0.15) * (-thicknesses_m ./ 2)
end

"""
    shell_mesh_from_gmsh(catalog, wall, gmsh_mesh) -> CrashMesh

`wall.skin` 면의 요소만 고르고, 바깥 법선 n의 반대로 t/2만큼 옮겨 판의 가운데 면을 만든다: x_mid = x − (t/2) n.
모서리의 절점은 만나는 모든 면에 대해 이 식을 만족하는 자리로 옮긴다.
"""
function shell_mesh_from_gmsh(catalog::FaceCatalog, wall::ThinWall, mesh::GmshElements)
    face_of_entity = match_faces(catalog, mesh, (GMSH_TRIANGLE, GMSH_QUAD))
    in_skin = falses(length(catalog.faces))
    in_skin[wall.skin] .= true
    surface = TriangleMesh(catalog.vertices, catalog.triangles)
    quads = Vector{Int}[]
    triangles = Vector{Int}[]
    quad_face = Int[]
    triangle_face = Int[]
    # 절점마다, 닿는 면의 번호 → 넓이 벡터의 합
    node_normals = [Dict{Int, Vector{Float64}}() for _ in axes(mesh.nodes_m, 2)]
    meshed_area_m2 = 0.0
    for (element, kind) in enumerate(mesh.kinds)
        if kind != GMSH_TRIANGLE && kind != GMSH_QUAD
            continue
        end
        face = face_of_entity[mesh.entities[element]]
        if !in_skin[face]
            continue
        end
        corners = mesh.corners[element]
        area_vector = shell_area_vector(mesh.nodes_m, corners)
        nearest, _, _ = closest_triangle(surface.tree, surface.vertices, surface.triangles,
                                                      element_center(mesh, corners))
        if sum(area_vector .* first(triangle_normal_area(catalog, nearest))) < 0
            corners = reverse(corners)
            area_vector = -area_vector
        end
        meshed_area_m2 += sqrt(sum(abs2, area_vector))
        for node in corners
            node_normals[node][face] = get(node_normals[node], face, zeros(3)) + area_vector
        end
        push!(kind == GMSH_QUAD ? quads : triangles, corners)
        push!(kind == GMSH_QUAD ? quad_face : triangle_face, face)
    end
    check_meshed_size(meshed_area_m2, sum(catalog.faces[face].area_m2 for face in wall.skin), "area")

    # 쓰는 절점만 새로 번호를 매기고, 가운데 면으로 옮긴다.
    used = findall(!isempty, node_normals)
    new_number = zeros(Int, length(node_normals))
    new_number[used] = eachindex(used)
    nodes_m = mesh.nodes_m[:, used]
    for (position, node) in enumerate(used)
        faces = collect(keys(node_normals[node]))
        normals = [node_normals[node][face] ./ sqrt(sum(abs2, node_normals[node][face])) for face in faces]
        nodes_m[:, position] += middle_surface_shift(normals, wall.thickness_m[faces])
    end

    # 두께가 1 % 안에서 같은 면은 같은 두께 번호를 쓴다.
    thicknesses_m = Float64[]
    section_of_face = zeros(Int, length(catalog.faces))
    for face in wall.skin
        section = findfirst(value -> isapprox(value, wall.thickness_m[face]; rtol=0.01), thicknesses_m)
        if section === nothing
            push!(thicknesses_m, wall.thickness_m[face])
            section = length(thicknesses_m)
        end
        section_of_face[face] = section
    end
    renumber(elements, count) = isempty(elements) ? zeros(Int, count, 0) : new_number[reduce(hcat, elements)]
    result = CrashMesh(nodes_m, renumber(quads, 4), renumber(triangles, 3), zeros(Int, 10, 0),
                       section_of_face[quad_face], section_of_face[triangle_face], thicknesses_m)
    check_meshed_size(material_volume(result), enclosed_volume(catalog.shape), "volume")
    return result
end

# 격자의 넓이나 부피가 CAD와 5 % 넘게 다르면 단위나 면이 잘못 읽힌 것이다.
function check_meshed_size(meshed::Real, expected::Real, name::AbstractString)
    if !isapprox(meshed, expected; rtol=0.05)
        throw(ErrorException("the mesh $(name) $(meshed) differs from the CAD $(name) $(expected) by more than 5%; " *
                             "use a smaller element size, mesh.type = \"solid\", or check the STEP file"))
    end
end

"""
    tetra_mesh_from_gmsh(shape, gmsh_mesh) -> (CrashMesh, node_numbers)

절점 10개 사면체를 솔버의 절점 순서 (12, 23, 31, 14, 24, 34)로 바꾼다. 부피는 V = Σ det J / 6으로 확인한다.
`node_numbers`는 Gmsh 절점마다 새 번호다 (쓰지 않는 절점은 0).
"""
function tetra_mesh_from_gmsh(shape::Shape, mesh::GmshElements)
    # Gmsh의 마지막 두 절점은 34, 24 순서다. 뒤집힌 요소는 꼭짓점 2와 3을 바꾼다.
    solver_order = [1, 2, 3, 4, 5, 6, 7, 8, 10, 9]
    mirrored_order = [1, 3, 2, 4, 7, 6, 5, 8, 9, 10]
    tetrahedra = Vector{Int}[]
    for (element, kind) in enumerate(mesh.kinds)
        if kind == GMSH_TETRA10
            corners = mesh.corners[element]
            push!(tetrahedra, corners[tetrahedron_volume(mesh.nodes_m, corners) > 0 ? solver_order : mirrored_order])
        end
    end
    if isempty(tetrahedra)
        throw(ErrorException("Gmsh made no solid elements; the STEP part may not be a closed solid"))
    end
    used = sort!(unique(reduce(vcat, tetrahedra)))
    new_number = zeros(Int, size(mesh.nodes_m, 2))
    new_number[used] = eachindex(used)
    result = solid_tetra_mesh(mesh.nodes_m[:, used], new_number[reduce(hcat, tetrahedra)])
    check_meshed_size(material_volume(result), enclosed_volume(shape), "volume")
    return result, new_number
end

# 질량을 단 면에 놓인 절점. 솔리드는 Gmsh 면의 절점을 그대로 쓰고, 셸은 가운데 면이 닿는 절점을 거리로 찾는다.
function solid_face_nodes(catalog::FaceCatalog, mesh::GmshElements, new_number, faces)
    face_of_entity = match_faces(catalog, mesh, (GMSH_TRIANGLE6,))
    nodes = Set{Int}()
    for (element, kind) in enumerate(mesh.kinds)
        if kind == GMSH_TRIANGLE6 && face_of_entity[mesh.entities[element]] in faces
            union!(nodes, new_number[mesh.corners[element]])
        end
    end
    return sort!(collect(setdiff(nodes, 0)))
end

function shell_face_nodes(catalog::FaceCatalog, mesh::CrashMesh, faces)
    region = FaceNeighborhood(FaceRegion(catalog, collect(faces)))
    reach_m = 0.55 * maximum(mesh.thicknesses_m)
    return [node for node in axes(mesh.nodes_m, 2) if signed_distance(region, mesh.nodes_m[:, node]) <= reach_m]
end
