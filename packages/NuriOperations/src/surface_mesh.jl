# 번호 붙은 면의 삼각형을 화면이 바로 그릴 수 있는 배열로 바꾼다: 면마다 나눈 꼭짓점, 법선, 면 번호, 모서리.

"""
    SurfaceMesh

화면에 그릴 표면. 꼭짓점은 면마다 따로 둔다. 그래서 면 안쪽은 매끄럽고 면 사이는 꺾여 보인다.

- `origin_m`: 좌표의 기준점 (경계 상자의 가운데). `positions`는 여기서 잰 거리 (m)다.
- `positions`: 꼭짓점마다 x, y, z.
- `normals`: 꼭짓점마다 바깥 법선 x, y, z와 0 (127이 1).
- `vertex_face`: 꼭짓점마다 면 번호.
- `triangles`, `edges`: 꼭짓점 번호 (0부터). 모서리는 두 면이 만나는 선분이다.
"""
struct SurfaceMesh
    origin_m::NTuple{3, Float64}
    positions::Vector{Float32}
    normals::Vector{Int8}
    vertex_face::Vector{UInt32}
    triangles::Vector{UInt32}
    edges::Vector{UInt32}
end

"""
    surface_mesh(catalog::NuriGeometry.FaceCatalog) -> SurfaceMesh

면 목록의 삼각형에서 화면용 표면을 만든다. 넓이가 0인 삼각형은 버린다.
"""
function surface_mesh(catalog::NuriGeometry.FaceCatalog)
    lower = ntuple(axis -> minimum(vertex -> vertex[axis], catalog.vertices), 3)
    upper = ntuple(axis -> maximum(vertex -> vertex[axis], catalog.vertices), 3)
    origin = (lower .+ upper) ./ 2
    welded = welded_vertices(catalog.vertices, maximum(upper .- lower))
    numbers = Dict{Tuple{Int, Int}, Int}()
    source = Int[]
    vertex_face = UInt32[]
    normal_sums = NTuple{3, Float64}[]
    triangles = UInt32[]
    edge_faces = Dict{Tuple{Int, Int}, Vector{Int}}()
    edge_vertices = Dict{Tuple{Int, Int}, Tuple{UInt32, UInt32}}()
    for (triangle, face) in zip(catalog.triangles, catalog.triangle_face)
        corners = map(vertex -> welded[vertex], triangle)
        area_vector = triangle_area_vector(map(vertex -> catalog.vertices[vertex], corners)...)
        if length(unique(corners)) < 3 || all(iszero, area_vector)
            continue
        end
        shown = map(corners) do corner
            number = get!(numbers, (corner, face)) do
                push!(source, corner)
                push!(vertex_face, face)
                push!(normal_sums, (0.0, 0.0, 0.0))
                length(source)
            end
            normal_sums[number] = normal_sums[number] .+ area_vector
            UInt32(number - 1)
        end
        append!(triangles, shown)
        for (first_corner, second_corner) in ((1, 2), (2, 3), (3, 1))
            key = minmax(corners[first_corner], corners[second_corner])
            push!(get!(() -> Int[], edge_faces, key), face)
            get!(edge_vertices, key, (shown[first_corner], shown[second_corner]))
        end
    end
    edges = UInt32[]
    for key in sort!(collect(keys(edge_faces)))
        # 이웃 삼각형이 하나뿐이거나 면 번호가 다르면 모서리다.
        if length(edge_faces[key]) == 1 || !allequal(edge_faces[key])
            append!(edges, edge_vertices[key])
        end
    end
    positions = Float32[catalog.vertices[vertex][axis] - origin[axis] for vertex in source for axis in 1:3]
    normals = Int8[]
    for total in normal_sums
        length_sum = sqrt(sum(abs2, total))
        unit = length_sum > 0 ? total ./ length_sum : (0.0, 0.0, 1.0)
        append!(normals, round.(Int8, 127 .* unit), Int8(0))
    end
    return SurfaceMesh(origin, positions, normals, vertex_face, triangles, edges)
end

# 파일이 면마다 꼭짓점을 따로 적어도 모서리를 찾을 수 있게, 같은 자리의 꼭짓점을 하나로 본다.
function welded_vertices(vertices, size_m)
    step = max(size_m, floatmin(Float64)) * 1e-9
    first_at = Dict{NTuple{3, Int}, Int}()
    return [get!(first_at, map(value -> round(Int, value / step), Tuple(vertex)), index) for (index, vertex) in enumerate(vertices)]
end

function triangle_area_vector(a, b, c)
    u = b .- a
    v = c .- a
    return (u[2] * v[3] - u[3] * v[2], u[3] * v[1] - u[1] * v[3], u[1] * v[2] - u[2] * v[1]) ./ 2
end

const MESH_ARRAYS = (:positions, :normals, :vertex_face, :triangles, :edges)
const ARRAY_TYPES = Dict{Any, String}(Float32 => "float32", Int8 => "int8", UInt32 => "uint32")

"""
    array_bytes(named) -> (bytes, arrays)

`이름 => 배열`의 목록을 차례로 이어 붙인 바이트 (little-endian)와, 배열마다 이름·종류·시작 바이트·개수를 돌려준다.
원소가 4바이트인 배열은 시작 바이트도 4의 배수여야 한다.
"""
function array_bytes(named)
    io = IOBuffer()
    arrays = JsonRecord[]
    for (name, values) in named
        push!(arrays, record("name" => String(name), "type" => ARRAY_TYPES[eltype(values)], "offset" => position(io), "length" => length(values)))
        write(io, htol.(values))
    end
    return take!(io), arrays
end

mesh_bytes(mesh::SurfaceMesh) = array_bytes([name => getfield(mesh, name) for name in MESH_ARRAYS])
