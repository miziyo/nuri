# OpenFOAM ASCII 결과에서 경계면마다 유량, 넓이 평균 압력, 힘을 구한다. OpenFOAM의 function object를 쓰지 않는다.
# 까닭: Ubuntu 24.04 apt의 OpenFOAM 1912는 점성력을 맞게 풀지만 function object를 켜면 멈춘다 (IOstream "sha1" 오류).
# 쓰임: julia benchmarks/openfoam/patch_values.jl <작업 폴더> <동점성 계수> [시각 폴더의 이름, 기본은 가장 늦은 시각]
# 압력은 경계 옆 칸 중심의 값이다 (기울기 0 경계의 값과 같다). 압력을 정한 경계는 정한 값이 아니라 옆 칸의 값이 나온다.
# 힘 (밀도 1): 압력 p S + 마찰 ν (u_칸 − u_면)의 접선 성분 |S| / (칸 중심에서 면까지 수직 거리). 벽에서만 뜻이 있다.
using LinearAlgebra
using Printf

include("read_openfoam.jl")

# "개수 ( 줄 ... )" 꼴의 목록에서 괄호 안 줄을 돌려준다.
function list_lines(path)
    lines = readlines(path)
    start = findfirst(line -> tryparse(Int, strip(line)) !== nothing, lines)
    count = parse(Int, strip(lines[start]))
    return view(lines, (start + 2):(start + 1 + count))
end

numbers(type, text) = parse.(type, split(strip(text, ['(', ')', ' '])))

# 면의 넓이 벡터와 중심. 다각형을 꼭짓점 평균에서 삼각형으로 나눈다 (OpenFOAM과 같은 방법).
function face_geometry(corners)
    middle = sum(corners) / length(corners)
    area = zeros(3)
    weighted, total = zeros(3), 0.0
    for n in eachindex(corners)
        first_corner, second_corner = corners[n], corners[mod1(n + 1, length(corners))]
        triangle = cross(second_corner - first_corner, middle - first_corner) / 2
        area += triangle
        weighted += norm(triangle) * (first_corner + second_corner + middle) / 3
        total += norm(triangle)
    end
    return area, total > 0 ? weighted / total : middle
end

# 칸 중심과 부피: 면을 밑면으로 하는 각뿔의 부피 가중 평균과 부피의 합.
function cell_shapes(areas, centers, owner, neighbour)
    count = max(maximum(owner), maximum(neighbour))
    estimate, faces = [zeros(3) for _ in 1:count], zeros(count)
    sides(f) = f <= length(neighbour) ? (owner[f], neighbour[f]) : (owner[f],)
    for f in eachindex(areas), cell in sides(f)
        estimate[cell] += centers[f]
        faces[cell] += 1
    end
    estimate ./= faces
    weighted, volume = [zeros(3) for _ in 1:count], zeros(count)
    for f in eachindex(areas), cell in sides(f)
        outward = cell == owner[f] ? 1 : -1
        pyramid = outward * dot(areas[f], centers[f] - estimate[cell]) / 3
        weighted[cell] += pyramid * (0.75 * centers[f] + 0.25 * estimate[cell])
        volume[cell] += pyramid
    end
    return weighted ./ volume, volume
end

function read_patches(path)
    text = read(path, String)
    pattern = r"(\w+)\s*\{[^}]*?nFaces\s+(\d+);\s*startFace\s+(\d+);"
    return [(name=m[1], faces=(parse(Int, m[3]) + 1):(parse(Int, m[3]) + parse(Int, m[2]))) for m in eachmatch(pattern, text)]
end

# 격자의 면과 칸: 면의 넓이 벡터와 중심, 칸 중심과 부피, 면의 주인 칸.
function read_mesh(case)
    mesh = joinpath(case, "constant", "polyMesh")
    points = [numbers(Float64, line) for line in list_lines(joinpath(mesh, "points"))]
    faces = [numbers(Int, last(split(line, '('))) .+ 1 for line in list_lines(joinpath(mesh, "faces"))]
    owner = [parse(Int, line) + 1 for line in list_lines(joinpath(mesh, "owner"))]
    neighbour = [parse(Int, line) + 1 for line in list_lines(joinpath(mesh, "neighbour"))]
    geometry = [face_geometry(points[face]) for face in faces]
    areas, centers = first.(geometry), last.(geometry)
    cells, volumes = cell_shapes(areas, centers, owner, neighbour)
    return (mesh=mesh, areas=areas, centers=centers, cells=cells, volumes=volumes, owner=owner)
end

function main(case, viscosity, time_name=nothing)
    (; mesh, areas, centers, cells, owner) = read_mesh(case)
    folder = time_name === nothing ? latest_time_directory(case) : joinpath(case, time_name)
    pressure = only.(read_internal_field(joinpath(folder, "p")))
    velocity = read_internal_field(joinpath(folder, "U"))
    println("time ", basename(folder), " cells ", length(cells))
    for patch in read_patches(joinpath(mesh, "boundary"))
        isempty(patch.faces) && continue
        total, mean_pressure, flow = 0.0, 0.0, 0.0
        pressure_force, friction_force = zeros(3), zeros(3)
        for f in patch.faces
            cell, size = owner[f], norm(areas[f])
            size > 0 || continue
            normal = areas[f] / size
            tangential = velocity[cell] - dot(velocity[cell], normal) * normal
            total += size
            mean_pressure += pressure[cell] * size
            flow += dot(velocity[cell], areas[f])
            pressure_force += pressure[cell] * areas[f]
            friction_force += viscosity * size / dot(normal, centers[f] - cells[cell]) * tangential
        end
        @printf("%s area %.8g pressure %.8g flow %.8g pressure_force %.8g %.8g %.8g friction_force %.8g %.8g %.8g\n",
                patch.name, total, mean_pressure / total, flow, pressure_force..., friction_force...)
    end
end

# 다른 스크립트가 함수만 쓰려고 include할 때는 실행하지 않는다.
if abspath(PROGRAM_FILE) == @__FILE__
    main(ARGS[1], parse(Float64, ARGS[2]), get(ARGS, 3, nothing))
end
