# 103·105 구조 해석의 CalculiX 기준값을 만든다 (bench_solid3d.jl의 S4~S6, bench_solid3d_buckling.jl의 B3 상수).
# 직육면체 보를 20절점 육면체 (C3D20) 구조 격자로 나누고, 같은 하중을 절점 힘으로 넣어 ccx로 푼다.
# 실행: julia benchmarks/calculix/solid3d_beams.jl [ccx 경로]   (기본: PATH의 ccx)
# 결과: 경우마다 점 (L, b/2, t/2) 또는 (L/2, b/2, t/2)의 변위를 출력한다.

using Printf

# C3D20 절점 번호: 꼭짓점 1–8 (아래면 1–4, 윗면 5–8, 반시계), 아래 모서리 9–12, 위 모서리 13–16, 세로 모서리 17–20.
const C3D20_LOCAL = [
    (0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0), (0, 0, 2), (2, 0, 2), (2, 2, 2), (0, 2, 2),
    (1, 0, 0), (2, 1, 0), (1, 2, 0), (0, 1, 0), (1, 0, 2), (2, 1, 2), (1, 2, 2), (0, 1, 2),
    (0, 0, 1), (2, 0, 1), (2, 2, 1), (0, 2, 1),
]

struct BeamCase
    name::String
    length_m::Float64
    width_m::Float64
    thickness_m::Float64
    elements::NTuple{3, Int}
    youngs_modulus_pa::Float64
    poisson_ratio::Float64
    clamped_ends::Vector{Symbol}     # :x_min, :x_max
    load_face::Symbol                # :x_max (끝 힘) 또는 :z_max (윗면 고른 힘)
    total_force_n::NTuple{3, Float64}
    nlgeom::Bool
    probe::NTuple{3, Float64}
    buckle::Bool
end

BeamCase(name, length_m, width_m, thickness_m, elements, youngs_modulus_pa, poisson_ratio, clamped_ends, load_face,
         total_force_n, nlgeom, probe) = BeamCase(name, length_m, width_m, thickness_m, elements, youngs_modulus_pa,
         poisson_ratio, clamped_ends, load_face, total_force_n, nlgeom, probe, false)

# 절점 번호: 격자 (gx, gy, gz), gᵢ = 0..2nᵢ (반 간격). 20절점 요소에 쓰이는 절점만 만든다.
function write_input(path, case::BeamCase)
    nx, ny, nz = case.elements
    hx = case.length_m / nx
    hy = case.width_m / ny
    hz = case.thickness_m / nz
    node_id = Dict{NTuple{3, Int}, Int}()
    coordinates = Dict{Int, NTuple{3, Float64}}()
    elements = Vector{Vector{Int}}()
    for ez in 0:(nz - 1)
        for ey in 0:(ny - 1)
            for ex in 0:(nx - 1)
                connectivity = Int[]
                for local_index in C3D20_LOCAL
                    grid = (2 * ex + local_index[1], 2 * ey + local_index[2], 2 * ez + local_index[3])
                    if !haskey(node_id, grid)
                        node_id[grid] = length(node_id) + 1
                        coordinates[node_id[grid]] = (grid[1] * hx / 2, grid[2] * hy / 2, grid[3] * hz / 2)
                    end
                    push!(connectivity, node_id[grid])
                end
                push!(elements, connectivity)
            end
        end
    end
    # 하중 면의 일관 절점 힘: 8절점 면, 고른 표면력 → 꼭짓점 −1/12, 변 가운데 1/3 (면의 전체 힘 기준).
    face_force = Dict{Int, Float64}()
    if case.load_face == :x_max
        face_count = ny * nz
        for fz in 0:(nz - 1)
            for fy in 0:(ny - 1)
                for (dy, dz, share) in ((0, 0, -1 / 12), (2, 0, -1 / 12), (2, 2, -1 / 12), (0, 2, -1 / 12),
                                        (1, 0, 1 / 3), (2, 1, 1 / 3), (1, 2, 1 / 3), (0, 1, 1 / 3))
                    node = node_id[(2 * nx, 2 * fy + dy, 2 * fz + dz)]
                    face_force[node] = get(face_force, node, 0.0) + share / face_count
                end
            end
        end
    else
        face_count = nx * ny
        for fy in 0:(ny - 1)
            for fx in 0:(nx - 1)
                for (dx, dy, share) in ((0, 0, -1 / 12), (2, 0, -1 / 12), (2, 2, -1 / 12), (0, 2, -1 / 12),
                                        (1, 0, 1 / 3), (2, 1, 1 / 3), (1, 2, 1 / 3), (0, 1, 1 / 3))
                    node = node_id[(2 * fx + dx, 2 * fy + dy, 2 * nz)]
                    face_force[node] = get(face_force, node, 0.0) + share / face_count
                end
            end
        end
    end
    probe_grid = (round(Int, 2 * case.probe[1] / hx), round(Int, 2 * case.probe[2] / hy), round(Int, 2 * case.probe[3] / hz))
    open(path, "w") do io
        println(io, "*HEADING")
        println(io, "Nuri 103 ", case.name)
        println(io, "*NODE")
        for node in 1:length(coordinates)
            x = coordinates[node]
            @printf(io, "%d, %.12e, %.12e, %.12e\n", node, x[1], x[2], x[3])
        end
        println(io, "*ELEMENT, TYPE=C3D20, ELSET=EALL")
        for (number, connectivity) in enumerate(elements)
            println(io, number, ", ", join(connectivity[1:15], ", "), ",")
            println(io, join(connectivity[16:20], ", "))
        end
        println(io, "*NSET, NSET=FIXED")
        for (grid, node) in sort(collect(node_id); by=last)
            on_min = :x_min in case.clamped_ends && grid[1] == 0
            on_max = :x_max in case.clamped_ends && grid[1] == 2 * nx
            if on_min || on_max
                println(io, node, ",")
            end
        end
        println(io, "*NSET, NSET=PROBE")
        println(io, node_id[probe_grid], ",")
        println(io, "*MATERIAL, NAME=STEEL")
        println(io, "*ELASTIC")
        @printf(io, "%.12e, %.6f\n", case.youngs_modulus_pa, case.poisson_ratio)
        println(io, "*SOLID SECTION, ELSET=EALL, MATERIAL=STEEL")
        println(io, "*BOUNDARY")
        println(io, "FIXED, 1, 3")
        if case.buckle
            println(io, "*STEP")
            println(io, "*BUCKLE")
            println(io, "2")
        elseif case.nlgeom
            println(io, "*STEP, NLGEOM, INC=200")
            println(io, "*STATIC")
            println(io, "0.05, 1.0, 1e-6, 0.1")
        else
            println(io, "*STEP")
            println(io, "*STATIC")
        end
        println(io, "*CLOAD")
        for (node, share) in sort(collect(face_force))
            for direction in 1:3
                value = share * case.total_force_n[direction]
                if value != 0
                    @printf(io, "%d, %d, %.12e\n", node, direction, value)
                end
            end
        end
        println(io, "*NODE PRINT, NSET=PROBE")
        println(io, "U")
        println(io, "*END STEP")
    end
end

# .dat 파일의 "BUCKLING FACTOR OUTPUT" 아래 첫 모드의 계수를 읽는다.
function read_buckling_factor(dat_path)
    lines = readlines(dat_path)
    start = findfirst(line -> occursin("B U C K L I N G", line), lines)
    for line in lines[(start + 1):end]
        fields = split(strip(line))
        if length(fields) == 2 && tryparse(Int, fields[1]) == 1
            return parse(Float64, fields[2])
        end
    end
    throw(ErrorException("buckling factor not found in $(dat_path)"))
end

function read_probe_displacement(dat_path)
    last_line = ""
    for line in eachline(dat_path)
        fields = split(strip(line))
        if length(fields) == 4 && all(field -> tryparse(Float64, field) !== nothing, fields)
            last_line = line
        end
    end
    fields = parse.(Float64, split(strip(last_line)))
    return (fields[2], fields[3], fields[4])
end

const CASES = [
    # S4: 선형 외팔보 (ν = 0.3). 끝면에 아래로 1 kN.
    BeamCase("cantilever_linear", 1.0, 0.1, 0.1, (40, 4, 4), 200e9, 0.3, [:x_min], :x_max,
             (0.0, 0.0, -1000.0), false, (1.0, 0.05, 0.05)),
    # S5: 큰 처짐 외팔보 (ν = 0.3), PL²/EI = 2.
    BeamCase("cantilever_large", 1.0, 0.05, 0.05, (40, 2, 2), 1e9, 0.3, [:x_min], :x_max,
             (0.0, 0.0, -2 * 1e9 * 0.05^4 / 12), true, (1.0, 0.025, 0.025)),
    # S6: 양끝 고정 보, 윗면 고른 하중 (선형 처짐 = 두께의 절반). 응력 강화 (막 효과).
    BeamCase("clamped_membrane", 1.0, 0.05, 0.05, (40, 2, 2), 1e9, 0.3, [:x_min, :x_max], :z_max,
             (0.0, 0.0, -0.5 * 0.05 * 384 * 1e9 * 0.05^4 / 12), true, (0.5, 0.025, 0.025)),
    # 작업 105 B3: 고정-자유 기둥 (단면 0.05 × 0.03, 약축 = 두께), 축 압축 = Euler 하중의 절반. 좌굴 하중 계수.
    BeamCase("column_buckling", 1.0, 0.05, 0.03, (40, 4, 2), 1e9, 0.3, [:x_min], :x_max,
             (-0.5 * pi^2 * 1e9 * 0.05 * 0.03^3 / 12 / 4, 0.0, 0.0), false, (1.0, 0.025, 0.015), true),
]

function main(args)
    ccx = isempty(args) ? "ccx" : args[1]
    mktempdir() do directory
        for case in CASES
            stem = joinpath(directory, case.name)
            write_input(stem * ".inp", case)
            run(pipeline(Cmd(`$ccx -i $(case.name)`; dir=directory); stdout=devnull, stderr=devnull))
            if case.buckle
                @printf("%-18s buckling factor = %.6e\n", case.name, read_buckling_factor(stem * ".dat"))
            else
                u = read_probe_displacement(stem * ".dat")
                @printf("%-18s u = (%.6e, %.6e, %.6e) m\n", case.name, u[1], u[2], u[3])
            end
        end
    end
end

main(ARGS)
