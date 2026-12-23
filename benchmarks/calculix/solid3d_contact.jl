# 기울어지는 블록 (V8)을 CalculiX로 푼다. 판 위의 블록을 누르면서 옆으로 밀어 바닥의 한쪽이 들리는 문제다 (마찰 접촉).
# 쓰임: julia benchmarks/calculix/solid3d_contact.jl <작업 폴더> [칸 크기 mm, 기본 4]   (환경 변수 CCX에 ccx 경로, 기본 ccx)
# - 블록 40 × 40 × 40 mm (x, y = −20..20, z = 0..40), 판 120 × 80 × 20 mm (z = −20..0, 밑면 고정). y = 0에서 자른 절반을 푼다.
# - 강철 E = 200 GPa, ν = 0.3, 마찰 계수 0.5. 블록 윗면에 고른 힘: 아래로 20 kN, +x로 4 kN (전체 블록의 값).
# - 요소 C3D20R, 면과 면의 접촉, 벌칙 강성 1e7 MPa/mm (겹침 약 1e-6 mm).
# 결과: y = 0의 점마다 변위 (µm).
using Printf

const CORNERS = [(0, 0, 0), (2, 0, 0), (2, 2, 0), (0, 2, 0), (0, 0, 2), (2, 0, 2), (2, 2, 2), (0, 2, 2)]
const EDGES = [(1, 2), (2, 3), (3, 4), (4, 1), (5, 6), (6, 7), (7, 8), (8, 5), (1, 5), (2, 6), (3, 7), (4, 8)]
const BRICK = vcat(CORNERS, [(CORNERS[a] .+ CORNERS[b]) .÷ 2 for (a, b) in EDGES])

# 상자의 20절점 격자. 절점 번호는 반 칸 격자의 (i, j, k)로 정한다.
struct Block
    lower::NTuple{3, Float64}
    counts::NTuple{3, Int}
    size::NTuple{3, Float64}
    first_node::Int
    first_element::Int
end

node(block, p) = block.first_node + p[1] + (2 * block.counts[1] + 1) * (p[2] + (2 * block.counts[2] + 1) * p[3])
exists(p) = count(isodd, p) <= 1
all_points(block) = filter(exists, vec(collect(Iterators.product((0:(2n) for n in block.counts)...))))
position_of(block, p) = block.lower .+ p .* block.size ./ (2 .* block.counts)
elements(block) = vec(collect(Iterators.product((0:(n - 1) for n in block.counts)...)))

function write_block(io, block, name)
    println(io, "*NODE, NSET=N$(name)")
    for p in all_points(block)
        @printf(io, "%d, %.10g, %.10g, %.10g\n", node(block, p), position_of(block, p)...)
    end
    println(io, "*ELEMENT, TYPE=C3D20R, ELSET=E$(name)")
    for (n, cell) in enumerate(elements(block))
        numbers = [node(block, 2 .* cell .+ q) for q in BRICK]
        println(io, block.first_element + n - 1, ", ", join(numbers[1:12], ", "), ",\n", join(numbers[13:20], ", "))
    end
end

function write_set(io, name, numbers)
    println(io, "*NSET, NSET=$(name)")
    foreach(n -> println(io, n), numbers)
end

function write_face(io, block, name, layer, face)
    println(io, "*SURFACE, NAME=$(name), TYPE=ELEMENT")
    for (n, cell) in enumerate(elements(block))
        cell[3] == layer && println(io, block.first_element + n - 1, ", ", face)
    end
end

# 윗면에 고른 힘의 절점 힘: 8절점 사각형에서 꼭짓점 −1/12, 변의 가운데 1/3.
function top_loads(block, force)
    loads = Dict{Int, NTuple{3, Float64}}()
    share = force ./ (block.counts[1] * block.counts[2])
    top = 2 * block.counts[3]
    for i in 0:(block.counts[1] - 1), j in 0:(block.counts[2] - 1), a in 0:2, b in 0:2
        a == 1 && b == 1 && continue
        weight = isodd(a) || isodd(b) ? 1 / 3 : -1 / 12
        number = node(block, (2i + a, 2j + b, top))
        loads[number] = get(loads, number, (0.0, 0.0, 0.0)) .+ weight .* share
    end
    return loads
end

function main(folder, h)
    cells(length_mm) = round(Int, length_mm / h)
    block = Block((-20.0, 0.0, 0.0), (cells(40), cells(20), cells(40)), (40.0, 20.0, 40.0), 1, 1)
    plate = Block((-60.0, 0.0, -20.0), (cells(120), cells(40), cells(20)), (120.0, 40.0, 20.0), 1_000_001, 1_000_001)
    mkpath(folder)
    points = [("top_left", (0, 0, 2 * block.counts[3])), ("top_right", (2 * block.counts[1], 0, 2 * block.counts[3])),
              ("bottom_left", (0, 0, 0)), ("middle_left", (0, 0, block.counts[3]))]
    open(joinpath(folder, "block.inp"), "w") do io
        write_block(io, block, "BLOCK")
        write_block(io, plate, "PLATE")
        write_set(io, "SYMMETRY", [node(b, p) for b in (block, plate) for p in all_points(b) if p[2] == 0])
        write_set(io, "FIXED", [node(plate, p) for p in all_points(plate) if p[3] == 0])
        write_set(io, "POINTS", [node(block, p) for (_, p) in points])
        write_face(io, block, "BOTTOM", 0, "S1")
        write_face(io, plate, "TOP", plate.counts[3] - 1, "S2")
        println(io, """
*MATERIAL, NAME=STEEL
*ELASTIC
200000., 0.3
*SOLID SECTION, ELSET=EBLOCK, MATERIAL=STEEL
*SOLID SECTION, ELSET=EPLATE, MATERIAL=STEEL
*SURFACE INTERACTION, NAME=RUB
*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR
1.e7, 1.e-3
*FRICTION
0.5, 1.e6
*CONTACT PAIR, INTERACTION=RUB, TYPE=SURFACE TO SURFACE
BOTTOM, TOP
*BOUNDARY
SYMMETRY, 2, 2
FIXED, 1, 3
*STEP, INC=200
*STATIC
0.1, 1., 1.e-5, 0.2
*CLOAD""")
        for (number, force) in sort(collect(top_loads(block, (2000.0, 0.0, -10000.0)))), axis in (1, 3)
            @printf(io, "%d, %d, %.12g\n", number, axis, force[axis])
        end
        println(io, "*NODE PRINT, NSET=POINTS, FREQUENCY=1000\nU\n*END STEP")
    end
    solver = get(ENV, "CCX", "ccx")
    elapsed = @elapsed run(pipeline(Cmd(`$solver -i block`; dir=folder); stdout=joinpath(folder, "log")))
    rows = [split(line) for line in eachline(joinpath(folder, "block.dat"))]
    last_values = Dict(parse(Int, row[1]) => parse.(Float64, row[2:4]) for row in rows if length(row) == 4 && tryparse(Int, row[1]) !== nothing)
    for (name, p) in points
        @printf("%s ux %.5f uz %.5f\n", name, 1000 * last_values[node(block, p)][1], 1000 * last_values[node(block, p)][3])
    end
    @printf("h %g mm, %.0f s\n", h, elapsed)
end

main(ARGS[1], length(ARGS) > 1 ? parse(Float64, ARGS[2]) : 4.0)
