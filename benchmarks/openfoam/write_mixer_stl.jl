# 튜토리얼 mixerVesselAMI2D의 멈춘 벽을 STL로 쓴다: 반지름 0.1 m인 통의 벽과 45°, 135°, 225°, 315°에 선 방해판 네 장.
# 쓰임: julia benchmarks/openfoam/write_mixer_stl.jl <판의 두께 m> <STL 경로>
# 튜토리얼의 방해판은 두께가 0이다. Nuri는 두께가 칸 두 개보다 얇은 판을 막지 못하므로 두께를 준다.
const TANK_RADIUS = 0.1
const BAFFLE_TIP_RADIUS = 0.07
const OUTER_HALF_WIDTH = 0.12
const HALF_HEIGHT = 0.02
const ARC_SEGMENTS = 32

# 안쪽 벽의 윤곽 (반시계 방향): 방해판의 끝 두 점 다음에 다음 방해판까지의 원호.
function inner_contour(thickness)
    half = thickness / 2
    wall_angle = asin(half / TANK_RADIUS)
    root_radius = TANK_RADIUS * cos(wall_angle)
    points = NTuple{2, Float64}[]
    for quarter in 0:3
        angle = pi / 4 + quarter * pi / 2
        place(along, side) = (along * cos(angle) - side * sin(angle), along * sin(angle) + side * cos(angle))
        push!(points, place(root_radius, -half), place(BAFFLE_TIP_RADIUS, -half), place(BAFFLE_TIP_RADIUS, half), place(root_radius, half))
        for step in 1:(ARC_SEGMENTS - 1)
            turn = angle + wall_angle + (pi / 2 - 2 * wall_angle) * step / ARC_SEGMENTS
            push!(points, (TANK_RADIUS * cos(turn), TANK_RADIUS * sin(turn)))
        end
    end
    return points
end

# 바깥 네모에서 같은 방향에 있는 점.
outer_point((x, y)) = (x, y) .* (OUTER_HALF_WIDTH / max(abs(x), abs(y)))

function wall_triangles(thickness)
    inner = inner_contour(thickness)
    outer = outer_point.(inner)
    triangles = NTuple{3, NTuple{3, Float64}}[]
    quad(a, b, c, d) = push!(triangles, (a, b, c), (a, c, d))
    for n in eachindex(inner)
        next = mod1(n + 1, length(inner))
        low(point) = (point..., -HALF_HEIGHT)
        high(point) = (point..., HALF_HEIGHT)
        quad(low(inner[next]), low(inner[n]), high(inner[n]), high(inner[next]))
        quad(low(outer[n]), low(outer[next]), high(outer[next]), high(outer[n]))
        quad(high(inner[n]), high(outer[n]), high(outer[next]), high(inner[next]))
        quad(low(inner[next]), low(outer[next]), low(outer[n]), low(inner[n]))
    end
    return filter(corners -> allunique(corners), triangles)
end

function write_wall(thickness, path)
    open(path, "w") do io
        println(io, "solid mixer_wall")
        for corners in wall_triangles(thickness)
            println(io, "facet normal 0 0 0\nouter loop")
            for corner in corners
                println(io, "vertex ", join(round.(corner; digits=7), " "))
            end
            println(io, "endloop\nendfacet")
        end
        println(io, "endsolid mixer_wall")
    end
end

write_wall(parse(Float64, ARGS[1]), ARGS[2])
