# 삼각형 표면을 한 방향에서 본 그림으로 그린다. 그래픽 카드도 브라우저도 쓰지 않는다. 방향, 밝기, 색은 web/view3d.js와 같다.

# 보는 방향: (yaw, pitch) 라디안. web/view3d.js의 DIRECTIONS와 같고, far_corner는 corner의 반대쪽이다.
const VIEW_ANGLES = Dict("corner" => (-0.9, 0.55), "far_corner" => (pi - 0.9, -0.55), "front" => (-pi / 2, 0.0), "back" => (pi / 2, 0.0),
                         "right" => (0.0, 0.0), "left" => (pi, 0.0), "top" => (-pi / 2, pi / 2), "bottom" => (-pi / 2, -pi / 2))

const PAPER_COLOR = (0xff, 0xff, 0xff)
const INK_COLOR = (0x26, 0x32, 0x3d)
const FACE_COLOR = (0xb9, 0xc3, 0xcc)
const CHOSEN_COLOR = (0xf0, 0x94, 0x1f)
const AXIS_COLORS = ((0xc0, 0x39, 0x2b), (0x2e, 0x8b, 0x57), (0x2c, 0x5f, 0xb8))

# 가로와 세로를 이 배수로 크게 그린 뒤 평균해서 계단을 없앤다.
const OVERSAMPLE = 2

"""
    DrawnSurface(points_m, normals, vertex_label, triangles, edges)

그릴 표면. 점과 법선은 `[축, 꼭짓점]`, 삼각형과 모서리는 `[끝점, 차례]` (꼭짓점 번호는 1부터)다. `vertex_label`은 꼭짓점이 놓인 면의 번호다.
"""
struct DrawnSurface
    points_m::Matrix{Float64}
    normals::Matrix{Float64}
    vertex_label::Vector{Int}
    triangles::Matrix{Int}
    edges::Matrix{Int}
end

"""
    ViewCamera

한 방향에서 원근 없이 보는 자리. `right`, `up`, `back` (보는 사람 쪽)은 단위 벡터, `scale`은 1 m의 점 수다.
"""
struct ViewCamera
    right::NTuple{3, Float64}
    up::NTuple{3, Float64}
    back::NTuple{3, Float64}
    middle_m::NTuple{3, Float64}
    scale::Float64
    width::Int
    height::Int
end

dot3(a, b) = a[1] * b[1] + a[2] * b[2] + a[3] * b[3]

# 경계 상자가 그림의 82%를 채우게 맞춘다.
function ViewCamera(view::AbstractString, lower_m, upper_m, width, height)
    yaw, pitch = VIEW_ANGLES[view]
    right = (-sin(yaw), cos(yaw), 0.0)
    up = (-sin(pitch) * cos(yaw), -sin(pitch) * sin(yaw), cos(pitch))
    back = (cos(pitch) * cos(yaw), cos(pitch) * sin(yaw), sin(pitch))
    size_m = upper_m .- lower_m
    spread(direction) = max(dot3(abs.(direction), size_m), 1e-9 * maximum(size_m), floatmin(Float64))
    scale = 0.82 * min(width / spread(right), height / spread(up))
    return ViewCamera(right, up, back, (lower_m .+ upper_m) ./ 2, scale, width, height)
end

# 점이 놓이는 가로, 세로 (점, 왼쪽 위가 0)와 보는 사람 쪽으로 나온 거리 (m).
function projected(camera::ViewCamera, point)
    seen = point .- camera.middle_m
    return (camera.width / 2 + camera.scale * dot3(camera.right, seen), camera.height / 2 - camera.scale * dot3(camera.up, seen), dot3(camera.back, seen))
end

column(matrix, index) = (matrix[1, index], matrix[2, index], matrix[3, index])

function brightness(camera::ViewCamera, normal)
    size = sqrt(dot3(normal, normal))
    if size == 0
        return 1.0
    end
    light = camera.back .+ 0.5 .* camera.up .- 0.35 .* camera.right
    return 0.62 + 0.30 * abs(dot3(normal, light)) / (size * sqrt(dot3(light, light))) + 0.10 * max(dot3(normal, camera.up) / size, 0.0)
end

"""
    draw_view(surface, camera, chosen) -> (pixels, labels)

표면을 그린다. `chosen`에 든 번호의 면은 강조 색이다. `pixels[색, 가로, 세로]`와, 점마다 보이는 면의 번호 `labels[가로, 세로]` (없으면 0)를 돌려준다.
"""
function draw_view(surface::DrawnSurface, camera::ViewCamera, chosen)
    width, height = camera.width * OVERSAMPLE, camera.height * OVERSAMPLE
    fine = ViewCamera(camera.right, camera.up, camera.back, camera.middle_m, camera.scale * OVERSAMPLE, width, height)
    colors = repeat(collect(Float32, PAPER_COLOR), 1, width, height)
    depths = fill(-Inf, width, height)
    labels = zeros(Int, width, height)
    places = [projected(fine, column(surface.points_m, vertex)) for vertex in axes(surface.points_m, 2)]
    for triangle in eachcol(surface.triangles)
        label = surface.vertex_label[triangle[1]]
        color = label in chosen ? CHOSEN_COLOR : FACE_COLOR
        fill_triangle!(colors, depths, labels, fine, map(vertex -> places[vertex], Tuple(triangle)), map(vertex -> column(surface.normals, vertex), Tuple(triangle)), label, color)
    end
    # 모서리가 자기 면에 가리지 않게 조금 앞으로 낸다.
    lift = 3 / fine.scale
    for edge in eachcol(surface.edges)
        draw_edge!(colors, depths, places[edge[1]], places[edge[2]], lift)
    end
    small = [round(UInt8, sum(view(colors, color, block(x), block(y))) / OVERSAMPLE^2) for color in 1:3, x in 1:camera.width, y in 1:camera.height]
    return small, labels[1:OVERSAMPLE:end, 1:OVERSAMPLE:end]
end

block(index) = (OVERSAMPLE * (index - 1) + 1):(OVERSAMPLE * index)

function fill_triangle!(colors, depths, labels, camera, places, normals, label, color)
    (x1, y1, z1), (x2, y2, z2), (x3, y3, z3) = places
    # 두 배 넓이. 옆에서 본 삼각형은 0이다.
    area = (x2 - x1) * (y3 - y1) - (x3 - x1) * (y2 - y1)
    if abs(area) < 1e-9
        return
    end
    columns = max(1, floor(Int, min(x1, x2, x3))):min(size(depths, 1), ceil(Int, max(x1, x2, x3)) + 1)
    rows = max(1, floor(Int, min(y1, y2, y3))):min(size(depths, 2), ceil(Int, max(y1, y2, y3)) + 1)
    for row in rows, column in columns
        # 점의 가운데가 삼각형 안에 있는지 넓이의 비 (무게중심 좌표)로 본다.
        x, y = column - 0.5, row - 0.5
        w2 = ((x - x1) * (y3 - y1) - (x3 - x1) * (y - y1)) / area
        w3 = ((x2 - x1) * (y - y1) - (x - x1) * (y2 - y1)) / area
        w1 = 1 - w2 - w3
        if min(w1, w2, w3) < -1e-9
            continue
        end
        depth = w1 * z1 + w2 * z2 + w3 * z3
        if depth > depths[column, row]
            depths[column, row] = depth
            labels[column, row] = label
            light = brightness(camera, w1 .* normals[1] .+ w2 .* normals[2] .+ w3 .* normals[3])
            for channel in 1:3
                colors[channel, column, row] = min(255, color[channel] * light)
            end
        end
    end
end

function draw_edge!(colors, depths, from, to, lift)
    steps = max(1, ceil(Int, max(abs(to[1] - from[1]), abs(to[2] - from[2]))))
    for step in 0:steps
        x, y, depth = from .+ (step / steps) .* (to .- from)
        for column in (floor(Int, x), floor(Int, x) + 1), row in (floor(Int, y), floor(Int, y) + 1)
            if checkbounds(Bool, depths, column, row) && depth + lift >= depths[column, row]
                colors[:, column, row] .= INK_COLOR
            end
        end
    end
end

"""
    label_places(labels) -> Vector of (label, x, y, room)

보이는 면마다 번호를 적을 자리: 다른 면에서 가장 먼 점과 그 거리 `room` (점). 넓은 면부터 늘어놓는다.
"""
function label_places(labels::Matrix{Int})
    width, height = size(labels)
    # 가장 가까운 다른 면까지의 거리 (가로, 세로, 대각선 한 칸이 1). 두 번 훑어 구한다.
    room = [x in (1, width) || y in (1, height) || any(labels[x + i, y + j] != labels[x, y] for (i, j) in ((1, 0), (-1, 0), (0, 1), (0, -1))) ? 1 : width + height
            for x in 1:width, y in 1:height]
    for y in 2:(height - 1), x in 2:(width - 1)
        room[x, y] = min(room[x, y], 1 + min(room[x - 1, y], room[x - 1, y - 1], room[x, y - 1], room[x + 1, y - 1]))
    end
    for y in (height - 1):-1:2, x in (width - 1):-1:2
        room[x, y] = min(room[x, y], 1 + min(room[x + 1, y], room[x + 1, y + 1], room[x, y + 1], room[x - 1, y + 1]))
    end
    best = Dict{Int, NTuple{3, Int}}()
    for y in 1:height, x in 1:width
        label = labels[x, y]
        if label > 0 && room[x, y] > get(best, label, (0, 0, 0))[3]
            best[label] = (x, y, room[x, y])
        end
    end
    return sort!([(label, place...) for (label, place) in best]; by=place -> (-place[4], place[1]))
end

# 이보다 좁은 면에는 번호를 적지 않는다 (점).
const NARROWEST_LABELED = 4

# 번호를 적고, 적은 번호를 돌려준다. 앞에 적은 번호와 겹치면 적지 않는다.
function draw_labels!(pixels, labels)
    written, boxes = Int[], Tuple{UnitRange{Int}, UnitRange{Int}}[]
    for (label, x, y, room) in label_places(labels)
        text = string(label)
        width, height = text_size(text, 2)
        left, top = clamp(x - width ÷ 2, 5, max(5, size(pixels, 2) - width - 4)), clamp(y - height ÷ 2, 5, max(5, size(pixels, 3) - height - 4))
        columns, rows = (left - 3):(left + width + 2), (top - 3):(top + height + 2)
        if room < NARROWEST_LABELED || any(box -> !isdisjoint(box[1], columns) && !isdisjoint(box[2], rows), boxes)
            continue
        end
        fill_box!(pixels, (first(columns) - 1):(last(columns) + 1), (first(rows) - 1):(last(rows) + 1), INK_COLOR)
        fill_box!(pixels, columns, rows, PAPER_COLOR)
        draw_text!(pixels, text, left, top, INK_COLOR)
        push!(written, label)
        push!(boxes, (columns, rows))
    end
    return written
end

# 왼쪽 아래에 축 x, y, z의 방향을 그린다. 보는 쪽을 향한 축은 글자만 겹치므로 그리지 않는다.
function draw_axes!(pixels, camera::ViewCamera)
    middle = (46, size(pixels, 3) - 46)
    for axis in 1:3
        across, down = camera.right[axis], -camera.up[axis]
        if hypot(across, down) < 0.05
            continue
        end
        for step in 0:0.5:26
            x, y = round(Int, middle[1] + step * across), round(Int, middle[2] + step * down)
            fill_box!(pixels, x:(x + 1), y:(y + 1), AXIS_COLORS[axis])
        end
        draw_text!(pixels, ("x", "y", "z")[axis], round(Int, middle[1] + 36 * across) - 4, round(Int, middle[2] + 36 * down) - 7, AXIS_COLORS[axis])
    end
end
