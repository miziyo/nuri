# 옥트리 유동의 칸 수 자동 선택, 예상 계산 시간, 칸이 모자랄 때의 경고 (작업 107e).
# 근거: DFG 3D-3Z 원기둥에서 지름에 칸 15.6개는 항력 +2.8 %, 양력 불합격, 31.2개는 둘 다 기준과 맞는다 (보고서 107c).

# 자동으로 고를 수 있는 칸 수 (몸의 가장 얇은 변 기준, 가는 것부터).
const RESOLUTION_CHOICES = (32, 24, 16)
# 이보다 칸이 적으면 양력까지 확인된 격자가 아니다.
const RELIABLE_CELLS_ACROSS_BODY = 30
const AUTO_MAX_HOURS = 0.5
# 칸 하나가 한 단계에 쓰는 시간 (s). 클라우드 CPU에서 잰 2.1~2.5 µs의 위쪽 값.
const SECONDS_PER_CELL_STEP = 2.5e-6
# 축마다 가장 큰 속도의 합 / 기준 속도. 원기둥과 구의 계산에서 2.0~2.3이다.
const SPEED_SUM_FACTOR = 2.2
# 정상 해석이 멈출 때까지의 시간 (영역 통과 시간의 배수). 구와 원기둥에서 약 2배다.
const STEADY_FLOW_THROUGHS = 2

"""
    automatic_octree_levels(cells_across) -> Int

뿌리 칸까지의 층수. 칸이 24개 이상이면 한 층을 더해 몸에서 먼 칸의 크기를 비슷하게 지킨다.
"""
automatic_octree_levels(cells_across::Real) = cells_across >= 24 - 1e-9 ? AUTO_OCTREE_LEVELS + 1 : AUTO_OCTREE_LEVELS

"""
    octree_root_dims(extent, root_size) -> NTuple{3, Int}

영역의 변 `extent` (m)마다의 뿌리 칸 수 (반올림).
"""
octree_root_dims(extent, root_size::Real) = ntuple(a -> max(1, round(Int, extent[a] / root_size)), 3)

"""
    build_flow_tree(lower, extent, fine_size, levels, band, boxes, shape) -> (tree, root_size, root_dims)

뿌리 칸으로 영역을 덮고 상자 `boxes`와 몸 둘레 `band`겹을 나눈 옥트리.
"""
function build_flow_tree(lower, extent, fine_size::Real, levels::Integer, band::Real, boxes, shape)
    root_size = fine_size * 2^levels
    root_dims = octree_root_dims(extent, root_size)
    tree = Octree(Tuple(lower), root_size, root_dims)
    for box in boxes
        box_level = clamp(round(Int, log2(root_size / Float64(box["cell_size"]))), 0, levels)
        refine_box!(tree, Tuple(Float64.(box["lower"])), Tuple(Float64.(box["upper"])); level=box_level)
    end
    if shape !== nothing
        refine_near_body(tree, shape; max_level=levels, band_cells=band)
    end
    return (tree, root_size, root_dims)
end

"""
    estimated_hours(cells, fine_size, duration, velocity, nu, cfl) -> Float64

예상 계산 시간 (시간) = 칸 수 × 단계 수 × 2.5 µs. 단계 수 = 풀 시간 / Δt, Δt는 `stable_time_step`의 식에
축마다의 최대 속도 합 2.2 U를 넣은 값이다. 컴퓨터에 따라 달라지는 대략값이다.
"""
function estimated_hours(cells::Integer, fine_size::Real, duration::Real, velocity::Real, nu::Real, cfl::Real)
    dt = cfl / (SPEED_SUM_FACTOR * velocity / fine_size + 6 * nu / fine_size^2)
    return cells * (duration / dt) * SECONDS_PER_CELL_STEP / 3600
end

"""
    choose_cells_across(hours_for, max_hours) -> (cells_across, hours, skipped)

예상 시간이 `max_hours` 안인 가장 큰 칸 수를 고른다. 모두 넘으면 가장 작은 16이다.
24개부터 잰다. 24개는 16개보다 층이 하나 많아 먼 칸이 커지므로 16개보다 빠를 수도 있다.
24개가 한계를 넘으면 32개는 만들지 않는다 (층수가 같아 늘 더 오래 걸린다). `skipped`는 처음 한계를 넘은 (칸 수, 시간) 또는 `nothing`이다.
`hours_for(cells_across)`가 예상 시간을 준다.
"""
function choose_cells_across(hours_for, max_hours::Real)
    finest, middle, coarsest = RESOLUTION_CHOICES
    middle_hours = hours_for(middle)
    if middle_hours > max_hours
        return (coarsest, hours_for(coarsest), (middle, middle_hours))
    end
    finest_hours = hours_for(finest)
    if finest_hours > max_hours
        return (middle, middle_hours, (finest, finest_hours))
    end
    return (finest, finest_hours, nothing)
end

"""
    duration_text(hours) -> String

예상 시간을 사람이 읽는 말로: "30초", "12분", "3.2시간".
"""
function duration_text(hours::Real)
    if hours < 1 / 60
        return "$(max(1, round(Int, hours * 3600)))초"
    end
    if hours < 1
        return "$(round(Int, hours * 60))분"
    end
    return "$(round(hours; digits=1))시간"
end

"""
    warn_coarse_body!(log, shape, fine_size) -> log

몸의 가장 얇은 변에 칸이 30개보다 적으면 `grid.resolution` 경고를 남긴다.
"""
function warn_coarse_body!(log::NuriCore.DecisionLog, shape, fine_size::Real)
    if shape === nothing
        return log
    end
    across = minimum(box_extent(bounding_box(shape))) / fine_size
    if across >= RELIABLE_CELLS_ACROSS_BODY
        return log
    end
    # 15.6개 (H/64)까지 3 % 안을 확인했다.
    drag = across >= 15 ? "항력은 3 % 안팎 틀릴 수 있다" : "항력도 3 % 넘게 틀릴 수 있다"
    push!(log, NuriCore.SettingDecision("grid.resolution", round(across; digits=1), :auto,
        "경고: 몸의 가장 얇은 변에 칸이 $(round(across; digits=1))개다. $(drag). 양력처럼 작은 힘은 믿지 않는다. " *
        "양력까지 보려면 칸을 $(first(RESOLUTION_CHOICES))개 (cell_size = $(round(fine_size * across / first(RESOLUTION_CHOICES); sigdigits=3)) m) 둔다"))
    return log
end
