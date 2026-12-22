# 케이스 파일로 형상 준비 (형상 → defeaturing → 옥트리 → 잘린 칸)를 실행한다.
# 설정마다 "auto"를 쓸 수 있고, 툴이 고른 값과 이유를 기록한다.

"""
    PreparedGrid3D

`grid3d_prepare` 솔버의 결과. 형상, 잘린 칸 격자, 판단 기록, 특징 찾기 결과 (없으면 `nothing`)를 가진다.
"""
struct PreparedGrid3D
    shape::Shape
    grid::CutCellGrid
    decisions::NuriCore.DecisionLog
    feature_scan::Union{Nothing, FeatureScan}
    removed_features::Vector{Int}
end

const DEFAULT_ROOT_CELLS = 8
const SURFACE_CELLS_ACROSS = 4
const MAX_EXTRA_LEVELS = 3

"""
    prepare_grid3d(shape; grid=Dict(), defeaturing=Dict(), protected=ProtectedRegion[],
                   log=DecisionLog()) -> PreparedGrid3D

형상 준비의 Julia API. `grid`와 `defeaturing`은 케이스 파일의 표와 같은 키를 가진 사전이다.

`grid` 키 (모두 `"auto"` 가능, 기본 `"auto"`):
- `root_cells`: 가장 긴 변의 뿌리 칸 수. 자동: 8.
- `surface_level`: 경계 칸의 최소 단계. 자동: 가장 얇은 변에 경계 칸이 4개 이상 들어가는 단계.
- `max_level`: 최대 단계. 자동: 매끄러운 경계의 곡률 κ에서 h κ ≤ `curvature_tolerance`가 되는 단계
  (surface_level + 3 이하). 뾰족한 모서리 칸 (`is_sharp_edge`)은 이 계산에서 뺀다.
- `curvature_tolerance`: 기본 0.5. `aggregation_threshold`: 기본 0.25. `samples_per_axis`: 기본 8.

`defeaturing` 키:
- `mode`: `"off"`, `"suggest"` (기본), `"auto"` (함정 벤치마크 통과 전에는 추천만).
- `feature_radius`: 지름 2r보다 얇은 특징을 찾는다. 자동: r = 경계 칸 크기 (경계 칸 2개보다 얇으면 표면 단계로 풀 수 없다).
"""
function prepare_grid3d(shape::Shape; grid::AbstractDict=Dict{String, Any}(),
                        defeaturing::AbstractDict=Dict{String, Any}(),
                        protected::Vector{ProtectedRegion}=ProtectedRegion[],
                        log::NuriCore.DecisionLog=NuriCore.DecisionLog())
    body_box = bounding_box(shape)
    extent = box_extent(body_box)
    longest_m = maximum(extent)
    thinnest_m = minimum(extent)
    if isnan(thinnest_m) || thinnest_m <= 0
        throw(ArgumentError("shape bounding box must have positive size, got $(extent)"))
    end

    root_cells = NuriCore.decide_setting!(log, grid, "root_cells"; name="grid.root_cells") do
        (DEFAULT_ROOT_CELLS, "가장 긴 변 $(round(longest_m; sigdigits=4)) m를 뿌리 칸 $(DEFAULT_ROOT_CELLS)개로 나눔")
    end
    root_size_m = longest_m / root_cells
    surface_level = NuriCore.decide_setting!(log, grid, "surface_level"; name="grid.surface_level") do
        level = 0
        while root_size_m / 2^level > thinnest_m / SURFACE_CELLS_ACROSS
            level += 1
        end
        h = root_size_m / 2^level
        (level, "가장 얇은 변 $(round(thinnest_m; sigdigits=4)) m에 경계 칸이 $(SURFACE_CELLS_ACROSS)개 이상 (h = $(round(h; sigdigits=4)) m)")
    end
    curvature_tolerance = Float64(get(grid, "curvature_tolerance", 0.5))
    aggregation_threshold = Float64(get(grid, "aggregation_threshold", 0.25))
    samples_per_axis = Int(get(grid, "samples_per_axis", 8))
    margin_m = root_size_m / 2^surface_level
    domain = expand_box(body_box, margin_m)

    # defeaturing: 격자를 만들기 전에 형상을 정한다 (지운 특징이 세분화를 부르지 않게).
    mode = get(defeaturing, "mode", "suggest")
    feature_scan = nothing
    removed = Int[]
    working_shape = shape
    if mode != "off"
        surface_h = root_size_m / 2^surface_level
        feature_radius = NuriCore.decide_setting!(log, defeaturing, "feature_radius"; name="defeaturing.feature_radius") do
            (surface_h, "두께가 경계 칸 2개 ($(round(2 * surface_h; sigdigits=4)) m)보다 얇은 특징을 찾음: 이보다 얇으면 더 잘게 나눠야 함")
        end
        feature_scan = detect_features(shape; feature_radius_m=feature_radius, protected=protected)
        removed = plan_defeaturing!(log, feature_scan, mode)
        if !isempty(removed)
            working_shape = defeature(feature_scan, removed)
        end
    else
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "off", :user, "사용자가 defeaturing을 끔"))
    end

    max_level = NuriCore.decide_setting!(log, grid, "max_level"; name="grid.max_level") do
        automatic_max_level(working_shape, domain, root_size_m, surface_level, curvature_tolerance)
    end
    tree = build_octree(working_shape, domain, root_size_m; surface_level=surface_level, max_level=max_level,
                        curvature_tolerance=curvature_tolerance)
    cut_grid = cut_cell_grid(working_shape, tree; samples_per_axis=samples_per_axis,
                             aggregation_threshold=aggregation_threshold)
    counts = count_states(cut_grid)
    if counts.isolated > 0
        push!(log, NuriCore.SettingDecision("grid.isolated_fragments", counts.isolated, :auto,
            "이웃과 합칠 수 없는 고립 조각 칸이 있음: 형상 조각이 칸보다 작음. max_level을 올리거나 defeaturing을 검토"))
    end
    return PreparedGrid3D(working_shape, cut_grid, log, feature_scan, removed)
end

# 표면 단계까지 만든 격자의 경계 칸에서 매끄러운 곡률의 최댓값을 구해 최대 단계를 정한다.
function automatic_max_level(shape, domain, root_size_m, surface_level, curvature_tolerance)
    tree = build_octree(shape, domain, root_size_m; surface_level=surface_level, max_level=surface_level,
                        curvature_tolerance=curvature_tolerance)
    surface_h = root_size_m / 2^surface_level
    smooth_curvature = 0.0
    sharp_cells = 0
    for key in leaf_keys(tree)
        center = cell_center(tree, key)
        h = cell_size(tree, key)
        if !may_be_cut(shape, center, h)
            continue
        end
        curvature = surface_curvature(shape, center, h)
        if is_sharp_edge(shape, center, h)
            sharp_cells += 1
        else
            smooth_curvature = max(smooth_curvature, curvature)
        end
    end
    cap = surface_level + MAX_EXTRA_LEVELS
    level = surface_level
    while level < cap && (root_size_m / 2^level) * smooth_curvature > curvature_tolerance
        level += 1
    end
    h = root_size_m / 2^level
    reason = "매끄러운 경계의 최대 곡률 κ = $(round(smooth_curvature; sigdigits=3)) 1/m, h κ ≤ $(curvature_tolerance)가 되도록 h = $(round(h; sigdigits=4)) m"
    if level == cap && h * smooth_curvature > curvature_tolerance
        reason *= " (상한 surface_level + $(MAX_EXTRA_LEVELS)에 걸림)"
    end
    if sharp_cells > 0
        reason *= "; 뾰족한 모서리 칸 $(sharp_cells)개는 이 단계까지 나뉨"
    end
    return (level, reason)
end

"""
    run_grid3d_prepare_case(case) -> PreparedGrid3D

케이스 파일 표: `[geometry]` (`NuriGeometry.shape_from_table`), `[[protect]]` (이름 `name`과 기본 도형 하나),
`[grid]`, `[defeaturing]`, `[output]` (`vtk` 경로, 선택).
"""
function run_grid3d_prepare_case(case::NuriCore.Case)
    params = case.params
    if !haskey(params, "geometry")
        throw(ArgumentError("grid3d_prepare needs a [geometry] table"))
    end
    log = NuriCore.DecisionLog()
    shape = shape_from_table(params["geometry"]; log=log)
    protected = ProtectedRegion[]
    for entry in get(params, "protect", Any[])
        name = get(entry, "name", "protect $(length(protected) + 1)")
        push!(protected, ProtectedRegion(name, NuriGeometry.primitive_from_table(entry)))
    end
    result = prepare_grid3d(shape; grid=get(params, "grid", Dict{String, Any}()),
                            defeaturing=get(params, "defeaturing", Dict{String, Any}()),
                            protected=protected, log=log)
    output = get(params, "output", Dict{String, Any}())
    if haskey(output, "vtk")
        write_vtk(output["vtk"], result.grid)
    end
    return result
end

"""
    grid3d_summary(result) -> String

칸 수, 형상 안 부피, 판단 기록을 사람이 읽는 문자열로 만든다.
"""
function grid3d_summary(result::PreparedGrid3D)
    counts = count_states(result.grid)
    levels = [key.level for key in result.grid.cells]
    lines = String[
        "Cells: $(length(result.grid.cells)) (inside $(counts.inside), cut $(counts.cut), outside $(counts.outside))",
        "Levels: $(minimum(levels))..$(maximum(levels))",
        "Small cut cells aggregated: $(counts.small), isolated: $(counts.isolated)",
        "Volume: $(round(active_volume(result.grid); sigdigits=6)) m^3",
        "Decisions:",
        NuriCore.decision_report(result.decisions),
    ]
    return join(lines, "\n")
end

function __init__()
    NuriCore.register_solver!("grid3d_prepare", run_grid3d_prepare_case; summary=grid3d_summary)
end
