# 작은 특징(얇은 돌기·리브, 작은 구멍·홈)을 찾고, 보호 규칙을 적용하고, 지운 형상을 만든다.
# 방법: 표본 격자 위의 형태학 열기(돌기)와 닫기(구멍). 반지름 r보다 가는 부분이 특징이다.

"""
    FeatureRecord

찾은 특징 하나의 기록.

- `id`: 번호 (1부터).
- `kind`: `:protrusion` (얇은 돌기·리브. 지우면 깎음) 또는 `:cavity` (작은 구멍·홈. 지우면 메움).
- `volume_m3`: 특징 부피 (표본 점 수 × h³).
- `depth_m`: 특징의 깊이 (지운 뒤 남는 형상에서 가장 먼 특징 점까지의 거리).
- `centroid`, `box`: 무게중심과 담는 상자 (m).
- `protected`: 보호 규칙에 걸렸으면 참. 보호된 특징은 지우지 않는다.
- `protection_reason`: 보호 이유 (없으면 빈 문자열).
"""
struct FeatureRecord
    id::Int
    kind::Symbol
    volume_m3::Float64
    depth_m::Float64
    centroid::Point3
    box::BoundingBox
    protected::Bool
    protection_reason::String
end

"""
    ProtectedRegion(name, shape)

보호 영역. 하중·구속·접촉 면, 목표값 영역, 사용자가 표시한 곳이다.
이 영역에서 보호 거리 안에 있는 특징은 지우지 않는다.
"""
struct ProtectedRegion
    name::String
    shape::Shape
end

"""
    FeatureScan

특징 찾기 결과. 표본 격자, 안 표시, 특징 번호 배열 (0 = 특징 아님), 특징 목록을 가진다.
"""
struct FeatureScan
    shape::Shape
    grid::SampleGrid
    inside::BitArray{3}
    labels::Array{Int, 3}
    features::Vector{FeatureRecord}
    feature_radius_m::Float64
end

# 직각 모서리를 열기·닫기로 둥글게 할 때 생기는 깊이는 최대 (√3 − 1) r ≈ 0.73 r이다 (꼭짓점).
# 표본 격자의 계단 오차가 최대 약 2h를 더하므로, 깊이 ≥ 0.73 r + 2h인 부분만 특징으로 본다.
# 그보다 얕은 돌기·홈은 모서리 둥글림과 구별하지 않는다.
const CORNER_DEPTH_FACTOR = sqrt(3.0) - 1.0
const DEPTH_MARGIN_SPACINGS = 2.0

"""
    detect_features(shape; feature_radius_m, spacing_m=feature_radius_m/3,
                    protected=ProtectedRegion[], protection_margin_m=feature_radius_m,
                    max_points=8_000_000) -> FeatureScan

반지름 r = `feature_radius_m`보다 가는 특징을 찾는다.

1. 표본 격자 (간격 h)에서 안 표시 I = {φ ≤ 0}를 만든다.
2. 열기: 깎인 집합 E = {x ∈ I : d(x, 밖) ≥ r + h/2}, 열린 집합 O = {x ∈ I : d(x, E) ≤ r + h/2}.
   돌기 후보 = I \\ O (지름 2r 공이 들어가지 않는 부분).
3. 닫기: 밖 집합에 같은 열기를 한다. 구멍 후보 = (밖) \\ (밖을 연 집합).
4. 후보 점의 깊이 = 남는 집합까지의 거리. 깊이 ≥ (√3 − 1) r + 2h인 점 (핵)이 있어야 특징이다.
   직각 모서리 둥글림의 깊이는 (√3 − 1) r ≈ 0.73 r 이하이고, 2h는 표본 격자의 계단 오차 여유다.
5. 핵에서 2r 안의 후보 점을 6-이웃 연결 성분으로 묶어 특징 하나로 한다.
6. 보호: 특징 점 가운데 하나라도 보호 영역에서 `protection_margin_m` 안에 있으면 보호한다.

한계: 깊이가 0.73 r + 2h보다 얕은 돌기·홈과 h보다 작은 특징은 찾지 못한다.
"""
function detect_features(shape::Shape; feature_radius_m::Real, spacing_m::Real=feature_radius_m / 3,
                         protected::Vector{ProtectedRegion}=ProtectedRegion[],
                         protection_margin_m::Real=feature_radius_m, max_points::Integer=8_000_000)
    r = Float64(feature_radius_m)
    h = Float64(spacing_m)
    if isnan(r) || r <= 0
        throw(ArgumentError("feature radius must be positive, got $(r)"))
    end
    if isnan(h) || h <= 0 || h > r
        throw(ArgumentError("sample spacing must be in (0, feature radius], got $(h)"))
    end
    if protection_margin_m < 0
        throw(ArgumentError("protection margin must be nonnegative, got $(protection_margin_m)"))
    end
    # 밖 영역을 열 때 영역 경계가 구멍처럼 보이지 않도록 2r + 2h만큼 넓힌다.
    domain = expand_box(bounding_box(shape), 2 * r + 2 * h)
    grid = SampleGrid(domain, h; max_points=max_points)
    values = sample_signed_distance(shape, grid)
    inside = BitArray(values .<= 0.0)
    outside = .!inside
    threshold = r + h / 2

    protrusion_candidates, protrusion_depth = thin_parts(inside, outside, threshold, h)
    cavity_candidates, cavity_depth = thin_parts(outside, inside, threshold, h)

    labels = zeros(Int, grid.dims)
    features = FeatureRecord[]
    for (kind, candidates, depth) in ((:protrusion, protrusion_candidates, protrusion_depth),
                                      (:cavity, cavity_candidates, cavity_depth))
        core = BitArray(candidates .& (depth .>= CORNER_DEPTH_FACTOR * r + DEPTH_MARGIN_SPACINGS * h))
        if !any(core)
            continue
        end
        near_core = distance_to_set(core, h) .<= 2 * r
        region = BitArray(candidates .& near_core)
        for component in connected_components(region)
            if !any(index -> core[index], component)
                continue
            end
            feature_id = length(features) + 1
            for index in component
                labels[index] = feature_id
            end
            push!(features, feature_record(feature_id, kind, component, depth, grid, protected, protection_margin_m))
        end
    end
    return FeatureScan(shape, grid, inside, labels, features, r)
end

# 집합 A의 열기에서 빠지는 부분과 그 깊이를 구한다. B는 A의 여집합이다.
function thin_parts(set_a::BitArray{3}, set_b::BitArray{3}, threshold_m::Float64, h::Float64)
    distance_to_b = distance_to_set(set_b, h)
    eroded = BitArray(set_a .& (distance_to_b .>= threshold_m))
    distance_to_eroded = distance_to_set(eroded, h)
    opened = BitArray(set_a .& (distance_to_eroded .<= threshold_m))
    candidates = BitArray(set_a .& .!opened)
    # 깊이: 후보 점에서 남는 집합 (열린 집합)까지의 거리
    depth = distance_to_set(opened, h)
    return candidates, depth
end

function connected_components(mask::BitArray{3})
    dims = size(mask)
    visited = falses(dims)
    components = Vector{Vector{CartesianIndex{3}}}()
    neighbor_steps = (CartesianIndex(1, 0, 0), CartesianIndex(-1, 0, 0), CartesianIndex(0, 1, 0),
                      CartesianIndex(0, -1, 0), CartesianIndex(0, 0, 1), CartesianIndex(0, 0, -1))
    bounds = CartesianIndices(dims)
    for start in bounds
        if !mask[start] || visited[start]
            continue
        end
        component = CartesianIndex{3}[]
        queue = [start]
        visited[start] = true
        while !isempty(queue)
            current = pop!(queue)
            push!(component, current)
            for step in neighbor_steps
                neighbor = current + step
                if neighbor in bounds && mask[neighbor] && !visited[neighbor]
                    visited[neighbor] = true
                    push!(queue, neighbor)
                end
            end
        end
        push!(components, component)
    end
    return components
end

function feature_record(feature_id, kind, component, depth, grid, protected, margin_m)
    h = grid.spacing_m
    sum_point = (0.0, 0.0, 0.0)
    lo = (Inf, Inf, Inf)
    hi = (-Inf, -Inf, -Inf)
    max_depth = 0.0
    for index in component
        point = grid_point(grid, index[1], index[2], index[3])
        sum_point = add3(sum_point, point)
        lo = min.(lo, point)
        hi = max.(hi, point)
        max_depth = max(max_depth, depth[index])
    end
    centroid = scale3(sum_point, 1 / length(component))
    is_protected = false
    reason = ""
    for region in protected
        for index in component
            point = grid_point(grid, index[1], index[2], index[3])
            if signed_distance(region.shape, point) <= margin_m
                is_protected = true
                reason = "보호 영역 '$(region.name)'에서 $(margin_m) m 안"
                break
            end
        end
        if is_protected
            break
        end
    end
    return FeatureRecord(feature_id, kind, length(component) * h^3, max_depth, centroid,
                         BoundingBox(lo, hi), is_protected, reason)
end

"""
    defeature(scan, feature_ids) -> Shape

고른 특징을 지운 형상. 원래 형상의 정확한 거리는 특징 밖에서 그대로 둔다.

- 돌기: 깎을 영역 P (특징 점 + 맞닿은 밖 점)를 빼서 φ' = max(φ, −ψ_P).
- 구멍: 메울 영역 C (특징 점 + 맞닿은 안 점)를 더해서 φ' = min(φ, ψ_C).

ψ는 영역 표시로 만든 표본 거리 (`shape_from_mask`)다. 맞닿은 점을 더하는 것은 영역 경계를 특징 표면
바깥으로 밀어 얇은 껍질이 남지 않게 하기 위해서다. 바뀌는 표면은 특징 근처뿐이고 그곳의 정확도는 h 수준이다.
보호된 특징을 고르면 `ArgumentError`를 던진다.
"""
function defeature(scan::FeatureScan, feature_ids)
    selected = Set{Int}()
    for feature_id in feature_ids
        if feature_id < 1 || feature_id > length(scan.features)
            throw(ArgumentError("unknown feature id $(feature_id)"))
        end
        feature = scan.features[feature_id]
        if feature.protected
            throw(ArgumentError("feature $(feature_id) is protected: $(feature.protection_reason)"))
        end
        push!(selected, feature_id)
    end
    protrusion_mask = falses(scan.grid.dims)
    cavity_mask = falses(scan.grid.dims)
    for index in eachindex(scan.labels)
        label = scan.labels[index]
        if label in selected
            if scan.features[label].kind == :cavity
                cavity_mask[index] = true
            else
                protrusion_mask[index] = true
            end
        end
    end
    result = scan.shape
    if any(protrusion_mask)
        region = grow_into(protrusion_mask, .!scan.inside; cover_cells=true)
        result = ShapeDifference(result, shape_from_mask(scan.grid, region))
    end
    if any(cavity_mask)
        region = grow_into(cavity_mask, scan.inside)
        result = ShapeUnion(result, shape_from_mask(scan.grid, region))
    end
    return result
end

# 돌기를 뺄 때는 3선형 보간에 쓰이는 모든 인접 칸의 바깥 꼭짓점을 덮는다.
# 면 이웃만 채우면 모서리와 꼭짓점 근처에서 보간된 절삭 경계가 안으로 들어와
# 분리된 얇은 재료 조각을 남길 수 있다. 선택하지 않은 내부 표본은 확장하지 않는다.
function grow_into(mask::BitArray{3}, allowed::BitArray{3}; cover_cells::Bool=false)
    grown = copy(mask)
    bounds = CartesianIndices(mask)
    axial = (CartesianIndex(1, 0, 0), CartesianIndex(-1, 0, 0), CartesianIndex(0, 1, 0),
             CartesianIndex(0, -1, 0), CartesianIndex(0, 0, 1), CartesianIndex(0, 0, -1))
    steps = cover_cells ? CartesianIndices((-1:1, -1:1, -1:1)) : axial
    for index in bounds
        if !mask[index]
            continue
        end
        for step in steps
            neighbor = index + step
            if neighbor in bounds && allowed[neighbor]
                grown[neighbor] = true
            end
        end
    end
    return grown
end

"""
    DefeaturingPolicy

defeaturing 동작 방식. 케이스 파일 `defeaturing.mode`의 값이다.

- `"off"`: 찾지도 지우지도 않는다.
- `"suggest"`: 찾아서 지울 후보를 추천만 한다 (형상은 그대로).
- `"auto"`: 찾아서, 보호되지 않고 추정 영향이 문턱보다 작은 특징만 지운다.
  영향 추정이 없거나 함정 벤치마크를 통과하기 전 (`AUTO_DEFEATURING_VALIDATED = false`)에는 `"suggest"`로 낮춘다.
"""
const DEFEATURING_MODES = ("off", "suggest", "auto")

"""
    AUTO_DEFEATURING_VALIDATED

자동 defeaturing이 함정 벤치마크 (작지만 중요한 특징을 지우지 않음, 추정 영향이 실제 영향과 맞음)를
통과했는지 표시한다. 영향 추정은 해석 작업에서 만든다. 통과 전에는 `false`로 두고 추천만 한다.
작업 102 (NuriHeat3D)의 `benchmarks/bench_heat3d_defeaturing.jl`을 통과하여 켰다.
"""
const AUTO_DEFEATURING_VALIDATED = true

"""
    FeatureImpact(estimate, reliable)

특징 하나를 지웠을 때의 추정 영향. `estimate`는 목표값의 상대 변화 |Q(원래) − Q(지움)| / |Q(원래)| (무차원),
`reliable`은 추정을 믿을 수 있는지 (예: 추정의 보증 조건을 만족하는지)다. 해석 작업이 쌍대 해로 계산한다.
"""
struct FeatureImpact
    estimate::Float64
    reliable::Bool
    function FeatureImpact(estimate::Real, reliable::Bool)
        if isnan(estimate) || estimate < 0
            throw(ArgumentError("feature impact estimate must be nonnegative, got $(estimate)"))
        end
        return new(Float64(estimate), reliable)
    end
end

"""
    plan_defeaturing!(log, scan, mode; impacts=nothing, impact_threshold=0.01) -> Vector{Int}

특징마다 판단을 `log`에 기록하고, 실제로 지울 특징 번호를 반환한다.
원칙: 크기로 지우지 않고 영향으로 지운다. 모르면 지우지 않는다.

- `impacts`: 특징 번호 → `FeatureImpact`. 없으면 (`nothing`) 영향을 모르는 것이다.
- `"auto"`는 `impacts`가 있고 `AUTO_DEFEATURING_VALIDATED`가 참일 때만 지운다. 아니면 `"suggest"`로 낮추고 이유를 기록한다.
- 보호된 특징: 언제나 남긴다 (보호 이유 기록).
- `"auto"`에서 보호되지 않은 특징: 추정 영향이 있고, 믿을 수 있고, `impact_threshold`보다 작을 때만 지운다.
  하나라도 아니면 남기고 그 이유를 기록한다.
- `"suggest"`: 보호되지 않은 특징을 지울 후보로 추천한다. 추정 영향이 있으면 함께 기록한다.
"""
function plan_defeaturing!(log::NuriCore.DecisionLog, scan::FeatureScan, mode::AbstractString;
                           impacts::Union{Nothing, AbstractDict{Int, FeatureImpact}}=nothing,
                           impact_threshold::Real=0.01)
    return decide_defeaturing!(log, scan, mode, impacts, impact_threshold, AUTO_DEFEATURING_VALIDATED)
end

# 판단 본체. `validated`는 시험에서만 바꾼다 (공개 경로는 언제나 AUTO_DEFEATURING_VALIDATED).
function decide_defeaturing!(log, scan, mode, impacts, impact_threshold, validated::Bool)
    if mode ∉ DEFEATURING_MODES
        throw(ArgumentError("defeaturing mode must be one of $(DEFEATURING_MODES), got $(repr(mode))"))
    end
    if isnan(impact_threshold) || impact_threshold <= 0
        throw(ArgumentError("impact threshold must be positive, got $(impact_threshold)"))
    end
    applied_mode = mode
    if mode == "auto" && impacts === nothing
        applied_mode = "suggest"
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "suggest", :auto,
            "영향 추정이 없어 자동으로 지우지 않고 추천만 합니다"))
    elseif mode == "auto" && !validated
        applied_mode = "suggest"
        push!(log, NuriCore.SettingDecision("defeaturing.mode", "suggest", :auto,
            "자동 지우기는 함정 벤치마크를 통과하기 전이라 추천만 합니다"))
    end
    removed = Int[]
    if applied_mode == "off"
        return removed
    end
    for feature in scan.features
        name = "feature.$(feature.id)"
        description = feature_description(feature)
        impact = impacts === nothing ? nothing : get(impacts, feature.id, nothing)
        estimate = impact === nothing ? nothing : impact.estimate
        if feature.protected
            push!(log, NuriCore.SettingDecision(name, "keep", :auto, "$(description); 남김: $(feature.protection_reason)"; estimate=estimate))
        elseif applied_mode == "suggest"
            note = impact === nothing ? "지울 후보 (영향 추정 전)" : "지울 후보"
            push!(log, NuriCore.SettingDecision(name, "remove", :suggest, "$(description); $(note)"; estimate=estimate))
        elseif impact === nothing
            push!(log, NuriCore.SettingDecision(name, "keep", :auto, "$(description); 남김: 영향 추정 없음"))
        elseif !impact.reliable
            push!(log, NuriCore.SettingDecision(name, "keep", :auto, "$(description); 남김: 영향 추정을 믿을 수 없음"; estimate=estimate))
        elseif impact.estimate >= impact_threshold
            percent = round(100 * impact_threshold; sigdigits=2)
            push!(log, NuriCore.SettingDecision(name, "keep", :auto, "$(description); 남김: 추정 영향이 문턱 $(percent)% 이상"; estimate=estimate))
        else
            push!(log, NuriCore.SettingDecision(name, "remove", :auto, "$(description); 지움"; estimate=estimate))
            push!(removed, feature.id)
        end
    end
    return removed
end

function feature_description(feature::FeatureRecord)
    kind_text = feature.kind == :protrusion ? "얇은 돌기" : "작은 구멍·홈"
    centroid = round.(feature.centroid; sigdigits=4)
    volume = round(feature.volume_m3; sigdigits=3)
    depth = round(feature.depth_m; sigdigits=3)
    return "$(kind_text), 중심 $(centroid) m, 부피 $(volume) m³, 깊이 $(depth) m"
end
