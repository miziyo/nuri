# 2D에서 사용자가 주는 두께는 하중과 에너지의 단위 환산에 쓰는 실제 두께다.
# 3D 격자의 계산 두께는 유동에서 두 칸, 열과 구조에서 한 칸으로 둔다.
struct PlaneDomain
    lower::NTuple{2,Float64}
    upper::NTuple{2,Float64}
    thickness_m::Float64
    h_m::Float64
    span_m::Float64
end

const SIDES = ("x_min","x_max","y_min","y_max")

function finite_number(value, name)
    if !isa(value, Real) || value isa Bool || !isfinite(Float64(value))
        throw(ArgumentError("$(name)에는 유한한 수가 필요합니다."))
    end
    return Float64(value)
end

function positive_number(value, name)
    number = finite_number(value, name)
    if number <= 0
        throw(ArgumentError("$(name)은 양수여야 합니다."))
    end
    return number
end

function pair_values(values, name)
    if !isa(values,Union{Tuple,AbstractVector}) || length(values) != 2
        throw(ArgumentError("$(name)은 x, y 두 값으로 지정합니다."))
    end
    return ntuple(i -> finite_number(values[i], name), 2)
end

function required(table, key)
    if !haskey(table, key)
        throw(ArgumentError("$(key) 입력이 필요합니다."))
    end
    return table[key]
end

function check_keys(table, allowed, label)
    unknown = setdiff(collect(keys(table)), allowed)
    if !isempty(unknown)
        throw(ArgumentError("$(label)에서 지원하지 않는 항목 $(join(unknown, ", "))"))
    end
end

# 분리된 원과 사각형의 가장 짧은 간격. 겹치는 형상은 기존 합집합 또는 차집합 해석에 맡긴다.
function feature_gap(first,second)
    difference = abs.(first["center"] .- second["center"])
    if first["type"] == "circle" && second["type"] == "circle"
        return hypot(difference...)-first["radius"]-second["radius"]
    end
    if first["type"] == "box" && second["type"] == "box"
        offset = max.(0.0,difference .- (first["size"] .+ second["size"])./2)
        return hypot(offset...)
    end
    circle = first["type"] == "circle" ? first : second
    rectangle = first["type"] == "box" ? first : second
    offset = max.(0.0,difference .- rectangle["size"]./2)
    return hypot(offset...)-circle["radius"]
end

function void_distance(item,point)
    offset = ntuple(i -> abs(point[i]-item["center"][i]),2)
    if item["type"] == "circle"
        return hypot(offset...)-item["radius"]
    end
    excess = ntuple(i -> offset[i]-item["size"][i]/2,2)
    exterior = hypot(max(excess[1],0.0),max(excess[2],0.0))
    return exterior + min(maximum(excess),0.0)
end

function plane_mesh_step(width,height,target,physics)
    if physics != :flow
        cells = ceil(Int,height/target-1.e-10)
        return height/cells,"높이를 정수 칸으로 나눴습니다."
    end
    # MAC 다중격자는 두 방향 모두 짝수 칸이어야 한다. 한 단계 세분 범위 안에서
    # 직사각형의 정확한 변 길이를 보존하는 가장 굵은 정사각형 격자를 고른다.
    short = min(width,height)
    long = max(width,height)
    minimum_cells = 2*ceil(Int,short/(2*target)-1.e-10)
    ratio = long/short
    for cells in minimum_cells:2:(2*minimum_cells)
        long_cells = cells*ratio
        if abs(long_cells-2*round(long_cells/2)) <= 128*eps(long_cells)
            return short/cells,"두 변 모두 짝수 칸으로 나누어 영역 크기를 보존했습니다."
        end
    end
    return short/minimum_cells,"짧은 변을 짝수 칸으로 나눴습니다. 긴 변의 실제 끝점은 격자 결정 기록을 따릅니다."
end

function plane_domain(params, log, physics)
    table = required(params,"domain")
    check_keys(table, ("lower","upper","thickness"), "domain")
    lower = pair_values(get(table,"lower",(0.0,0.0)), "domain.lower")
    upper = pair_values(required(table,"upper"), "domain.upper")
    width = upper[1] - lower[1]
    height = upper[2] - lower[2]
    if !isfinite(width) || !isfinite(height) || width <= 0 || height <= 0
        throw(ArgumentError("해석 영역의 폭과 높이는 양수여야 합니다."))
    end
    thickness = positive_number(get(table,"thickness",1.0),"domain.thickness")
    if !haskey(table,"thickness")
        push!(log,NuriCore.SettingDecision("domain.thickness", thickness, :auto, "면 밖 방향 1 m당 결과를 보고합니다."))
    end
    geometry = get(params,"geometry",Dict())
    check_keys(geometry, ("shapes",), "geometry")
    features = get(geometry,"shapes",Any[])
    shortest = min(width,height)
    names = Set{String}()
    for feature in features
        if haskey(feature,"name")
            name = feature["name"]
            if !isa(name,AbstractString) || isempty(strip(name)) || name in names
                throw(ArgumentError("형상 이름은 중복되지 않는 문자열로 지정합니다."))
            end
            push!(names,name)
        end
        kind = get(feature,"type","")
        center = pair_values(required(feature,"center"),"geometry.center")
        if kind == "circle"
            check_keys(feature, ("name","type","center","radius"), "circle")
            radius = positive_number(required(feature,"radius"),"radius")
            half = (radius,radius)
        elseif kind == "box"
            check_keys(feature, ("name","type","center","size"), "box")
            sizes = pair_values(required(feature,"size"),"size")
            half = (sizes[1]/2,sizes[2]/2)
            if minimum(half) <= 0
                throw(ArgumentError("사각형의 두 변 길이는 양수여야 합니다."))
            end
        else
            throw(ArgumentError("평면 형상은 circle 또는 box를 지원합니다."))
        end
        for axis in 1:2
            gap = min(center[axis]-half[axis]-lower[axis], upper[axis]-center[axis]-half[axis])
            if gap <= 0
                throw(ArgumentError("평면 구멍 또는 물체는 해석 영역 안쪽에 있어야 합니다."))
            end
            shortest = min(shortest, 2*half[axis], 2*gap)
        end
    end
    for i in eachindex(features)
        for j in 1:(i-1)
            gap = feature_gap(features[i],features[j])
            if gap > 128*eps(max(width,height))
                shortest = min(shortest,2*gap)
            end
        end
    end
    mesh_name = physics == :flow ? "grid" : "mesh"
    length_name = physics == :solid ? "element_size" : "cell_size"
    settings = get(params,mesh_name,Dict())
    check_keys(settings, (length_name,), mesh_name)
    h = NuriCore.decide_setting!(log, settings, length_name; name="$(mesh_name).$(length_name)") do
        span_cells = physics == :flow ? 32 : 8
        feature_cells = physics == :flow ? 16 : 6
        target = min(min(width,height)/span_cells, shortest/feature_cells)
        step,reason = plane_mesh_step(width,height,target,physics)
        (step,"짧은 변 $(span_cells)칸, 형상 폭 $(feature_cells)칸, 분리된 틈 $(feature_cells ÷ 2)칸 이상을 목표로 합니다. $(reason)")
    end
    h_m = positive_number(h, "$(mesh_name).$(length_name)")
    span = physics == :flow ? 2*h_m : h_m
    push!(log, NuriCore.SettingDecision("grid.computational_span", span, :auto,
        physics == :flow ? "미끄럼 대칭면 사이에 MAC 격자 두 겹을 둡니다." : "한 겹의 3D 요소로 면 내 거동을 계산합니다."))
    return PlaneDomain(lower,upper,thickness,h_m,span)
end

function solid_profile(domain, features)
    lower = domain.lower
    upper = domain.upper
    span = domain.span_m
    center = ((lower[1]+upper[1])/2, (lower[2]+upper[2])/2, span/2)
    block = Geo.Box(center, (upper[1]-lower[1], upper[2]-lower[2], span))
    shape = block
    for feature in features
        xy = feature["center"]
        center_3d = (xy[1],xy[2],span/2)
        if feature["type"] == "circle"
            void = Geo.Cylinder(center_3d,(0.,0.,1.),feature["radius"],4*span)
        else
            size = feature["size"]
            void = Geo.Box(center_3d,(size[1],size[2],4*span))
        end
        shape = Geo.ShapeDifference(shape,void)
    end
    return shape
end

function wall_axis(face)
    position = findfirst(==(face),SIDES)
    if position === nothing
        throw(ArgumentError("평면 경계는 $(join(SIDES,", ")) 중 하나를 선택합니다."))
    end
    return (position+1) ÷ 2, isodd(position)
end

function interior_point(domain, shape, coordinates)
    xy = pair_values(coordinates,"point")
    point = (xy[1],xy[2],domain.span_m/2)
    tolerance = 64 * eps(Float64) * max(maximum(abs, xy),domain.h_m)
    if Geo.signed_distance(shape,point) > tolerance
        throw(ArgumentError("요청한 좌표가 물체 밖 또는 구멍 안에 있습니다."))
    end
    return point
end
