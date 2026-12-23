# STEP 기록을 단위, 곡선, 곡면으로 해석한다 (ISO 10303-42 기하).
# 길이는 읽는 자리에서 바로 m로 바꾸므로 뒤 단계는 단위를 몰라도 된다.

"""
    StepFile

읽은 STEP 파일. `instances`는 번호 → 기록 목록, `path`는 파일의 자리다 (다른 파일을 가리키는 조립품이 쓴다).
"""
struct StepFile
    path::String
    instances::Dict{Int, Vector{StepRecord}}
end

"""
    StepUnits(length_m, angle_rad)

기록 하나가 쓰는 단위: 길이 단위 하나의 m 값과 각도 단위 하나의 rad 값.
"""
struct StepUnits
    length_m::Float64
    angle_rad::Float64
end

function step_records(file::StepFile, reference::StepReference)
    records = get(file.instances, reference.id, nothing)
    if records === nothing
        throw(ArgumentError("STEP file refers to missing record #$(reference.id)"))
    end
    return records
end

function find_record(records::Vector{StepRecord}, name::AbstractString)
    for record in records
        if record.name == name
            return record
        end
    end
    return nothing
end

has_record(records::Vector{StepRecord}, name::AbstractString) = find_record(records, name) !== nothing

# 단순 기록 하나만 있을 때의 기록. 복합 기록이면 첫 기록이다.
main_record(file::StepFile, reference::StepReference) = step_records(file, reference)[1]

is_true(value) = value isa StepEnumeration && value.name == "T"

step_number(value::Real) = Float64(value)
step_number(value::StepRecord) = step_number(value.arguments[1])
step_number(value) = throw(ArgumentError("STEP file: expected a number, got $(value)"))

function unsupported_entity(kind::AbstractString, reference::StepReference, records)
    names = join([record.name for record in records], " + ")
    throw(ArgumentError("STEP $(kind) #$(reference.id) of type $(names) is not supported"))
end

# --- 단위 -------------------------------------------------------------------

const SI_PREFIXES = Dict("EXA" => 1e18, "PETA" => 1e15, "TERA" => 1e12, "GIGA" => 1e9, "MEGA" => 1e6, "KILO" => 1e3,
                         "HECTO" => 1e2, "DECA" => 1e1, "DECI" => 1e-1, "CENTI" => 1e-2, "MILLI" => 1e-3,
                         "MICRO" => 1e-6, "NANO" => 1e-9, "PICO" => 1e-12, "FEMTO" => 1e-15, "ATTO" => 1e-18)

# 단위 하나의 SI 값. SI_UNIT은 접두어, CONVERSION_BASED_UNIT은 다른 단위의 몇 배인지로 정해진다.
function unit_value(file::StepFile, reference::StepReference)
    records = step_records(file, reference)
    si_unit = find_record(records, "SI_UNIT")
    if si_unit !== nothing
        prefix = si_unit.arguments[end - 1]
        return prefix isa StepEnumeration ? SI_PREFIXES[prefix.name] : 1.0
    end
    conversion = find_record(records, "CONVERSION_BASED_UNIT")
    if conversion !== nothing
        measure = main_record(file, conversion.arguments[end])
        measure_records = step_records(file, conversion.arguments[end])
        with_unit = find_record(measure_records, "MEASURE_WITH_UNIT")
        arguments = with_unit === nothing ? measure.arguments : with_unit.arguments
        return step_number(arguments[1]) * unit_value(file, arguments[2])
    end
    unsupported_entity("unit", reference, records)
end

"""
    context_units(file, context) -> StepUnits

표현 문맥 (GLOBAL_UNIT_ASSIGNED_CONTEXT)의 단위. 길이 단위가 없으면 STEP 관례대로 mm로 본다.
"""
function context_units(file::StepFile, context)
    length_m = 1e-3
    angle_rad = 1.0
    if context isa StepReference && haskey(file.instances, context.id)
        assigned = find_record(step_records(file, context), "GLOBAL_UNIT_ASSIGNED_CONTEXT")
        if assigned !== nothing
            for unit in assigned.arguments[end]
                records = step_records(file, unit)
                if has_record(records, "LENGTH_UNIT")
                    length_m = unit_value(file, unit)
                elseif has_record(records, "PLANE_ANGLE_UNIT")
                    angle_rad = unit_value(file, unit)
                end
            end
        end
    end
    return StepUnits(length_m, angle_rad)
end

# --- 점, 방향, 좌표계 ----------------------------------------------------------

function read_point(file::StepFile, units::StepUnits, reference::StepReference)
    record = find_record(step_records(file, reference), "CARTESIAN_POINT")
    if record === nothing
        unsupported_entity("point", reference, step_records(file, reference))
    end
    coordinates = step_number.(record.arguments[end])
    while length(coordinates) < 3
        push!(coordinates, 0.0)
    end
    return scale3(point3(coordinates), units.length_m)
end

function read_direction(file::StepFile, reference::StepReference)
    ratios = step_number.(main_record(file, reference).arguments[end])
    while length(ratios) < 3
        push!(ratios, 0.0)
    end
    return point3(ratios)
end

read_optional_direction(file::StepFile, value) = value isa StepReference ? read_direction(file, value) : nothing

"""
    read_frame(file, units, reference) -> AxisFrame

AXIS2_PLACEMENT_3D 또는 AXIS1_PLACEMENT. 축이 없으면 z = (0, 0, 1), x 방향이 없으면 자동으로 고른다.
"""
function read_frame(file::StepFile, units::StepUnits, reference::StepReference)
    record = main_record(file, reference)
    if record.name ∉ ("AXIS2_PLACEMENT_3D", "AXIS1_PLACEMENT")
        unsupported_entity("placement", reference, [record])
    end
    origin = read_point(file, units, record.arguments[2])
    axis = length(record.arguments) >= 3 ? read_optional_direction(file, record.arguments[3]) : nothing
    hint = length(record.arguments) >= 4 ? read_optional_direction(file, record.arguments[4]) : nothing
    if axis === nothing
        axis = (0.0, 0.0, 1.0)
    end
    if hint === nothing
        hint = (1.0, 0.0, 0.0)
    end
    return AxisFrame(origin, axis, hint)
end

# --- 곡선 ---------------------------------------------------------------------

"""
    read_curve(file, units, reference) -> StepCurve

STEP 곡선. 직선, 원, 타원, 쌍곡선, 포물선, B-스플라인 (유리 포함), 꺾은선, 이어 붙인 곡선, 간격 띄운 곡선을 읽는다.
TRIMMED_CURVE는 바탕 곡선, SURFACE_CURVE 류는 3차원 곡선을 쓴다 (모서리 끝은 꼭짓점이 정한다).
"""
function read_curve(file::StepFile, units::StepUnits, reference::StepReference)
    records = step_records(file, reference)
    record = records[1]
    arguments = record.arguments
    if record.name == "LINE"
        origin = read_point(file, units, arguments[2])
        vector = main_record(file, arguments[3])
        return LineCurve(origin, unit3(read_direction(file, vector.arguments[2])))
    elseif record.name == "CIRCLE"
        frame = read_frame(file, units, arguments[2])
        radius = step_number(arguments[3]) * units.length_m
        return EllipseCurve(frame.origin, scale3(frame.x, radius), scale3(frame.y, radius))
    elseif record.name in ("ELLIPSE", "HYPERBOLA")
        frame = read_frame(file, units, arguments[2])
        major = scale3(frame.x, step_number(arguments[3]) * units.length_m)
        minor = scale3(frame.y, step_number(arguments[4]) * units.length_m)
        return record.name == "ELLIPSE" ? EllipseCurve(frame.origin, major, minor) : HyperbolaCurve(frame.origin, major, minor)
    elseif record.name == "PARABOLA"
        frame = read_frame(file, units, arguments[2])
        return ParabolaCurve(frame.origin, frame.x, frame.y, step_number(arguments[3]) * units.length_m)
    elseif record.name == "POLYLINE"
        return PolylineCurve([read_point(file, units, point) for point in arguments[2]])
    elseif record.name in ("TRIMMED_CURVE", "SURFACE_CURVE", "SEAM_CURVE", "INTERSECTION_CURVE")
        return read_curve(file, units, arguments[2])
    elseif record.name in COMPOSITE_CURVE_TYPES
        return CompositeCurve(composite_pieces(file, units, reference))
    elseif record.name == "OFFSET_CURVE_3D"
        base = read_curve(file, units, arguments[2])
        return OffsetCurve(base, step_number(arguments[3]) * units.length_m, unit3(read_direction(file, arguments[5])))
    elseif any(part -> occursin("B_SPLINE_CURVE", part.name), records) || record.name in ("BEZIER_CURVE", "UNIFORM_CURVE", "QUASI_UNIFORM_CURVE")
        return read_bspline_curve(file, units, reference, records)
    end
    unsupported_entity("curve", reference, records)
end

const COMPOSITE_CURVE_TYPES = ("COMPOSITE_CURVE", "COMPOSITE_CURVE_ON_SURFACE", "BOUNDARY_CURVE", "OUTER_BOUNDARY_CURVE")

# COMPOSITE_CURVE(이름, 조각 목록, 교차 여부). 조각은 COMPOSITE_CURVE_SEGMENT(이음, 같은 방향, 바탕 곡선)이다.
function composite_pieces(file::StepFile, units::StepUnits, reference::StepReference)
    pieces = CurvePiece[]
    for segment in main_record(file, reference).arguments[2]
        records = step_records(file, segment)
        record = something(find_record(records, "COMPOSITE_CURVE_SEGMENT"), records[1])
        parent = bounded_pieces(file, units, record.arguments[3])
        append!(pieces, is_true(record.arguments[2]) ? parent : reverse!(map(reverse_piece, parent)))
    end
    if isempty(pieces)
        throw(ArgumentError("STEP composite curve #$(reference.id) has no segments"))
    end
    return pieces
end

"""
    bounded_pieces(file, units, reference) -> Vector{CurvePiece}

시작과 끝이 정해진 곡선을 조각 목록으로 읽는다. 끝이 없는 곡선은 TRIMMED_CURVE로 잘려 있어야 한다.
"""
function bounded_pieces(file::StepFile, units::StepUnits, reference::StepReference)
    record = main_record(file, reference)
    if record.name in COMPOSITE_CURVE_TYPES
        return composite_pieces(file, units, reference)
    elseif record.name in ("SURFACE_CURVE", "SEAM_CURVE", "INTERSECTION_CURVE")
        return bounded_pieces(file, units, record.arguments[2])
    elseif record.name == "TRIMMED_CURVE"
        return [trimmed_piece(file, units, record)]
    end
    curve = read_curve(file, units, reference)
    if curve isa PolylineCurve
        return [CurvePiece(curve, 0.0, Float64(length(curve.points) - 1))]
    elseif curve isa BSplineCurve
        return [CurvePiece(curve, curve.first_parameter, curve.last_parameter)]
    end
    unsupported_entity("unbounded curve segment", reference, [record])
end

# TRIMMED_CURVE(이름, 바탕, 시작, 끝, 같은 방향, 우선 표현)
function trimmed_piece(file::StepFile, units::StepUnits, record::StepRecord)
    curve = read_curve(file, units, record.arguments[2])
    t0, t1 = map(trim -> trim_parameter(file, units, curve, record.arguments[2], trim), (record.arguments[3], record.arguments[4]))
    period = curve_period(curve)
    if period > 0
        turn = mod(is_true(record.arguments[5]) ? t1 - t0 : t0 - t1, period)
        turn = turn <= 1e-9 * period ? period : turn
        t1 = is_true(record.arguments[5]) ? t0 + turn : t0 - turn
    end
    if t0 == t1
        throw(ArgumentError("STEP trimmed curve has zero length"))
    end
    return CurvePiece(curve, t0, t1)
end

# 자르는 자리의 매개변수. 점이 있으면 점으로, 없으면 PARAMETER_VALUE로 정한다.
function trim_parameter(file::StepFile, units::StepUnits, curve::StepCurve, basis::StepReference, trim)
    for item in trim
        if item isa StepReference
            return curve_parameter(curve, read_point(file, units, item))
        end
    end
    value = step_number(trim[1])
    if curve isa LineCurve
        # 직선의 매개변수는 VECTOR 크기의 배수다.
        vector = main_record(file, main_record(file, basis).arguments[3])
        return value * step_number(vector.arguments[3]) * units.length_m
    end
    return curve isa EllipseCurve ? value * units.angle_rad : value
end

# 매듭을 따로 적지 않는 종류의 매듭 벡터
function implied_knots(kind::Symbol, degree::Int, pole_count::Int)
    if kind == :uniform
        return Float64.(collect(-degree:pole_count))
    elseif kind == :quasi_uniform
        inner = Float64.(collect(1:(pole_count - degree - 1)))
        return vcat(zeros(degree + 1), inner, fill(Float64(pole_count - degree), degree + 1))
    end
    # Bézier 조각: 안쪽 매듭의 중복도가 차수와 같다.
    pieces = (pole_count - 1) ÷ degree
    knots = zeros(degree + 1)
    for piece in 1:(pieces - 1)
        append!(knots, fill(Float64(piece), degree))
    end
    return vcat(knots, fill(Float64(pieces), degree + 1))
end

function implied_knot_kind(records::Vector{StepRecord})
    for record in records
        if startswith(record.name, "QUASI_UNIFORM")
            return :quasi_uniform
        elseif startswith(record.name, "UNIFORM")
            return :uniform
        elseif startswith(record.name, "BEZIER")
            return :bezier
        end
    end
    return nothing
end

function read_bspline_curve(file::StepFile, units::StepUnits, reference::StepReference, records)
    base = find_record(records, "B_SPLINE_CURVE")
    # 복합 기록은 B_SPLINE_CURVE(차수, 점, ...)에 이름이 없고, 단순 기록은 맨 앞에 이름이 있다.
    data = base === nothing ? records[1].arguments[2:end] : base.arguments
    if data[1] isa AbstractString
        data = data[2:end]
    end
    degree = Int(data[1])
    poles = [read_point(file, units, point) for point in data[2]]
    with_knots = find_record(records, "B_SPLINE_CURVE_WITH_KNOTS")
    if with_knots !== nothing
        knot_data = with_knots.arguments[(end - 2):end]
        knots = expand_knots(knot_data[1], step_number.(knot_data[2]))
    else
        kind = implied_knot_kind(records)
        if kind === nothing
            unsupported_entity("curve", reference, records)
        end
        knots = implied_knots(kind, degree, length(poles))
    end
    rational = find_record(records, "RATIONAL_B_SPLINE_CURVE")
    weights = rational === nothing ? ones(length(poles)) : Float64.(step_number.(rational.arguments[end]))
    return BSplineCurve(degree, knots, poles, weights)
end

# --- 곡면 ---------------------------------------------------------------------

"""
    read_surface(file, units, reference) -> (surface, same_normal)

STEP 곡면. 평면, 원기둥, 원뿔, 구, 원환, B-스플라인, 밀기·회전 곡면, 띄운 곡면을 읽는다.
밀기·회전 곡면이 기본 곡면과 같으면 기본 곡면으로 바꾼다. `same_normal`이 거짓이면 바꾼 곡면의 법선이 원래와 반대다.
"""
function read_surface(file::StepFile, units::StepUnits, reference::StepReference)
    records = step_records(file, reference)
    record = records[1]
    arguments = record.arguments
    length_of(index) = step_number(arguments[index]) * units.length_m
    if record.name == "PLANE"
        return PlaneSurface(read_frame(file, units, arguments[2])), true
    elseif record.name == "CYLINDRICAL_SURFACE"
        return ConeSurface(read_frame(file, units, arguments[2]), length_of(3), 0.0), true
    elseif record.name == "CONICAL_SURFACE"
        slope = tan(step_number(arguments[4]) * units.angle_rad)
        return ConeSurface(read_frame(file, units, arguments[2]), length_of(3), slope), true
    elseif record.name == "SPHERICAL_SURFACE"
        return SphereSurface(read_frame(file, units, arguments[2]), length_of(3)), true
    elseif record.name in ("TOROIDAL_SURFACE", "DEGENERATE_TOROIDAL_SURFACE")
        return TorusSurface(read_frame(file, units, arguments[2]), length_of(3), length_of(4)), true
    elseif record.name == "SURFACE_OF_LINEAR_EXTRUSION"
        curve = read_curve(file, units, arguments[2])
        vector = main_record(file, arguments[3])
        return simplify_extrusion(ExtrusionSurface(curve, unit3(read_direction(file, vector.arguments[2]))))
    elseif record.name == "SURFACE_OF_REVOLUTION"
        curve = read_curve(file, units, arguments[2])
        axis = read_frame(file, units, arguments[3])
        return simplify_revolution(RevolutionSurface(curve, axis))
    elseif record.name == "RECTANGULAR_TRIMMED_SURFACE"
        surface, same_normal = read_surface(file, units, arguments[2])
        # 두 방향 가운데 하나만 뒤집히면 법선이 뒤집힌다.
        flips = is_true(arguments[end - 1]) != is_true(arguments[end])
        return surface, same_normal != flips
    elseif record.name == "OFFSET_SURFACE"
        surface, same_normal = read_surface(file, units, arguments[2])
        distance = length_of(3)
        return offset_surface(surface, same_normal ? distance : -distance), same_normal
    elseif any(part -> occursin("B_SPLINE_SURFACE", part.name), records) || record.name in ("BEZIER_SURFACE", "UNIFORM_SURFACE", "QUASI_UNIFORM_SURFACE")
        return read_bspline_surface(file, units, reference, records), true
    end
    unsupported_entity("surface", reference, records)
end

function read_bspline_surface(file::StepFile, units::StepUnits, reference::StepReference, records)
    base = find_record(records, "B_SPLINE_SURFACE")
    data = base === nothing ? records[1].arguments[2:end] : base.arguments
    if data[1] isa AbstractString
        data = data[2:end]
    end
    degrees = (Int(data[1]), Int(data[2]))
    rows = data[3]
    poles = [read_point(file, units, rows[i][j]) for i in eachindex(rows), j in eachindex(rows[1])]
    with_knots = find_record(records, "B_SPLINE_SURFACE_WITH_KNOTS")
    if with_knots !== nothing
        knot_data = with_knots.arguments[(end - 4):end]
        knots_u = expand_knots(knot_data[1], step_number.(knot_data[3]))
        knots_v = expand_knots(knot_data[2], step_number.(knot_data[4]))
    else
        kind = implied_knot_kind(records)
        if kind === nothing
            unsupported_entity("surface", reference, records)
        end
        knots_u = implied_knots(kind, degrees[1], size(poles, 1))
        knots_v = implied_knots(kind, degrees[2], size(poles, 2))
    end
    rational = find_record(records, "RATIONAL_B_SPLINE_SURFACE")
    weights = ones(size(poles))
    if rational !== nothing
        weight_rows = rational.arguments[end]
        weights = [step_number(weight_rows[i][j]) for i in eachindex(weight_rows), j in eachindex(weight_rows[1])]
    end
    return BSplineSurface(degrees, knots_u, knots_v, poles, weights)
end

# 곡면을 바꾼 뒤 법선이 같은 쪽인지 점 하나에서 비교한다.
function same_normal_at(original::StepSurface, simplified::StepSurface, u::Float64, v::Float64)
    point = surface_point(original, u, v)
    new_parameters = surface_parameters(simplified, point, nothing)
    return dot3(surface_normal(original, u, v), surface_normal(simplified, new_parameters...)) > 0
end

const PARALLEL_TOLERANCE = 1e-9

# 직선을 밀면 평면, 원을 그 축 방향으로 밀면 원기둥이다.
function simplify_extrusion(surface::ExtrusionSurface)
    curve = surface.curve
    if curve isa LineCurve
        normal = cross3(curve.direction, surface.direction)
        if norm3(normal) <= PARALLEL_TOLERANCE
            throw(ArgumentError("STEP extrusion of a line along itself has no area"))
        end
        return PlaneSurface(AxisFrame(curve.origin, normal, curve.direction)), true
    elseif curve isa EllipseCurve
        axis = cross3(unit3(curve.major), unit3(curve.minor))
        is_circle = abs(norm3(curve.major) - norm3(curve.minor)) <= PARALLEL_TOLERANCE * norm3(curve.major)
        if is_circle && norm3(cross3(axis, surface.direction)) <= PARALLEL_TOLERANCE
            simplified = ConeSurface(AxisFrame(curve.center, axis, curve.major), norm3(curve.major), 0.0)
            return simplified, same_normal_at(surface, simplified, 0.3, 0.0)
        end
    end
    return surface, true
end

# 축과 한 평면에 있는 직선을 돌리면 평면·원기둥·원뿔, 원을 돌리면 구·원환이다.
function simplify_revolution(surface::RevolutionSurface)
    curve = surface.curve
    axis = surface.frame.z
    if curve isa LineCurve
        offset = sub3(curve.origin, surface.frame.origin)
        size_m = norm3(offset)
        coplanar = abs(dot3(cross3(curve.direction, axis), offset)) <= PARALLEL_TOLERANCE * max(size_m, floatmin(Float64))
        if !coplanar
            return surface, true
        end
        # 축에서 떨어진 직선 위의 점을 골라 반지름과 기울기를 구한다.
        probe = curve_point(curve, 0.0)
        probe_t = 0.0
        x, y, z = local_coordinates(surface.frame, probe)
        if hypot(x, y) <= 1e-6 * max(size_m, 1e-3)
            probe_t = max(size_m, 1e-3)
            x, y, z = local_coordinates(surface.frame, curve_point(curve, probe_t))
        end
        radius = hypot(x, y)
        axial_rate = dot3(curve.direction, axis)
        radial = add3(scale3(surface.frame.x, x / radius), scale3(surface.frame.y, y / radius))
        radial_rate = dot3(curve.direction, radial)
        origin = add3(surface.frame.origin, scale3(axis, z))
        if abs(axial_rate) <= PARALLEL_TOLERANCE
            simplified = PlaneSurface(AxisFrame(origin, axis, surface.frame.x))
        else
            slope = abs(radial_rate) <= PARALLEL_TOLERANCE ? 0.0 : radial_rate / axial_rate
            simplified = ConeSurface(AxisFrame(origin, axis, surface.frame.x), radius, slope)
        end
        return simplified, same_normal_at(surface, simplified, 0.0, probe_t)
    elseif curve isa EllipseCurve
        radius = norm3(curve.major)
        is_circle = abs(radius - norm3(curve.minor)) <= PARALLEL_TOLERANCE * radius
        normal = cross3(unit3(curve.major), unit3(curve.minor))
        offset = sub3(curve.center, surface.frame.origin)
        in_plane = abs(dot3(normal, axis)) <= PARALLEL_TOLERANCE &&
                   abs(dot3(normal, offset)) <= PARALLEL_TOLERANCE * max(radius, norm3(offset))
        if is_circle && in_plane
            x, y, z = local_coordinates(surface.frame, curve.center)
            distance = hypot(x, y)
            origin = add3(surface.frame.origin, scale3(axis, z))
            frame = AxisFrame(origin, axis, surface.frame.x)
            if distance <= 1e-9 * radius
                simplified = SphereSurface(frame, radius)
            else
                simplified = TorusSurface(frame, distance, radius)
            end
            # 비교점: 원 위에서 축에서 가장 먼 점 (바깥쪽 반원)
            radii = [hypot(local_coordinates(surface.frame, curve_point(curve, t))[1:2]...) for t in range(0.0, 2 * pi; length=65)]
            probe_t = range(0.0, 2 * pi; length=65)[argmax(radii)]
            return simplified, same_normal_at(surface, simplified, 0.0, probe_t)
        end
    end
    return surface, true
end

# 기본 곡면을 띄우면 같은 종류의 곡면이다.
function offset_surface(surface::StepSurface, distance_m::Float64)
    if surface isa PlaneSurface
        frame = surface.frame
        return PlaneSurface(AxisFrame(add3(frame.origin, scale3(frame.z, distance_m)), frame.x, frame.y, frame.z))
    elseif surface isa ConeSurface && surface.radius_m + distance_m * sqrt(1 + surface.slope^2) > 0
        # 원뿔을 띄우면 축 방향 자리에서의 반지름이 d / cos α만큼 커진다.
        return ConeSurface(surface.frame, surface.radius_m + distance_m * sqrt(1 + surface.slope^2), surface.slope)
    elseif surface isa SphereSurface && surface.radius_m + distance_m > 0
        return SphereSurface(surface.frame, surface.radius_m + distance_m)
    elseif surface isa TorusSurface && surface.minor_radius_m + distance_m > 0
        return TorusSurface(surface.frame, surface.major_radius_m, surface.minor_radius_m + distance_m)
    end
    return OffsetSurface(surface, distance_m)
end
