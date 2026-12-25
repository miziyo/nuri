# 케이스 파일의 변하는 점성 (`[viscosity_model]`)과 다공질 구역 (`[[porous]]`)을 읽는다. `run_flow3d`가 부른다.

const VISCOSITY_KEYS = Dict(
    "cross" => ["zero_shear", "infinite_shear", "time_constant", "exponent"],
    "carreau" => ["zero_shear", "infinite_shear", "time_constant", "exponent"],
    "power_law" => ["consistency", "exponent", "minimum", "maximum"],
    "herschel_bulkley" => ["zero_shear", "yield_stress", "consistency", "exponent"],
)
const POROUS_KEYS = ["name", "lower", "upper", "darcy", "forchheimer"]

"""
    viscosity_model_from_table(table) -> ViscosityModel

`[viscosity_model]` 표를 읽는다. `type`은 "cross", "carreau", "power_law", "herschel_bulkley"다. 점성은 동점성 계수 (m²/s)다.
"""
function viscosity_model_from_table(table::AbstractDict)
    kind = get(table, "type", nothing)
    if get(VISCOSITY_KEYS, kind, nothing) === nothing
        throw(ArgumentError("unknown viscosity_model.type $(repr(kind)); available: cross, carreau, power_law, herschel_bulkley"))
    end
    names = VISCOSITY_KEYS[kind]
    check_known_keys(table, ["type"; names], "[viscosity_model]")
    missing_names = [name for name in names if !haskey(table, name)]
    if !isempty(missing_names)
        throw(ArgumentError("[viscosity_model] type $(repr(kind)) needs $(join(missing_names, ", "))"))
    end
    values = [Float64(table[name]) for name in names]
    for (name, value) in zip(names, values)
        # 항복 응력은 0이어도 된다. 나머지는 양수여야 점성이 양수다.
        if value < 0 || (value == 0 && name != "yield_stress")
            throw(ArgumentError("viscosity_model.$(name) must be positive, got $(value)"))
        end
    end
    if kind == "cross"
        return CrossViscosity(values...)
    elseif kind == "carreau"
        return CarreauViscosity(values...)
    elseif kind == "power_law"
        if values[3] > values[4]
            throw(ArgumentError("viscosity_model.minimum must not be larger than maximum, got $(values[3]) > $(values[4])"))
        end
        return PowerLawViscosity(values...)
    end
    return HerschelBulkleyViscosity(values...)
end

"""
    porous_zones_from_tables(params) -> (zones, names)

`[[porous]]` 표들을 `PorousZone`으로 바꾼다. 이름이 없으면 "porous_1", … 이다.
"""
function porous_zones_from_tables(params::AbstractDict)
    zones = PorousZone[]
    names = String[]
    for (number, entry) in enumerate(get(params, "porous", Any[]))
        name = String(get(entry, "name", "porous_$(number)"))
        check_known_keys(entry, POROUS_KEYS, "porous $(name)")
        if !haskey(entry, "lower") || !haskey(entry, "upper")
            throw(ArgumentError("porous $(name) needs lower and upper corners"))
        elseif !haskey(entry, "darcy") && !haskey(entry, "forchheimer")
            throw(ArgumentError("porous $(name) needs darcy (1/m^2) or forchheimer (1/m)"))
        end
        push!(zones, PorousZone(entry["lower"], entry["upper"], get(entry, "darcy", zeros(3)), get(entry, "forchheimer", zeros(3))))
        push!(names, name)
    end
    return (zones, names)
end

"""
    polymer_model_from_table(table) -> PolymerModel

`[polymer]` 표를 읽는다: `viscosity` (m²/s), `relaxation_time` (s).
"""
function polymer_model_from_table(table::AbstractDict)
    check_known_keys(table, ["viscosity", "relaxation_time"], "[polymer]")
    for key in ("viscosity", "relaxation_time")
        if !haskey(table, key)
            throw(ArgumentError("[polymer] needs $(key)"))
        end
    end
    return PolymerModel(Float64(table["viscosity"]), Float64(table["relaxation_time"]))
end

function driving_acceleration(params::AbstractDict)
    table = get(params, "driving", nothing)
    if table === nothing
        return (0.0, 0.0, 0.0)
    end
    check_known_keys(table, ["acceleration"], "[driving]")
    value = get(table, "acceleration", nothing)
    if value === nothing || length(value) != 3
        throw(ArgumentError("[driving] needs acceleration with three components (m/s^2)"))
    end
    return Tuple(Float64.(value))
end

# 미는 힘이 만드는 속도의 어림값: 벽 사이 거리 L에서 층류의 a L²/(8 ν)와 √(a L) 가운데 작은 값.
# L은 힘과 나란한 축과 되풀이되는 축을 뺀 축 가운데 가장 긴 변이다 (얇은 2D 두께를 고르지 않게).
function driven_speed(acceleration, extent, wrapped, nu::Float64)
    size = sqrt(sum(abs2, acceleration))
    across = [extent[a] for a in 1:3 if a != argmax(abs.(acceleration)) && a ∉ wrapped]
    distance = isempty(across) ? maximum(extent) : maximum(across)
    return min(size * distance^2 / (8 * nu), sqrt(size * distance))
end

function write_probe_history(path::AbstractString, names, rows)
    open(path, "w") do io
        println(io, join(["time_s"; ["$(name)_u$(axis)_m_s" for name in names for axis in AXIS_NAMES]], ","))
        for row in rows
            println(io, join(row, ","))
        end
    end
    return path
end

# 변하는 점성, 다공질 구역, 점탄성 유체, 미는 힘, 움직이는 몸과 함께 있는 멈춘 몸은 상자 유동의 균일 격자에서만 푼다. 다공질 구역은 내부 유동에서도 푼다 (`allowed`).
function reject_box_materials(params::AbstractDict, where_text; allowed=())
    for name in setdiff(("viscosity_model", "porous", "fixed_geometry", "polymer", "driving"), allowed)
        if haskey(params, name)
            throw(ArgumentError("[$(name)] is not available for $(where_text); it needs a box flow with grid.type = \"uniform\""))
        end
    end
    return nothing
end

# 몸의 힘은 몸을 둘러싼 상자의 운동량 수지로 잰다. 다공질 구역이 그 상자에 걸치면 구역의 저항이 섞인다.
function check_force_box(zones, box_lower, box_upper)
    for zone in zones
        if all(a -> min(zone.upper[a], box_upper[a]) > max(zone.lower[a], box_lower[a]), 1:3)
            throw(ArgumentError("a porous zone overlaps the box used for the body force; reduce report.force_box_margin or use report.force_method = \"surface\""))
        end
    end
    return nothing
end

function porous_report(simulation, names)
    report = Pair{String, Float64}[]
    for (number, name) in enumerate(names)
        force = porous_force(simulation, number)
        for d in 1:3
            push!(report, "$(name)_force_$(AXIS_NAMES[d])_N" => force[d])
        end
    end
    return report
end
