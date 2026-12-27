# 원본 회로를 바꾸지 않고 배치표를 편집할 수 있는 오프라인 화면을 만든다.
import NuriCore
const NativeLayout = ModuleHistory.TransientModule.NativeModule

# 첫 입력에 치수와 물성이 없으면 편집 예제의 값임을 화면과 배치표에 밝힌다.
function layout_groups(original, data, has_settings)
    if original.solver != "system"
        throw(ArgumentError("Nuri 1D system 파일을 지정하세요."))
    end
    if has_settings
        group = get(data["thermal_layout"], "block", nothing)
        if !(group isa AbstractString) || isempty(group)
            throw(ArgumentError("배치표에서 회로망 블록 이름을 확인하세요."))
        end
        return [group]
    end
    names = String[]
    for item in get(original.params, "block", [])
        if get(item, "type", "") ∉ ("electrical_network", "physical_network")
            continue
        end
        network = NativeLayout.Net.physical_network_from_params(item)
        if any(component -> component isa NativeLayout.CellModel, network.components)
            push!(names, item["name"])
        end
    end
    if isempty(names)
        throw(ArgumentError("지원하는 전지가 있는 1D 회로망을 찾을 수 없습니다."))
    end
    return names
end

# 원본에서 쓰는 순서로 슬롯을 기록한다. 열 수를 쓰는 방식과 직접 배치는 서로 배타적이다.
function layout_slots(layout, ids)
    if haskey(layout, "cell") == haskey(layout, "columns")
        throw(ArgumentError("배치표에는 columns 또는 cell 중 하나만 지정하세요."))
    end
    if haskey(layout, "columns")
        columns = layout["columns"]
        if !(columns isa Int) || columns < 1
            throw(ArgumentError("한 줄의 셀 수는 양의 정수여야 합니다."))
        end
        return [[mod1(i, columns), cld(i, columns)] for i in eachindex(ids)]
    end
    positions = Dict{String, Vector{Int}}()
    for cell in layout["cell"]
        id = get(cell, "id", "")
        slot = get(cell, "slot", nothing)
        if id ∉ ids || haskey(positions, id) || haskey(cell, "heat_W") || haskey(cell, "resistance_Ohm")
            throw(ArgumentError("셀을 한 번씩만 배치하고 1D에서 구하는 발열이나 저항은 제외하세요."))
        end
        if !(slot isa AbstractVector) || length(slot) != 2 || any(i -> !(i isa Int) || i <= 0, slot)
            throw(ArgumentError("셀마다 1부터 시작하는 열과 행이 필요합니다."))
        end
        positions[id] = collect(slot)
    end
    if length(positions) != length(ids)
        throw(ArgumentError("1D의 모든 셀을 배치표에 포함하세요."))
    end
    return [positions[id] for id in ids]
end

# 화면에는 배치에 필요한 숫자와 이름만 보낸다. 전기 회로의 배선이나 전지 성능표는 넣지 않는다.
function layout_numbers(layout, inertia)
    thermal = NativeLayout.ModuleThermal
    size_m = thermal.dimensions(layout, "cell_size_m", 3)
    pitch_m = thermal.dimensions(layout, "pitch_m", 2)
    dimensions = vcat(size_m, pitch_m .- size_m[1:2], thermal.scalar(layout, "plate_thickness_m"; positive=true))
    if any(dimensions .<= 0)
        throw(ArgumentError("두 방향 모두 셀 사이에 빈틈이 있어야 합니다."))
    end
    numbers = dimensions .* 1000
    for key in ("cell_conductivity_W_mK", "plate_conductivity_W_mK", "contact_W_m2K", "film_W_m2K")
        push!(numbers, thermal.scalar(layout, key; positive=true))
    end
    for kind in ("cell", "plate")
        material = ModuleHistory.TransientModule.heat_capacity(inertia, kind)
        push!(numbers, material.density, material.specific)
    end
    push!(numbers, thermal.scalar(inertia, "initial_K"; positive=true) - 273.15)
    push!(numbers, thermal.scalar(layout, "coolant_K"; positive=true) - 273.15)
    if !all(isfinite, numbers)
        throw(ArgumentError("셀 치수와 물성을 유한한 수로 지정하세요."))
    end
    return numbers
end

function layout_payload(original, source, data)
    has_settings = haskey(data, "thermal_layout") || haskey(data, "thermal_inertia")
    if has_settings
        for key in ("thermal_layout", "thermal_inertia")
            if !(get(data, key, nothing) isa AbstractDict)
                throw(ArgumentError("배치와 열용량을 함께 지정하세요. $(key) 항목을 찾을 수 없습니다."))
            end
        end
    else
        data = TOML.parsefile(joinpath(@__DIR__, "layout5.toml"))
    end
    groups = layout_groups(original, data, has_settings)
    layout = data["thermal_layout"]
    numbers = layout_numbers(layout, data["thermal_inertia"])
    output = IOBuffer()
    println(output, base64encode(first(splitext(basename(source)))))
    println(output, has_settings ? "given" : "example")
    println(output, join(numbers, ','))
    for group in groups
        if occursin(r"[\x00-\x1f\x7f]", group)
            throw(ArgumentError("블록 이름에 제어 문자를 사용할 수 없습니다."))
        end
        _, ids, _ = NativeLayout.observed_case(original, group)
        if has_settings
            slots = layout_slots(layout, ids)
        else
            slots = layout_slots(Dict("columns" => ceil(Int, sqrt(length(ids)))), ids)
        end
        if !allunique(Tuple.(slots))
            throw(ArgumentError("둘 이상의 셀이 같은 자리를 차지합니다."))
        end
        println(output, "group,", base64encode(group))
        for (id, slot) in zip(ids, slots)
            if id == "plate" || !NativeLayout.ModuleThermal.valid_part_name(id)
                throw(ArgumentError("문자, 숫자 또는 밑줄로 시작하는 고유한 셀 이름을 80자 이내로 입력하세요. 공백은 이름 안에만 쓸 수 있습니다."))
            end
            println(output, base64encode(id), ",", slot[1], ",", slot[2])
        end
    end
    return base64encode(take!(output))
end

"""
    prepare_layout(source, output; layout_file=nothing)

1D 전지 이름을 읽어 배치 편집 화면을 만든다. 셀 중심은 x = (열 − 0.5) pₓ, y = (행 − 0.5) pᵧ다.
피치 p는 셀 치수와 빈틈의 합이다. 다운로드하는 배치표에는 치수 [m]와 온도 [K]를 저장한다.
"""
function prepare_layout(source, output; layout_file=nothing)
    if ispath(output) || islink(output) || lowercase(splitext(output)[2]) != ".html"
        throw(ArgumentError("기존 파일과 겹치지 않는 새 .html 경로를 지정하세요."))
    end
    original = NuriCore.load_case(source)
    data = layout_file === nothing ? original.params : TOML.parsefile(layout_file)
    payload = layout_payload(original, source, data)
    template = read(joinpath(@__DIR__, "module_layout.html.in"), String)
    if count("__NURI_LAYOUT__", template) != 1
        throw(ArgumentError("배치 편집 화면의 데이터 위치를 확인하세요."))
    end
    mktemp(dirname(abspath(output))) do path, stream
        write(stream, replace(template, "__NURI_LAYOUT__" => payload))
        close(stream)
        mv(path, output)
    end
    return abspath(output)
end
