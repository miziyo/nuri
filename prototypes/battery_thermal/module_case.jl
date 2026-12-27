# 전지 모듈의 위치·치수·발열을 Nuri 3D 열전도 케이스로 바꾼다.
module ModuleThermal

using NuriNetwork
using TOML

export module_case, write_module_case

# 셀과 판 이름은 TOML·CSV·화면에서 그대로 쓴다. 이름 안의 일반 공백과 소괄호를 허용한다.
# 양 끝의 공백이나 탭을 잘라 서로 다른 부품이 같은 이름이 되는 일을 막는다.
function valid_part_name(name)
    if !isa(name, AbstractString) || endswith(name, " ")
        return false
    end
    return occursin(r"^[\p{L}\p{N}_][\p{L}\p{N}_. ()-]{0,79}\z", name)
end

function scalar(item, key; positive=false)
    value = get(item, key, nothing)
    if !(value isa Real) || value isa Bool || !isfinite(value)
        throw(ArgumentError("$(key)에는 유한한 실수가 필요합니다."))
    end
    if positive && value <= 0
        throw(ArgumentError("$(key)는 양수여야 합니다."))
    end
    return Float64(value)
end

function dimensions(item, key, count)
    values = get(item, key, nothing)
    if !(values isa AbstractVector) || length(values) != count
        throw(ArgumentError("$(key)에 $(count)개의 길이(m)를 지정하세요."))
    end
    for value in values
        if !(value isa Real) || value isa Bool || !isfinite(value) || value <= 0
            throw(ArgumentError("$(key)의 길이는 유한한 양수여야 합니다."))
        end
    end
    return Float64.(values)
end

# 직접 받은 발열과 등가회로의 저항 발열을 동시에 쓰면 두 번 셀 수 있다.
function cell_heat_W(specification, cell, temperature_K)
    if haskey(cell, "heat_W") == haskey(cell, "resistance_Ohm")
        throw(ArgumentError("셀마다 heat_W, resistance_Ohm 중 하나를 지정하세요."))
    end
    if haskey(cell, "heat_W")
        return scalar(cell, "heat_W")
    end
    current_A = scalar(specification, "current_A")
    resistance_Ohm = scalar(cell, "resistance_Ohm"; positive=true)
    soc = scalar(specification, "soc")
    if soc < 0 || soc > 1
        throw(ArgumentError("충전 상태 soc의 범위는 0부터 1까지입니다."))
    end
    # 온도에 무관한 직렬 저항만 사용한다. 이때 개방 전압은 발열식에 영향을 주지 않는다.
    component = NuriNetwork.BatteryEquivalentCircuit(; thermal_model=:temperature_independent,
        soc_points=[0.0, 1.0], series_resistance_Ohm=fill(resistance_Ohm, 2),
        open_circuit_voltage_V=[3.0, 4.2], initial_soc=soc)
    voltage_V = NuriNetwork.battery_open_circuit_voltage(component, soc, temperature_K, 0.0, current_A)
    heat_W = NuriNetwork.battery_heat_generation_W(component, current_A, soc, temperature_K, voltage_V, Float64[])
    if !isfinite(heat_W)
        throw(ArgumentError("셀의 발열이 유한하지 않습니다."))
    end
    return heat_W
end

function box_entry(center, size_m)
    return Dict{String, Any}("type" => "box", "center" => center, "size" => size_m)
end

function body(name, center, size_m, conductivity, heat_W, spacing_m)
    roots = max(1, ceil(Int, maximum(size_m) / spacing_m - 1e-10))
    return Dict{String, Any}("name" => name,
        "geometry" => Dict("shapes" => [box_entry(center, size_m)]),
        "material" => Dict("conductivity" => conductivity),
        "source" => Dict("volumetric" => heat_W / prod(size_m)),
        "mesh" => Dict("root_cells" => roots, "surface_level" => 0, "interior_level" => 0, "max_level" => 0))
end

"""
    module_case(input; spacing_m=0.004)

각 셀의 1D 발열 Q [W]를 q = Q/V [W/m³]로 바꿔 정상 열전도 케이스와 발열 표를 돌려준다.
셀과 판의 접촉은 Q = h_c A ΔT, 판 아래의 대류는 Q = h A (T − T_∞)이다.
등가회로 입력은 직렬 저항의 Q = I²R을 쓴다. 외부에서 계산한 셀별 순발열도 받는다.
"""
function module_case(input; spacing_m=0.004)
    specification = get(input, "module", Dict())
    cells = get(input, "cell", [])
    if isempty(cells)
        throw(ArgumentError("셀을 한 개 이상 지정하세요."))
    end
    size_m = dimensions(specification, "cell_size_m", 3)
    pitch = dimensions(specification, "pitch_m", 2)
    if any(pitch .<= size_m[1:2])
        throw(ArgumentError("두 방향 모두 셀 사이에 빈틈이 있어야 합니다."))
    end
    thickness = scalar(specification, "plate_thickness_m"; positive=true)
    if !isfinite(spacing_m) || spacing_m <= 0 || spacing_m > min(minimum(size_m), thickness)
        throw(ArgumentError("격자 간격은 양수이고 부품의 최소 두께 이하여야 합니다."))
    end
    cell_k = scalar(specification, "cell_conductivity_W_mK"; positive=true)
    plate_k = scalar(specification, "plate_conductivity_W_mK"; positive=true)
    contact_h = scalar(specification, "contact_W_m2K"; positive=true)
    coolant_K = scalar(specification, "coolant_K"; positive=true)
    film_h = scalar(specification, "film_W_m2K"; positive=true)
    ids = Set(["plate"])
    slots = Set{Tuple{Int, Int}}()
    parts = Dict{String, Any}[]
    contacts = Dict{String, Any}[]
    probes = Dict{String, Any}[]
    power = Dict{String, Float64}()
    for cell in cells
        name = get(cell, "id", "")
        if !valid_part_name(name) || name in ids
            throw(ArgumentError("셀마다 문자, 숫자 또는 밑줄로 시작하는 고유한 이름을 80자 이내로 입력하세요. 공백은 이름 안에만 쓸 수 있습니다."))
        end
        slot = get(cell, "slot", [])
        if !(slot isa AbstractVector) || length(slot) != 2 || any(index -> !(index isa Int) || index < 1, slot)
            throw(ArgumentError("셀마다 1부터 시작하는 열, 행 번호가 필요합니다."))
        end
        if Tuple(slot) in slots
            throw(ArgumentError("두 셀이 같은 위치에 있습니다."))
        end
        push!(ids, name)
        push!(slots, Tuple(slot))
        center = [(slot[1] - 0.5) * pitch[1], (slot[2] - 0.5) * pitch[2], thickness + 0.5 * size_m[3]]
        power[name] = cell_heat_W(specification, cell, coolant_K)
        push!(parts, body(name, center, size_m, cell_k, power[name], spacing_m))
        push!(contacts, Dict("parts" => [name, "plate"], "conductance" => contact_h))
        push!(probes, Dict("part" => name, "name" => name * "_center", "point" => center))
    end
    width = maximum(first, slots) * pitch[1]
    depth = maximum(last, slots) * pitch[2]
    plate_size = [width, depth, thickness]
    push!(parts, body("plate", plate_size ./ 2, plate_size, plate_k, 0.0, spacing_m))
    # 판의 바닥 면만 선택한다. 옆면으로 대류 조건이 새지 않도록 선택 상자의 위쪽을 바닥에 맞춘다.
    band = box_entry([width / 2, depth / 2, -thickness / 2], [2 * width, 2 * depth, thickness + 1e-10])
    condition = Dict{String, Any}("part" => "plate", "kind" => "convection",
        "h" => film_h, "ambient" => coolant_K, "region" => band)
    params = Dict{String, Any}("case" => Dict("name" => "module_heat", "solver" => "heat3d_steady"),
        "part" => parts, "boundary" => [condition], "contact" => contacts, "probe" => probes)
    return params, power
end

"""
    write_module_case(source, target; spacing_m=0.004)

셀별 체적 발열 q = Q/V를 담은 표준 Nuri TOML을 만들고 셀별 발열 [W]을 돌려준다.
"""
function write_module_case(source, target; spacing_m=0.004)
    params, power = module_case(TOML.parsefile(source); spacing_m=spacing_m)
    if ispath(target)
        throw(ArgumentError("기존 파일을 보호하려면 새 출력 경로를 지정하세요."))
    end
    open(target, "w") do output
        TOML.print(output, params; sorted=true)
    end
    return power
end

end

if abspath(PROGRAM_FILE) == @__FILE__
    if length(ARGS) ∉ (2, 3)
        error("module_case.jl 입력.toml 출력.toml [격자간격_m]")
    end
    spacing_m = length(ARGS) == 3 ? parse(Float64, ARGS[3]) : 0.004
    power = ModuleThermal.write_module_case(ARGS[1], ARGS[2]; spacing_m=spacing_m)
    println("셀 ", length(power), "개, 총 발열 ", sum(values(power)), " W")
end
