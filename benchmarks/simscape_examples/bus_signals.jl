# 버스 신호: BusCreator가 묶고 BusSelector가 이름으로 고른다. 넷리스트에는 BusCreator가 받는 신호의 이름이 없다.
# 그래서 이름을 여기에 적는다. 모델 파일 (.slx)에서 읽은 이름과 같음을 확인했다 (2026-12-26).
const BUS_ELEMENT_NAMES = Dict(
    # 2026-12-27 원본의 각 입력 포트 신호명과 대조했다.
    "FourQuadrantMotorDrive/Sensors/Bus Creator" => ["trq", "rpm", "pos"],
    "TwoModeHybridTransmission/Strategy/Bus Creator" => ["Clutch 1", "Clutch 2", "Clutch 3", "Clutch 4"],
    "TwoModeHybridTransmission/Strategy/Bus Creator1" => ["MGA mode", "ref MGA rpm", "ref MGA torque"],
    "TwoModeHybridTransmission/Strategy/Bus Creator2" => ["MGB mode", "ref MGB rpm", "ref MGB torque"],
    "TwoModeHybridTransmission/Strategy/Bus Creator3" => ["engine mode", "ref engine rpm", "ref engine throttle"],
    "VehicleWithDualClutchTransmission/Transmission Controller/Open loop/Bus Creator" => ["DCT", "Engine"],
    "VehicleWithDualClutchTransmission/Transmission Controller/Open loop/Bus Creator1" => ["Pulses", "C1", "C2"],
    "VehicleWithDualClutchTransmission/Transmission Controller/Open loop/Bus Creator2" => ["F135", "F24"],
    "VehicleWithDualClutchTransmission/Transmission Controller/Open loop/Bus Creator3" => ["F1", "F3", "F5"],
    "VehicleWithDualClutchTransmission/Transmission Controller/Open loop/Bus Creator4" => ["F2", "F4"],
    "VehicleWithDualClutchTransmission/Transmission Controller/Open loop/Create1" => ["ThrNorm"],
    "VehicleWithDualClutchTransmission/Dual Clutch Transmission/Bus Creator" => ["slip1", "slip2", "Odd", "Even"],
    "VehicleWithDualClutchTransmission/Dual Clutch Transmission/Odd gears/Bus Creator" => ["x1", "x3", "x5"],
    "VehicleWithDualClutchTransmission/Dual Clutch Transmission/Even gears/Bus Creator" => ["x2", "x4"],
    "RegenerativeFrictionBrakingControl/Controller/Bus Creator" => ["SOC", "T_regen", "T_friction", "Pedal force"],
)

"BusSelector의 출력 port가 나오는 자리 (경로, 포트)를 찾는다. 점으로 이은 이름은 버스 안의 버스다."
# 같은 번호의 Outport가 버스 요소별로 나뉘면 이름까지 일치해야 한다.
function named_bus_input(builder, target, input, element)
    source = get(builder.netlist.sources, (target, input), nothing)
    if isnothing(source)
        return nothing
    end
    # From에서 하위 시스템으로 바로 풀면 같은 Port 번호의 첫 원소만 남는다.
    # Goto 입력까지 간 뒤에 이름과 포트 번호를 함께 대조한다.
    visited = Set{Tuple{String, Int}}()
    while !isnothing(source)
        block = get(builder.netlist.blocks, first(source), nothing)
        if isnothing(block) || block.type != "From"
            break
        end
        if source in visited
            throw(UnsupportedBlock(target, "버스 신호가 Goto와 From을 순환함"))
        end
        push!(visited, source)
        _, receiver, number = resolve_virtual(builder, source...)
        source = get(builder.netlist.sources, (receiver, number), nothing)
    end
    if isnothing(source)
        return nothing
    end
    subsystem, port = source
    matches = [block for block in values(builder.netlist.blocks) if block.type == "Outport" &&
        parent_path(block.path) == subsystem && get(block.parameters, "Port", "1") == string(port) &&
        is_on(block, "IsBusElementPort")]
    if isempty(matches)
        return nothing
    end
    selected = filter(block -> get(block.parameters, "Element", "") == element, matches)
    if length(selected) != 1
        throw(UnsupportedBlock(target, "버스 요소 $element 의 출발 자리가 하나가 아닙니다"))
    end
    return only(selected)
end

function bus_element_source(builder, path, port)
    block = builder.netlist.blocks[path]
    names = split(block.parameters["OutputSignals"], ",")
    selected = named_bus_input(builder, path, 1, strip(names[port]))
    if !isnothing(selected)
        return bus_source(builder, selected.path, 1)
    end
    source = bus_source(builder, path, 1)
    for name in split(strip(names[port]), ".")
        creator = builder.netlist.blocks[first(source)]
        elements = get(BUS_ELEMENT_NAMES, creator.path, nothing)
        if creator.type != "BusCreator" || isnothing(elements)
            throw(UnsupportedBlock(path, "버스 신호 $(name)의 출발 자리를 알 수 없음 ($(creator.path))"))
        end
        index = findfirst(==(name), elements)
        if isnothing(index)
            throw(UnsupportedBlock(path, "버스에 신호 $(name)이 없음 ($(creator.path))"))
        end
        source = bus_source(builder, creator.path, index)
    end
    return source
end

# 입력 자리에서 하위 시스템과 Goto를 지나 실제 블록의 출력을 찾는다.
function bus_source(builder, path, port)
    source = get(builder.netlist.sources, (path, port), nothing)
    if isnothing(source)
        throw(UnsupportedBlock(path, "이어지지 않은 버스 입력 $(port)"))
    end
    kind, path, port = resolve_virtual(builder, source...)
    if kind == :follow
        return bus_source(builder, path, port)
    elseif builder.netlist.blocks[path].type == "BusSelector"
        return bus_element_source(builder, path, port)
    end
    return path, port
end
