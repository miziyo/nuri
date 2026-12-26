# 버스 신호: BusCreator가 묶고 BusSelector가 이름으로 고른다. 넷리스트에는 BusCreator가 받는 신호의 이름이 없다.
# 그래서 이름을 여기에 적는다. 모델 파일 (.slx)에서 읽은 이름과 같음을 확인했다 (2026-12-26).
const BUS_ELEMENT_NAMES = Dict(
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
function bus_element_source(builder, path, port)
    block = builder.netlist.blocks[path]
    names = split(block.parameters["OutputSignals"], ",")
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
