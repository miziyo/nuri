# 1D 그림을 읽고, 고치고, 결과를 시간 그래프로 바꾸는 조작을 시험한다 (docs/tasks/170-diagram-screen.md의 합격 기준 2, 3, 4).

module DiagramTests

using Test
using TOML
import NuriCore
import NuriDiagram
import NuriSystem
using NuriOperations

const EXAMPLES = normpath(joinpath(@__DIR__, "..", "..", "..", "examples"))

call(project, name, input...) = call_operation(project, name, Dict{String, Any}(input...))
port(block, index) = Dict("block" => block, "side" => "port", "index" => index)
input(block, index=1) = Dict("block" => block, "side" => "input", "index" => index)
output(block, index=1) = Dict("block" => block, "side" => "output", "index" => index)

function write_file(project, path, text)
    full = joinpath(project.root, path)
    mkpath(dirname(full))
    write(full, text)
    return path
end

file_text(project, path) = read(joinpath(project.root, path), String)
file_data(project, path) = TOML.parse(file_text(project, path))

# 지금 revision을 읽어 고친다.
function edit(project, path, changes...)
    revision = call(project, "diagram_read", "path" => path)["revision"]
    return call(project, "diagram_edit", "path" => path, "revision" => revision, "changes" => collect(changes), "author" => "test")
end

function error_of(action)
    try
        action()
    catch exception
        return exception
    end
    return nothing
end

# 틀린 바꾸기는 정해진 코드의 오류를 내고, 앞의 옳은 바꾸기도 파일에 남기지 않는다.
function test_rejected(project, path, code, change)
    before = file_text(project, path)
    id = call(project, "diagram_read", "path" => path)["blocks"][1]["id"]
    exception = error_of(() -> edit(project, path, Dict("move" => id, "place" => [500, 500, 0]), change))
    @test exception isa OperationError
    @test exception.code == code
    @test startswith(exception.where, "changes[2]")
    @test occursin(r"\p{Hangul}", exception.message)
    @test file_text(project, path) == before
    return exception
end

block(answer, id) = only(found for found in answer["blocks"] if found["id"] == id)
is_terminal(record, terminal) = all(record[key] == terminal[key] for key in ("block", "side", "index"))
signals(answer) = Set(("$(wire["from"]["block"]):$(wire["from"]["index"])", "$(wire["to"]["block"]):$(wire["to"]["index"])") for wire in answer["wires"] if wire["kind"] == "signal")
port_wires(answer) = Set(Set("$(terminal["block"]):$(terminal["index"])" for terminal in wire["ends"]) for wire in answer["wires"] if wire["kind"] == "port")
grounds(answer) = Set("$(terminal["block"]):$(terminal["index"])" for terminal in answer["grounds"])

without_diagram(params) = Dict(name => value for (name, value) in params if name != "diagram")
solve(project, path) = (case = NuriCore.load_case(joinpath(project.root, path)); (case, NuriCore.run_case(case)))

# 두 센서와 신호 블록이 있는 회로. 주석과 빈칸은 고친 뒤에도 그대로여야 한다.
const SENSOR_CASE = """
# 맨 위의 주석
[case]
name = "sensors"
solver = "system"

[simulation]
method = "bdf"   # 가변 간격
t_end = 0.5
n_steps = 50

[[block]]
name = "level"
type = "constant"
value = 2.0

[[block]]
name = "net"
type = "physical_network"

# 신호를 받는 전원
[[block.component]]
name = "V"
type = "controlled_voltage_source"
nodes = ["supply", "ground"]

[[block.component]]
name = "R"
type = "resistor"
nodes = ["supply", "n1"]
R = 2.0   # 저항 [Ω]

[[block.component]]
name = "I"
type = "current_sensor"
nodes = ["n1", "out"]

[[block.component]]
name = "C"
type = "capacitor"
nodes = ["out", "ground"]
c = 0.1

[[block.component]]
name = "U"
type = "voltage_sensor"
nodes = ["out", "ground"]

[[block]]
name = "double"
type = "gain"
k = 2.0

[[block]]
name = "total"
type = "sum"
signs = [1, 1]

[[connection]]
from = "level:1"
to = "net:1"

[[connection]]
from = "net:2"   # 전압
to = "double:1"

[[connection]]
from = "net:1"
to = "total:1"

[[connection]]
from = "double:1"
to = "total:2"
"""

const SENSOR_SIGNALS = Set([("level:1", "net/V:1"), ("net/U:1", "double:1"), ("net/I:1", "total:1"), ("double:1", "total:2")])

new_project() = Project(mktempdir())

@testset "읽기" begin
    project = new_project()
    path = write_file(project, "cases/sensors.toml", SENSOR_CASE)
    answer = call(project, "diagram_read", "path" => path)
    @test answer["path"] == "cases/sensors.toml"
    @test answer["name"] == "sensors"
    @test isempty(answer["problems"])
    @test [found["id"] for found in answer["blocks"]] == ["level", "net/V", "net/R", "net/I", "net/C", "net/U", "double", "total"]
    resistor = block(answer, "net/R")
    @test resistor["kind"] == "component"
    @test keys(resistor["values"]) == ["R"]
    @test resistor["values"]["R"] == 2.0
    @test [found["domain"] for found in resistor["ports"]] == ["electrical", "electrical"]
    @test !resistor["placed"]
    @test block(answer, "double")["kind"] == "block"
    @test signals(answer) == SENSOR_SIGNALS
    @test port_wires(answer) == Set([Set(["net/V:1", "net/R:1"]), Set(["net/R:2", "net/I:1"]), Set(["net/I:2", "net/C:1", "net/U:1"])])
    @test grounds(answer) == Set(["net/V:2", "net/C:2", "net/U:2"])
    @test answer["simulation"]["t_end"] == 0.5
    # 답은 JSON으로 쓸 수 있다.
    @test parse_json(json_text(answer))["revision"] == answer["revision"]

    write_file(project, "heat.toml", "[case]\nname = \"a\"\nsolver = \"heat3d\"\n")
    @test error_of(() -> call(project, "diagram_read", "path" => "heat.toml")).code == "not_a_diagram"
    @test error_of(() -> call(project, "diagram_read", "path" => "none.toml")).code == "not_found"
end

function example_paths()
    paths = String[]
    for (folder, _, names) in walkdir(EXAMPLES), name in names
        full = joinpath(folder, name)
        if endswith(name, ".toml") && occursin(r"^solver *= *\"system\""m, read(full, String))
            push!(paths, full)
        end
    end
    return sort!(paths)
end

# 블록의 상자 (너비 80, 단자가 많으면 긴 높이) 사이가 60 px 이상인가.
function has_overlap(answer)
    shapes = [NuriDiagram.BlockShape([[NuriDiagram.DiagramTerminal("", "", "") for _ in found[side]] for side in ("ports", "inputs", "outputs")]...) for found in answer["blocks"]]
    boxes = [NuriDiagram.block_box(NuriDiagram.Place(found["place"]...), shape) for (found, shape) in zip(answer["blocks"], shapes)]
    return any(!NuriDiagram.is_apart(boxes[first], boxes[second]) for first in eachindex(boxes) for second in 1:(first - 1))
end

@testset "모든 예제를 읽고 하나를 옮긴다" begin
    # 다른 패키지가 등록하는 신호 블록 (열 막대, 3D 기구)은 NuriDiagram만 켜면 없다.
    needs_other_package(params) = any(!haskey(NuriSystem.BLOCK_TYPES, table["type"]) for table in params["block"])
    solved = ["rc_ramp.toml", "first_order_lag.toml", "dc_motor.toml", "algebraic_loop.toml"]
    paths = example_paths()
    @test length(paths) >= 73
    for full in paths
        project = new_project()
        text = read(full, String)
        path = write_file(project, basename(full), text)
        params = TOML.parse(text)
        answer = call(project, "diagram_read", "path" => path)
        @test needs_other_package(params) || isempty(answer["problems"])
        @test all(all(iszero, mod.(found["place"][1:2], 20)) for found in answer["blocks"])
        @test !has_overlap(answer)
        component_count = sum(length(get(table, "component", [])) for table in params["block"] if table["type"] in NuriDiagram.NETWORK_TYPES; init=0)
        signal_count = count(table -> table["type"] ∉ NuriDiagram.NETWORK_TYPES, params["block"])
        @test length(answer["blocks"]) == component_count + signal_count
        if !needs_other_package(params)
            @test count(wire -> wire["kind"] == "signal", answer["wires"]) == length(get(params, "connection", []))
        end

        id = answer["blocks"][end]["id"]
        moved = edit(project, path, Dict("move" => id, "place" => [2000, 40, 90]))
        @test block(moved, id)["place"] == [2000, 40, 90]
        # 다른 블록은 보이던 자리에 그대로 있다.
        @test all(block(moved, found["id"])["place"] == found["place"] for found in answer["blocks"] if found["id"] != id)
        @test all(found["placed"] for found in moved["blocks"])
        @test isequal(without_diagram(file_data(project, path)), params)
        # 원래의 글은 한 글자도 바뀌지 않고 뒤에 자리만 붙는다.
        @test startswith(file_text(project, path), rstrip(text))
        if basename(full) in solved
            _, moved_result = solve(project, path)
            @test moved_result == NuriCore.run_case(NuriCore.load_case(full))
        end
    end
end

@testset "모양의 신호 수가 풀이의 신호 수와 같다" begin
    for name in ("system/dc_motor.toml", "system/synchronizer.toml", "system/moist_air_sensors.toml", "system/two_phase_sensors.toml")
        case = NuriCore.load_case(joinpath(EXAMPLES, name))
        model = NuriDiagram.diagram_model(case.params)
        system = NuriSystem.system_from_case(case)
        for network in model.networks
            solver_block = system.blocks[findfirst(==(network.name), system.names)]
            @test length(NuriDiagram.network_signals(network, :input)) == NuriSystem.n_inputs(solver_block)
            @test length(NuriDiagram.network_signals(network, :output)) == NuriSystem.n_outputs(solver_block)
        end
    end
end

@testset "부품을 앞에 넣고 빼도 신호 선이 남는다" begin
    project = new_project()
    path = write_file(project, "sensors.toml", SENSOR_CASE)
    original = file_text(project, path)

    # 가운데의 전류 센서를 지우면 전압 센서의 번호가 2에서 1로 바뀐다.
    removed = edit(project, path, Dict("remove" => "net/I"))
    @test signals(removed) == setdiff(SENSOR_SIGNALS, [("net/I:1", "total:1")])
    @test [connection["from"] for connection in file_data(project, path)["connection"]] == ["level:1", "net:1", "double:1"]
    @test occursin("from = \"net:1\"   # 전압", file_text(project, path))
    @test any(problem -> problem["block"] == "total" && occursin("이어지지", problem["message"]), removed["problems"])

    revision = removed["revision"]
    call(project, "case_undo", "path" => path, "revision" => revision)
    @test file_text(project, path) == original

    # 새 부품은 뒤에 놓인다. 부품의 차례를 손으로 바꿔도 읽는 번호와 다시 쓰는 번호가 맞는다.
    added = edit(project, path, Dict("add" => "voltage_sensor", "name" => "U2"), Dict("connect" => [output("net/U2"), input("total", 1)]))
    @test signals(added) == Set([("level:1", "net/V:1"), ("net/U:1", "double:1"), ("net/U2:1", "total:1"), ("double:1", "total:2")])
    @test added["added"] == ["net/U2"]
    @test length(file_data(project, path)["connection"]) == 4
    first_removed = edit(project, path, Dict("remove" => "net/I"), Dict("remove" => "net/V"))
    @test signals(first_removed) == Set([("net/U:1", "double:1"), ("net/U2:1", "total:1"), ("double:1", "total:2")])
    @test [connection["from"] for connection in file_data(project, path)["connection"]] == ["net:1", "net:2", "double:1"]
end

const OPTION_CASE = """
[case]
name = "options"
solver = "system"

[simulation]
method = "bdf"
t_end = 1.0
n_steps = 10

[[block]]
name = "net"
type = "physical_network"

[[block.component]]
name = "motion"
type = "rotational_motion_sensor_ab"
nodes = ["shaft", "ground"]
velocity_port = true
angle_port = true

[[block.component]]
name = "drive"
type = "torque_actuator_ab"
nodes = ["ground", "shaft"]

[[block.component]]
name = "rotor"
type = "inertia_ab"
nodes = ["shaft", "f1"]
inertia = 1.0

[[block.component]]
name = "torque"
type = "torque_sensor_ab"
nodes = ["shaft", "end"]

[[block.component]]
name = "load"
type = "inertia_ab"
nodes = ["end", "f2"]
inertia = 1.0

[[block]]
name = "speed"
type = "gain"
k = 1.0

[[block]]
name = "angle"
type = "gain"
k = 1.0

[[block]]
name = "moment"
type = "gain"
k = 1.0

[[block]]
name = "one"
type = "constant"
value = 1.0

[[connection]]
from = "net:1"
to = "speed:1"

[[connection]]
from = "net:2"
to = "angle:1"

[[connection]]
from = "net:3"
to = "moment:1"

[[connection]]
from = "one:1"
to = "net:1"
"""; # 줄에 """만 있으면 정리 시험 (test/cleanup.jl)이 문서의 시작으로 읽는다.

@testset "값이 단자의 수를 바꾼다" begin
    project = new_project()
    path = write_file(project, "options.toml", OPTION_CASE)
    answer = call(project, "diagram_read", "path" => path)
    @test isempty(answer["problems"])
    @test ("net/torque:1", "moment:1") in signals(answer)

    # 속도 출력을 끄면 각도 출력이 1번이 된다. 각도와 토크의 선은 따라가고, 속도의 선은 지운다.
    changed = edit(project, path, Dict("set" => "net/motion", "key" => "velocity_port", "value" => false))
    @test length(block(changed, "net/motion")["outputs"]) == 1
    @test signals(changed) == Set([("net/motion:1", "angle:1"), ("net/torque:1", "moment:1"), ("one:1", "net/drive:1")])
    @test length(changed["notes"]) == 1
    @test any(problem -> problem["block"] == "speed", changed["problems"])

    # 열 포트를 켜고 끄는 부품: 없어진 포트의 절점만 지우고, 새 포트에는 새 절점을 준다.
    chambers = replace(OPTION_CASE, r"\[\[block.component\]\](.|\n)*?(?=\[\[block\]\]\nname = \"speed\")" => """
        [[block.component]]
        name = "tank"
        type = "constant_volume_chamber_ma"
        nodes = ["a", "b", "wall"]
        volume = 0.1
        num_ports = 2

        """, r"\[\[connection\]\](.|\n)*" => "")
    path = write_file(project, "ports.toml", chambers)
    @test length(block(call(project, "diagram_read", "path" => path), "net/tank")["ports"]) == 3
    more = edit(project, path, Dict("set" => "net/tank", "key" => "num_ports", "value" => 3))
    @test isempty(block(more, "net/tank")["problem"])
    @test file_data(project, path)["block"][1]["component"][1]["nodes"] == ["a", "b", "n1", "wall"]
    fewer = edit(project, path, Dict("set" => "net/tank", "key" => "num_ports", "value" => 1))
    @test isempty(block(fewer, "net/tank")["problem"])
    @test file_data(project, path)["block"][1]["component"][1]["nodes"] == ["a", "wall"]
end

@testset "값, 이름, 풀이 설정" begin
    project = new_project()
    path = write_file(project, "sensors.toml", SENSOR_CASE)
    edit(project, path, Dict("set" => "net/R", "key" => "R", "value" => 3.5))
    # 줄 하나만 바뀌고 주석은 남는다. 값만 바꿀 때는 자리를 적지 않는다.
    @test file_text(project, path) == replace(SENSOR_CASE, "R = 2.0" => "R = 3.5")
    edit(project, path, Dict("set" => "net/R", "key" => "R", "value" => nothing))
    @test !haskey(file_data(project, path)["block"][2]["component"][2], "R")
    unchanged = file_text(project, path)
    edit(project, path, Dict("set" => "net/R", "key" => "R", "value" => nothing))
    @test file_text(project, path) == unchanged

    # 만들 수 없는 값은 적히지만 문제로 알리고, 그동안 선은 남는다.
    broken = edit(project, path, Dict("set" => "net/C", "key" => "c", "value" => -1.0))
    @test !isempty(block(broken, "net/C")["problem"])
    @test any(problem -> problem["block"] == "net/C", broken["problems"])
    @test signals(broken) == SENSOR_SIGNALS
    @test length(block(broken, "net/C")["ports"]) == 2
    @test isempty(edit(project, path, Dict("set" => "net/C", "key" => "c", "value" => 0.1))["problems"])

    # 이름을 바꾸면 자리와 선이 따라간다.
    edit(project, path, Dict("move" => "net/U", "place" => [900, 300, 180]), Dict("move" => "double", "place" => [1100, 300]))
    renamed = edit(project, path, Dict("rename" => "net/U", "name" => "전압계"), Dict("rename" => "double", "name" => "두 배"))
    @test block(renamed, "net/전압계")["place"] == [900, 300, 180]
    @test block(renamed, "두 배")["place"] == [1100, 300, 0]
    @test ("net/전압계:1", "두 배:1") in signals(renamed)
    @test ("두 배:1", "total:2") in signals(renamed)
    @test isempty(renamed["problems"])
    places = file_data(project, path)["diagram"]["place"]
    @test length(places) == 8
    @test !haskey(places, "net/U")

    changed = edit(project, path, Dict("simulation" => Dict("t_end" => 2.0, "relative_tolerance" => 1e-8)))
    @test changed["simulation"]["t_end"] == 2.0
    @test occursin("method = \"bdf\"   # 가변 간격", file_text(project, path))
    # 고정 간격 방법은 오차 설정이 있으면 풀이가 거절하므로 함께 지운다.
    fixed = edit(project, path, Dict("simulation" => Dict("method" => "rk4")))
    @test !haskey(fixed["simulation"], "relative_tolerance")
    @test isempty(fixed["problems"])
    @test length(fixed["notes"]) == 1
    missing_end = edit(project, path, Dict("simulation" => Dict("t_end" => nothing)))
    @test any(problem -> occursin("t_end", problem["message"]), missing_end["problems"])
end

@testset "모델이 있는 부품" begin
    project = new_project()
    call(project, "diagram_create", "path" => "diode.toml")
    added = edit(project, "diode.toml", Dict("add" => "diode", "name" => "D", "values" => Dict("Vf" => 0.6)), Dict("add" => "diode", "model" => "exponential", "name" => "E"))
    @test block(added, "net/D")["model"] == "piecewise_linear"
    @test block(added, "net/E")["model"] == "exponential"
    @test keys(block(added, "net/D")["values"]) == ["Vf"]
    changed = edit(project, "diode.toml", Dict("set" => "net/D", "key" => "model", "value" => "exponential"))
    @test block(changed, "net/D")["model"] == "exponential"
    @test isempty(block(changed, "net/D")["problem"])
    @test isempty(block(changed, "net/D")["values"].entries)
    @test length(changed["notes"]) == 1
    test_rejected(project, "diode.toml", "invalid_value", Dict("set" => "net/D", "key" => "model", "value" => "magic"))
    # 멈춤쇠의 model은 갈래가 아니라 보통 값이다.
    stop = edit(project, "diode.toml", Dict("add" => "translational_hard_stop", "name" => "stop", "values" => Dict("model" => "fulldamped")))
    @test block(stop, "net/stop")["model"] == ""
end

@testset "잇기와 떼기" begin
    project = new_project()
    path = write_file(project, "sensors.toml", SENSOR_CASE)
    nodes_of(name) = only(component["nodes"] for component in file_data(project, path)["block"][2]["component"] if component["name"] == name)

    # 끝이 셋인 절점에서 하나를 떼면 나머지 둘은 이어져 있다.
    split_answer = edit(project, path, Dict("disconnect" => port("net/C", 1)))
    @test Set(["net/I:2", "net/U:1"]) in port_wires(split_answer)
    @test nodes_of("C") == ["n2", "ground"]
    joined = edit(project, path, Dict("connect" => [port("net/C", 1), port("net/U", 1)]))
    # 사람이 지은 이름이 저절로 지은 이름을 이긴다.
    @test nodes_of("C") == ["out", "ground"]
    @test Set(["net/I:2", "net/C:1", "net/U:1"]) in port_wires(joined)

    # 두 이름을 합치면 그 절점의 모든 포트가 따라간다.
    merged = edit(project, path, Dict("connect" => [port("net/R", 1), port("net/U", 1)]))
    @test Set(["net/V:1", "net/R:1", "net/I:2", "net/C:1", "net/U:1"]) in port_wires(merged)
    grounded = edit(project, path, Dict("connect" => [port("net/I", 1), "ground"]))
    @test nodes_of("I") == ["ground", "supply"]
    @test nodes_of("R") == ["supply", "ground"]
    @test "net/R:2" in grounds(grounded)
    lifted = edit(project, path, Dict("disconnect" => port("net/R", 2)))
    @test "net/R:2" ∉ grounds(lifted)
    @test "net/I:1" in grounds(lifted)
    to_ground = edit(project, path, Dict("connect" => [port("net/R", 2), port("net/I", 1)]))
    @test "net/R:2" in grounds(to_ground)

    # 입력에 있던 선은 바뀐다. 차례를 거꾸로 적어도 된다.
    swapped = edit(project, path, Dict("connect" => [input("double"), output("level")]))
    @test ("level:1", "double:1") in signals(swapped)
    @test ("net/U:1", "double:1") ∉ signals(swapped)
    @test length(file_data(project, path)["connection"]) == 4
    unplugged = edit(project, path, Dict("disconnect" => input("double")))
    @test length(signals(unplugged)) == 3
    fanned = edit(project, path, Dict("disconnect" => output("level")))
    @test ("level:1", "net/V:1") ∉ signals(fanned)
end

@testset "틀린 바꾸기는 아무것도 바꾸지 않는다" begin
    project = new_project()
    path = write_file(project, "sensors.toml", SENSOR_CASE)
    @test occursin("net/R", test_rejected(project, path, "unknown_block", Dict("remove" => "net/Rr")).hint)
    @test occursin("resistor", test_rejected(project, path, "unknown_type", Dict("add" => "resistr")).hint)
    test_rejected(project, path, "unknown_type", Dict("add" => "physical_network"))
    test_rejected(project, path, "unknown_type", Dict("add" => "diode", "model" => "magic"))
    test_rejected(project, path, "ambiguous_type", Dict("add" => "switch"))
    test_rejected(project, path, "unknown_key", Dict("add" => "resistor", "values" => Dict("r" => 1.0)))
    test_rejected(project, path, "unknown_key", Dict("set" => "net/R", "key" => "RR", "value" => 1.0))
    test_rejected(project, path, "required_key", Dict("set" => "double", "key" => "k", "value" => nothing))
    test_rejected(project, path, "invalid_change", Dict("set" => "net/R", "key" => "nodes", "value" => ["a", "b"]))
    test_rejected(project, path, "invalid_change", Dict("set" => "net/R", "key" => "R"))
    test_rejected(project, path, "invalid_change", Dict("remove" => "net/R", "move" => "net/R"))
    test_rejected(project, path, "invalid_change", Dict("remove" => "net/R", "place" => [0, 0, 0]))
    test_rejected(project, path, "invalid_change", Dict("erase" => "net/R"))
    @test occursin("port 1", test_rejected(project, path, "unknown_terminal", Dict("disconnect" => port("net/R", 3))).hint)
    test_rejected(project, path, "invalid_terminal", Dict("connect" => [port("net/R", 1), "node"]))
    test_rejected(project, path, "invalid_terminal", Dict("disconnect" => Dict("block" => "net/R", "side" => "left", "index" => 1)))
    test_rejected(project, path, "invalid_connection", Dict("connect" => [port("net/R", 1), input("double")]))
    test_rejected(project, path, "invalid_connection", Dict("connect" => [output("level"), output("double")]))
    test_rejected(project, path, "invalid_connection", Dict("connect" => [input("total", 1), input("double")]))
    test_rejected(project, path, "invalid_connection", Dict("connect" => [port("net/R", 1), port("net/R", 1)]))
    test_rejected(project, path, "invalid_connection", Dict("connect" => [input("double"), "ground"]))
    for name in ("a/b", "a:b", "ground", "n#T", "n#W", "n#U", "", " a", 3)
        test_rejected(project, path, "invalid_name", Dict("rename" => "net/R", "name" => name))
    end
    test_rejected(project, path, "duplicate_name", Dict("rename" => "net/R", "name" => "C"))
    test_rejected(project, path, "duplicate_name", Dict("rename" => "double", "name" => "net"))
    test_rejected(project, path, "duplicate_name", Dict("add" => "resistor", "name" => "R"))
    for place in ([NaN, 0, 0], [0, Inf, 0], [0, 0, 45], [0], "center", [nothing, 0, 0])
        test_rejected(project, path, "invalid_place", Dict("move" => "net/R", "place" => place))
    end
    test_rejected(project, path, "unknown_key", Dict("simulation" => Dict("tend" => 1.0)))
    test_rejected(project, path, "invalid_value", Dict("simulation" => Dict("n_steps" => 0)))
    test_rejected(project, path, "invalid_value", Dict("simulation" => Dict("method" => "magic")))

    # 다른 분야, 다른 망
    mixed = replace(SENSOR_CASE, "[[block]]\nname = \"double\"" => """
        [[block.component]]
        name = "M"
        type = "mass"
        nodes = ["m"]

        [[block]]
        name = "other"
        type = "electrical_network"

        [[block.component]]
        name = "R"
        type = "resistor"
        nodes = ["a", "ground"]

        [[block]]
        name = "double\"""")
    path = write_file(project, "mixed.toml", mixed)
    exception = test_rejected(project, path, "different_domains", Dict("connect" => [port("net/R", 1), port("net/M", 1)]))
    @test occursin("전기", exception.message) && occursin("병진", exception.message)
    test_rejected(project, path, "different_networks", Dict("connect" => [port("net/R", 1), port("other/R", 1)]))
end

@testset "되돌리기와 충돌" begin
    project = new_project()
    path = write_file(project, "sensors.toml", SENSOR_CASE)
    old_revision = call(project, "diagram_read", "path" => path)["revision"]
    answer = edit(project, path, Dict("add" => "resistor", "place" => [600, 600, 90], "name" => "R9"), Dict("connect" => [port("net/R9", 1), port("net/R", 1)]),
                  Dict("remove" => "double"), Dict("set" => "level", "key" => "value", "value" => 5.0))
    before = file_text(project, path)
    exception = error_of(() -> call(project, "diagram_edit", "path" => path, "revision" => old_revision, "changes" => [Dict("remove" => "net/R")]))
    @test exception.code == "conflict"
    @test file_text(project, path) == before
    history = call(project, "case_history", "path" => path)
    @test history["count"] == 1
    @test history["changes"][1]["author"] == "test"
    # 바꾸기가 넷이어도 되돌리기는 한 번이다.
    call(project, "case_undo", "path" => path, "revision" => answer["revision"])
    @test file_text(project, path) == SENSOR_CASE
    # 아무것도 바꾸지 않는 고치기는 기록을 남기지 않는다.
    edit(project, path, Dict("set" => "net/R", "key" => "R", "value" => 2.0))
    @test call(project, "case_history", "path" => path)["count"] == 0
    # Windows의 줄바꿈도 지킨다.
    windows_path = write_file(project, "windows.toml", replace(SENSOR_CASE, "\n" => "\r\n"))
    edit(project, windows_path, Dict("remove" => "net/I"))
    @test !occursin(r"[^\r]\n", file_text(project, windows_path))
end

@testset "풀 수 없는 까닭" begin
    project = new_project()
    problems_of(text) = call(project, "diagram_read", "path" => write_file(project, "bad.toml", text))["problems"]
    has_problem(text, id, words) = any(problem -> problem["block"] == id && occursin(words, problem["message"]), problems_of(text))
    @test has_problem(replace(SENSOR_CASE, "type = \"resistor\"" => "type = \"resistorr\""), "net/R", "resistorr")
    @test has_problem(replace(SENSOR_CASE, "R = 2.0" => "R = \"a\""), "net/R", "")
    @test has_problem(replace(SENSOR_CASE, "[\"supply\", \"n1\"]" => "[\"supply\"]"), "net/R", "포트는 2개")
    @test has_problem(replace(SENSOR_CASE, "\"net:2\"" => "\"net:7\""), "double", "net:7")
    @test has_problem(replace(SENSOR_CASE, "to = \"total:2\"" => "to = \"total:1\""), "total", "둘 이상")
    @test has_problem(replace(SENSOR_CASE, "to = \"total:2\"" => "to = \"total:1\""), "total", "이어지지")
    @test has_problem(replace(SENSOR_CASE, "n_steps = 50" => ""), "", "n_steps")
    @test has_problem(replace(SENSOR_CASE, "name = \"C\"" => "name = \"R\""), "net/R", "이름이 같은")
    # 전기 절점에 질량을 잇는다.
    @test has_problem(replace(SENSOR_CASE, "type = \"current_sensor\"\nnodes = [\"n1\", \"out\"]" => "type = \"mass\"\nnodes = [\"n1\"]"), "net/I", "병진")
    # 조립해 봐야 아는 문제: 유체 물성이 같은 회로에 둘 있다.
    fluid = read(joinpath(EXAMPLES, "system", "isothermal_liquid_basic.toml"), String)
    properties = match(r"\[\[block\.component\]\]\nname = \"([^\"]+)\"\ntype = \"isothermal_liquid_properties_il\"(\n.+)*", fluid)
    @test properties !== nothing
    twice = replace(fluid, properties.match => properties.match * "\n\n" * replace(properties.match, "name = \"$(properties[1])\"" => "name = \"twin\""))
    @test any(problem -> occursin("twin", problem["message"]) && occursin("물성", problem["message"]), problems_of(twice))

    # 없는 번호를 가리키던 선은, 부품을 놓아 그 번호가 생겨도 새 부품에 붙지 않는다.
    path = write_file(project, "dangling.toml", replace(SENSOR_CASE, "\"net:2\"" => "\"net:3\""))
    answer = edit(project, path, Dict("add" => "voltage_sensor", "name" => "new"))
    @test all(wire -> wire[2] != "double:1", signals(answer))
    @test length(answer["notes"]) == 1
end

@testset "합성 부품과 짝 절점이 있는 부품" begin
    project = new_project()
    path = write_file(project, "sync.toml", read(joinpath(EXAMPLES, "system", "synchronizer.toml"), String))
    before = call(project, "diagram_read", "path" => path)
    composite = only(found for found in before["blocks"] if found["type"] == "synchronizer")
    @test length(composite["ports"]) == 3
    @test length(composite["outputs"]) > 0
    # 합성 부품의 앞뒤에서 센서를 넣고 빼도 그 신호는 같은 단자에 남는다.
    movable = [found["id"] for found in before["blocks"] if occursin("sensor", found["type"]) && found["id"] != composite["id"]]
    extra = edit(project, path, Dict("add" => "rotational_motion_sensor", "name" => "extra"))
    @test signals(before) ⊆ signals(extra)
    if !isempty(movable)
        removed = edit(project, path, Dict("remove" => movable[1]))
        kept = Set(wire for wire in signals(before) if !startswith(wire[1], movable[1] * ":"))
        @test signals(removed) == kept
    end

    path = write_file(project, "gas.toml", read(joinpath(EXAMPLES, "system", "gas_basic.toml"), String))
    gas = call(project, "diagram_read", "path" => path)
    gas_wires = [wire for wire in gas["wires"] if wire["kind"] == "port" && wire["domain"] == "gas"]
    @test !isempty(gas_wires)
    # 압력과 온도의 짝 절점은 포트 하나, 선 하나로 센다.
    for (found, table) in zip([found for found in gas["blocks"] if found["kind"] == "component"], [component for table in file_data(project, path)["block"] for component in get(table, "component", [])])
        @test length(found["ports"]) == length(table["nodes"])
    end
    terminal = gas_wires[1]["ends"][1]
    split_answer = edit(project, path, Dict("disconnect" => port(terminal["block"], terminal["index"])))
    joined = edit(project, path, Dict("connect" => [port(gas_wires[1]["ends"][2]["block"], gas_wires[1]["ends"][2]["index"]), port(terminal["block"], terminal["index"])]))
    @test port_wires(joined) == port_wires(gas)
    @test port_wires(split_answer) != port_wires(gas)
    @test isempty(joined["problems"])
end

@testset "빈 케이스에서 RC 회로를 만들어 푼다" begin
    project = new_project()
    created = call(project, "diagram_create", "path" => "new/folder/rc.toml")
    @test created["name"] == "rc"
    @test isempty(created["blocks"])
    @test error_of(() -> call(project, "diagram_create", "path" => "new/folder/rc.toml")).code == "already_exists"
    @test error_of(() -> call(project, "diagram_create", "path" => "rc.txt")).code == "invalid_path"
    @test error_of(() -> call(project, "diagram_create", "path" => "../rc.toml")).code == "outside_project"

    voltage_V, resistance_Ohm, capacitance_F = 5.0, 2.0, 0.1
    path = "new/folder/rc.toml"
    placed = edit(project, path, Dict("add" => "dc_voltage_source", "place" => [100, 200, 90], "values" => Dict("v0" => voltage_V)),
                  Dict("add" => "resistor", "place" => [300, 100, 0], "values" => Dict("R" => resistance_Ohm)),
                  Dict("add" => "capacitor", "place" => [500, 200, 90], "values" => Dict("c" => capacitance_F, "r" => 0.0, "g" => 0.0)),
                  Dict("add" => "voltage_sensor", "place" => [703, 196, 90]))
    source, resistor, capacitor, sensor = placed["added"]
    @test source == "net/dc_voltage_source1"
    @test block(placed, sensor)["place"] == [700, 200, 90]
    @test isempty(port_wires(placed))
    answer = edit(project, path, Dict("connect" => [port(source, 1), port(resistor, 1)]), Dict("connect" => [port(resistor, 2), port(capacitor, 1)]),
                  Dict("connect" => [port(capacitor, 1), port(sensor, 1)]), Dict("connect" => [port(source, 2), "ground"]),
                  Dict("connect" => [port(capacitor, 2), port(source, 2)]), Dict("connect" => [port(sensor, 2), "ground"]))
    @test isempty(answer["problems"])
    @test length(grounds(answer)) == 3

    case, result = solve(project, path)
    answer = result_record(case, result)
    series = only(answer["series"])
    @test series["name"] == "$(sensor):1"
    @test series["unit"] == "V"
    @test (series["along"], series["along_unit"]) == ("time", "s")
    times_s = series["along_values"]
    exact_V = voltage_V .* (1 .- exp.(-times_s ./ (resistance_Ohm * capacitance_F)))
    @test length(times_s) == 201
    @test maximum(abs, series["values"] .- exact_V) < 1e-4
    @test only(answer["quantities"])["name"] == "$(sensor):1"
    @test only(answer["quantities"])["value"] == series["values"][end]
    @test answer["summary"] == NuriCore.result_summary(case, result)
    @test parse_json(json_text(answer))["series"][1]["values"][end] ≈ series["values"][end]
end

@testset "자리를 주지 않고 만든 그림은 선을 따라 늘어선다" begin
    project = new_project()
    call(project, "diagram_create", "path" => "loop.toml")
    answer = edit(project, "loop.toml", Dict("add" => "step", "name" => "u"), Dict("add" => "gain", "name" => "k"), Dict("add" => "integrator", "name" => "x"),
                  Dict("connect" => [output("u"), input("k")]), Dict("connect" => [output("k"), input("x")]))
    @test isempty(answer["problems"])
    @test block(answer, "u")["place"][1] < block(answer, "k")["place"][1] < block(answer, "x")["place"][1]
    @test !any(found["placed"] for found in answer["blocks"])
    # 꼭 필요한 값은 저절로 적는다.
    @test issubset(["t_step", "before", "after"], keys(file_data(project, "loop.toml")["block"][1]))
    # 자리가 있는 그림에 자리 없이 놓으면 빈자리를 찾는다.
    edit(project, "loop.toml", Dict("move" => "u", "place" => [100, 100, 0]))
    more = edit(project, "loop.toml", Dict("add" => "gain"), Dict("add" => "gain"))
    @test more["added"] == ["gain1", "gain2"]
    @test all(found["placed"] for found in more["blocks"])
    @test !has_overlap(more)
    # 마지막 부품을 지우면 빈 망도 지운다.
    edit(project, "loop.toml", Dict("add" => "resistor", "name" => "R"))
    emptied = edit(project, "loop.toml", Dict("remove" => "net/R"))
    @test all(table["type"] != "physical_network" for table in file_data(project, "loop.toml")["block"])
    @test !haskey(file_data(project, "loop.toml")["diagram"]["place"], "net/R")
end

@testset "결과의 이름" begin
    project = new_project()
    path = write_file(project, "sensors.toml", SENSOR_CASE)
    case, result = solve(project, path)
    answer = result_record(case, result)
    names = [series["name"] for series in answer["series"]]
    @test Set(names) == Set(["level:1", "net/I:1", "net/U:1", "double:1", "total:1"])
    values = Dict(series["name"] => series["values"] for series in answer["series"])
    @test values["double:1"] ≈ 2 .* values["net/U:1"]
    # 망의 출력을 되돌릴 수 없으면 망의 번호로 부른다.
    short = NuriSystem.SimulationResult([0.0, 1.0], Dict("net" => [1.0 2.0; 3.0 4.0; 5.0 6.0]), ["net"])
    @test [entry["name"] for entry in result_record(case, short)["quantities"]] == ["net:1", "net:2", "net:3"]
end

@testset "빠르기" begin
    # 블록 32개인 사다리 회로를 읽는 시간. 처음 부를 때의 컴파일은 빼고 잰다.
    components = join(["[[block.component]]\nname = \"R$(i)\"\ntype = \"resistor\"\nnodes = [\"a$(i)\", \"a$(i + 1)\"]\n\n" *
                       "[[block.component]]\nname = \"C$(i)\"\ntype = \"capacitor\"\nnodes = [\"a$(i + 1)\", \"ground\"]\n\n" for i in 1:15])
    project = new_project()
    path = write_file(project, "ladder.toml", "[case]\nname = \"ladder\"\nsolver = \"system\"\n\n[simulation]\nmethod = \"bdf\"\nt_end = 1.0\nn_steps = 10\n\n" *
                      "[[block]]\nname = \"net\"\ntype = \"physical_network\"\n\n[[block.component]]\nname = \"V\"\ntype = \"dc_voltage_source\"\nnodes = [\"a1\", \"ground\"]\n\n" *
                      "$(components)[[block.component]]\nname = \"U\"\ntype = \"voltage_sensor\"\nnodes = [\"a16\", \"ground\"]\n")
    @test isempty(edit(project, path, Dict("move" => "net/V", "place" => [0, 0, 0]))["problems"])
    read_time_s = minimum(@elapsed(call(project, "diagram_read", "path" => path)) for _ in 1:3)
    @test read_time_s < 0.3
    edit_time_s = minimum(@elapsed(edit(project, path, Dict("move" => "net/V", "place" => [0, 20i, 0]))) for i in 1:3)
    @test edit_time_s < 0.6
    @info "그림 조작의 시간 [s]" read_time_s edit_time_s
end

end
