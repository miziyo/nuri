# 화면이 처음 부르는 조작을 한 번 돌려, 번역한 코드를 패키지 캐시에 넣는다: 만들고, 고치고, 읽고, 결과를 표로 바꾼다.
# 건너뛰는 조건은 packages/NuriHeat3D/src/precompile_workload.jl과 같다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    mktempdir() do folder
        project = Project(folder)
        terminal(block, side, index) = Dict{String, Any}("block" => block, "side" => side, "index" => index)
        # 조작은 JSON으로 묻고 답한다.
        ask(handler, input...) = NuriOperations.parse_json(json_text(handler(project, NuriOperations.parse_json(json_text(record(input...))))))
        function edit(revision, changes...)
            return ask(diagram_edit, "path" => "rc.toml", "revision" => revision, "changes" => collect(changes), "author" => "precompile")
        end
        created = ask(diagram_create, "path" => "rc.toml")
        placed = edit(created["revision"], record("add" => "controlled_voltage_source", "name" => "V", "place" => [100, 100, 0]),
                      record("add" => "resistor", "name" => "R", "place" => [300, 100, 0], "values" => record("R" => 2.0)),
                      record("add" => "capacitor", "name" => "C", "place" => [500, 100, 90]), record("add" => "voltage_sensor", "name" => "S"),
                      record("add" => "constant", "name" => "u"))
        joined = edit(placed["revision"], record("connect" => [terminal("net/V", "port", 1), terminal("net/R", "port", 1)]),
                      record("connect" => [terminal("net/R", "port", 2), terminal("net/C", "port", 1)]),
                      record("connect" => [terminal("net/S", "port", 1), terminal("net/C", "port", 1)]),
                      record("connect" => [terminal("net/V", "port", 2), "ground"]), record("connect" => [terminal("net/C", "port", 2), "ground"]),
                      record("connect" => [terminal("net/S", "port", 2), "ground"]),
                      record("connect" => [terminal("u", "output", 1), terminal("net/V", "input", 1)]))
        changed = edit(joined["revision"], record("move" => "net/R", "place" => [300, 200, 90]), record("set" => "net/R", "key" => "R", "value" => 3),
                       record("rename" => "u", "name" => "level"), record("simulation" => record("t_end" => 0.5)))
        cut = edit(changed["revision"], record("disconnect" => terminal("net/S", "port", 1)), record("remove" => "level"))
        ask(NuriOperations.case_undo, "path" => "rc.toml", "revision" => cut["revision"])
        ask(diagram_read, "path" => "rc.toml")
        try
            edit(changed["revision"], record("remove" => "net/none"))
        catch exception
            json_text(NuriOperations.error_record(exception))
        end
        case = NuriCore.load_case(joinpath(folder, "rc.toml"))
        outputs = Dict("level" => [1.0 1.0], "net" => [0.0 0.5])
        NuriOperations.result_record(case, NuriSystem.SimulationResult([0.0, 0.5], outputs, ["level", "net"]))
    end
end
