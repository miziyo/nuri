# 자주 부르는 조작을 한 번 돌려, 번역한 코드를 패키지 캐시에 넣는다. 명령줄과 MCP가 첫 조작에 바로 답하게 한다.
# 건너뛰는 조건은 packages/NuriHeat3D/src/precompile_workload.jl과 같다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    @eval let example = joinpath(code_root(), "examples", "solid3d", "plate_hole_pull.toml"), step = joinpath(code_root(), "examples", "step", "plate_hole.step")
        if isfile(example) && isfile(step)
            __init__()
            mktempdir() do folder
                mkpath(joinpath(folder, "examples", "step"))
                cp(step, joinpath(folder, "examples", "step", "plate_hole.step"))
                project = Project(folder)
                call(name, input...) = parse_json(json_text(call_operation(project, name, Dict{String, Any}(input...)); indent=2))
                call("solver_list")
                call("solver_describe", "solver" => "solid3d_static")
                call("block_list", "search" => "resistor")
                call("block_describe", "name" => "resistor")
                call("block_describe", "name" => "integrator")
                call("shape_inspect", "path" => "examples/step/plate_hole.step")
                created = call("case_create", "path" => "plate.toml", "text" => read(example, String))
                edits = Any[Dict{String, Any}("set" => "mesh.element_size", "value" => 0.004), Dict{String, Any}("remove" => "analysis")]
                edited = call("case_edit", "path" => "plate.toml", "revision" => created["revision"], "edits" => edits)
                call("case_undo", "path" => "plate.toml", "revision" => edited["revision"])
                call("case_watch", "path" => "plate.toml")
                call("case_read", "path" => "plate.toml")
                call("case_check", "path" => "plate.toml")
                call("run_list")
                # 스케치를 그릴 때마다 부른다. 번역해 두지 않으면 처음 그은 선이 몇 초 뒤에 나온다.
                corners = Dict{String, Any}("p1" => ["0 mm", "0 mm"], "p2" => ["40 mm", "0 mm"], "p3" => ["40 mm", "20 mm"], "p4" => ["0 mm", "20 mm"])
                edges = Any[Dict{String, Any}("id" => "l$number", "from" => "p$number", "to" => "p$(mod1(number + 1, 4))") for number in 1:4]
                rules = Any[Dict{String, Any}("rule" => "horizontal", "of" => ["l1"]), Dict{String, Any}("rule" => "vertical", "of" => ["l2"])]
                sketch = Dict{String, Any}("points" => corners, "edges" => edges, "circles" => Any[], "rules" => rules)
                call("model_create", "path" => "sketch.toml", "text" => "[model]\nname = \"sketch\"\n")
                call("sketch_solve", "path" => "sketch.toml", "sketch" => sketch)
                # 3D 결과의 점을 누를 때 부른다. 풀지 않고 지어낸 값으로 결과 파일을 만든다.
                run_id = "precompile"
                mkpath(joinpath(runs_folder(project), run_id))
                write(joinpath(runs_folder(project), run_id, "status.json"), "{}")
                field = surface_field(NuriGeometry.boundary_faces(NuriGeometry.shape_from_table(Dict{String, Any}("step" => step))), (point, normal) -> ((0.0, 0.0, 0.0), 1.0))
                write_surface(joinpath(runs_folder(project), run_id), field, field_arrays(field, "von_mises"),
                              [record("name" => "von_mises", "unit" => "Pa", "lowest" => 0.0, "limit" => 1.0), record("name" => "displacement", "unit" => "m", "lowest" => 0.0, "limit" => 1.0)])
                call("result_probe", "run_id" => run_id, "points" => Any[Dict{String, Any}("point_m" => Any[0.0, 0.02, 0.0])])
                parse_cli_input(find_operation("case_check"), ["plate.toml"], folder)
                # 틀린 케이스와 오류의 길도 번역해 둔다.
                write(joinpath(folder, "wrong.toml"), "[case]\nname = \"x\"\nsolver = \"heat3d_steady\"\n[mash]\n")
                call("case_check", "path" => "wrong.toml")
                try
                    call_operation(project, "case_read", Dict{String, Any}("path" => "none.toml"))
                catch exception
                    json_text(error_record(exception); indent=2)
                end
            end
        end
    end
end
