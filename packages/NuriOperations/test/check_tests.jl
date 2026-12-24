# 케이스 검사: 맞는 케이스는 통과하고, 틀린 키는 모두 잡는다.

const CHECKED_SOLVERS = ("solid3d_static", "solid3d_modal", "solid3d_harmonic", "solid3d_random", "solid3d_contact", "heat3d_steady", "heat3d_transient", "flow3d")

function checked_examples()
    found = String[]
    for (folder, _, files) in walkdir(joinpath(REPOSITORY, "examples")), file in files
        path = joinpath(folder, file)
        # examples/cad의 파일은 케이스가 아니라 CAD 모델이다.
        if endswith(file, ".toml") && get(get(TOML.parsefile(path), "case", Dict()), "solver", "") in CHECKED_SOLVERS
            push!(found, path)
        end
    end
    return sort!(found)
end

error_codes(text) = [issue["code"] for issue in check_case_text(EXAMPLES, text)["errors"]]

# 케이스 안의 모든 키를 차례로 찾아 `visit(표, 키, 경로)`를 부른다.
function visit_keys(visit, value, path="")
    if value isa AbstractDict
        for name in sort!(collect(keys(value)))
            visit(value, name, isempty(path) ? name : "$(path).$(name)")
            visit_keys(visit, value[name], isempty(path) ? name : "$(path).$(name)")
        end
    elseif value isa AbstractVector
        for (position, item) in enumerate(value)
            visit_keys(visit, item, "$(path)[$(position)]")
        end
    end
end

@testset "케이스 검사" begin
    @testset "예제가 통과한다: $(basename(path))" for path in checked_examples()
        check = check_case_text(EXAMPLES, read(path, String))
        @test check["keys_checked"]
        @test isempty(check["errors"])
    end

    @testset "틀린 키를 모두 잡는다: $(basename(path))" for path in checked_examples()
        params = TOML.parsefile(path)
        missed = String[]
        # 갈래를 고르는 표의 이름은 틀리면 다른 갈래로 검사된다: 오류가 나면 충분하고, 맞는 이름을 알려 주는지는 따로 본다.
        branch_names = ("free_surface", "port", "wall", "gas", "zone")
        visit_keys(params) do table, name, place
            wrong_name = name * "x"
            table[wrong_name] = pop!(table, name)
            check = check_case_text(EXAMPLES, sprint(TOML.print, params))
            table[name] = pop!(table, wrong_name)
            has_hint = any(issue -> issue["code"] == "unknown_key" && endswith(issue["where"], wrong_name) && occursin(repr(name), issue["hint"]), check["errors"])
            is_caught = !check["ok"] && (has_hint || name in branch_names || name == "case" || place == "case.solver")
            if !is_caught
                push!(missed, place)
            end
        end
        @test isempty(missed)
    end

    @testset "틀린 값" begin
        text = example_text("solid3d/plate_hole_pull.toml")
        change(pair) = (@assert occursin(pair.first, text); replace(text, pair; count=1))
        @test error_codes(change("youngs_modulus = 200e9" => "youngs_modulus = \"200 GPa\"")) == ["wrong_type"]
        @test error_codes(change("youngs_modulus = 200e9" => "youngs_modulus = -1")) == ["out_of_range"]
        @test error_codes(change("youngs_modulus = 200e9" => "")) == ["missing_key"]
        @test error_codes(change("buckling_check = \"off\"" => "buckling_check = \"no\"")) == ["invalid_choice"]
        @test error_codes(change("components = [\"x\"]" => "components = [\"w\"]")) == ["invalid_choice"]
        @test error_codes(change("pressure = -100e6" => "pressure = -100e6\nforce = [1, 0, 0]")) == ["conflicting_keys"]
        @test error_codes(change("pressure = -100e6" => "")) == ["missing_key"]
        @test error_codes(change("pressure = -100e6" => "force = [1, 0]")) == ["wrong_length"]
        @test error_codes(change("[mesh]" => "[[mesh]]")) == ["wrong_type"]
        @test error_codes(change("solid3d_static" => "solid3d_statik")) == ["unknown_solver"]
        @test error_codes(change("[mesh]" => "[mesh")) == ["invalid_toml"]
        @test error_codes(change("\"examples/step/plate_hole.step\"" => "\"없는.step\"")) == ["not_found"]
        @test error_codes(change("\"examples/step/plate_hole.step\"" => "\"../../etc/passwd\"")) == ["outside_project"]
        @test error_codes(change("faces = [6]" => "faces = [8]")) == ["unknown_face"]
        @test error_codes(change("faces = [6]" => "faces = [\"bolt.1.wall\"]")) == ["unknown_face"]
        issue = check_case_text(EXAMPLES, change("faces = [6]" => "faces = [8]"))["errors"][1]
        @test issue["where"] == "load[1].faces"
        @test startswith(split(change("faces = [6]" => "faces = [8]"), '\n')[issue["line"]], "faces = [8]")
    end

    @testset "고른 값에 따라 달라지는 키" begin
        heat = example_text("heat3d/plate_hole_step.toml")
        convection = first(filter(line -> startswith(line, "h = "), split(heat, '\n')))
        @test error_codes(replace(heat, convection => ""; count=1)) == ["missing_key"]
        @test error_codes(replace(heat, convection => convection * "\nflux = 1.0"; count=1)) == ["unused_key"]
        flow = example_text("flow3d/pipe_tee.toml")
        @test "missing_key" in error_codes(replace(flow, r"(?m)^velocity = .*$" => ""))
        @test "unknown_key" in error_codes(flow * "\n[domain]\nlower = [0, 0, 0]\nupper = [1, 1, 1]\n")
    end

    @testset "부품이 여럿인 열전도와 그 온도로 푸는 열응력" begin
        heat = example_text("structural_tutorials/thermomech_bimetal_heat.toml")
        @test isempty(error_codes(heat))
        @test error_codes(replace(heat, "conductivity = 13.5" => "")) == ["missing_key"]
        @test isempty(error_codes(replace(heat, "conductivity = 13.5" => "") * "\n[material]\nconductivity = 1.0\n"))
        @test error_codes(heat * "\n[[contact]]\nparts = [\"copper\"]\n") == ["wrong_length"]
        @test error_codes(replace(heat, r"(?m)^part = .*$" => ""; count=1)) == ["missing_key"]
        # STEP 조립품: 부품은 입체로 고르고, 조건에는 조립품 전체의 면 번호만 적어도 된다.
        layers = example_text("heat3d/two_layer_strip.toml")
        @test isempty(error_codes(layers))
        @test error_codes(replace(layers, "faces = [5]" => "")) == ["missing_key"]
        @test error_codes(replace(layers, "faces = [5]" => "faces = [13]")) == ["unknown_face"]
        @test error_codes(replace(layers, "[geometry]\nstep = \"examples/step/two_layer_strip.step\"" => "", r"(?m)^faces = .*$" => "part = \"solid #386\"")) != String[]
        plain = example_text("heat3d/plate_hole_step.toml")
        issue = only(check_case_text(EXAMPLES, replace(plain, r"(?m)^conductivity = .*$" => ""))["errors"])
        @test issue["code"] == "missing_key" && issue["where"] == "material.conductivity"

        plates = example_text("structural_tutorials/cavity_radiation_plates.toml")
        @test isempty(error_codes(plates)) && isempty(error_codes(example_text("structural_tutorials/furnace_heating.toml")))
        @test isempty(error_codes(replace(plates, "emissivity = 0.02" => "emissivity = 0.02\ncavity = \"gap\"\nambient = 300.0")))
        @test error_codes(replace(plates, "emissivity = 0.02" => ""; count=1)) == ["missing_key"]

        stress = example_text("structural_tutorials/thermomech_bimetal.toml")
        heat_file = "examples/structural_tutorials/thermomech_bimetal_heat.toml"
        change(file) = replace(stress, heat_file => file)
        @test isempty(error_codes(stress))
        @test error_codes(change("examples/없는.toml")) == ["not_found"]
        @test error_codes(change("../밖.toml")) == ["outside_project"]
        @test error_codes(change("examples/structural_tutorials/thermomech_bimetal.toml")) == ["bad_value"]
    end

    @testset "키 표가 없는 솔버는 검사하지 못한다고 말한다" begin
        check = check_case_text(EXAMPLES, "[case]\nname = \"x\"\nsolver = \"echo\"\n[anything]\na = 1\n")
        @test check["ok"] && !check["keys_checked"]
        @test check["warnings"][1]["code"] == "keys_not_checked"
    end
    @test error_codes("") == ["missing_key"]
    @test edit_distance("fixd", "fixed") == 1 && edit_distance("", "ab") == 2
end

# ---- 솔버 코드와 키 표가 어긋나지 않는지 ----

key_names(spec::KeySpec) = union([spec.name], (key_names(inner) for inner in spec.keys)...)
schema_names(solvers) = union((key_names(schema.root) for solver in solvers for schema in case_schemas(solver))...)

# 솔버 코드가 케이스에서 읽는 키: get(표, "키"…), haskey(표, "키"), 표["키"], required_entry(표, "키"), decide_setting!(…, 표, "키").
const KEY_READS = (r"\b(?:get|haskey|required_entry|required_key|optional_vector)\((?:[^()\"]|\([^()]*\))*,\s*\"([a-z_0-9]+)\"",
                   r"\bdecide_setting!\([^\"]*,\s*\"([a-z_0-9]+)\"", r"[a-z_]\[\"([a-z_0-9]+)\"\]")

function keys_read_by(files)
    found = Set{String}()
    for file in files, line in eachline(file)
        if !startswith(strip(line), "#")
            for pattern in KEY_READS, read in eachmatch(pattern, line; overlap=true)
                push!(found, read.captures[1])
            end
        end
    end
    return found
end

source_files(package, names) = [joinpath(REPOSITORY, "packages", package, "src", name) for name in names]

@testset "솔버가 읽는 키가 키 표에 모두 있다" begin
    # assembly_faces, number, solved는 솔버가 스스로 넣는 값이고, "auto"는 키가 아니라 기본값이다. force는 구조의 하중에만 있다.
    groups = [(CHECKED_SOLVERS[1:5], source_files("NuriSolid3D", ["case_solver.jl", "modal_case.jl", "harmonic_case.jl", "random_case.jl", "contact_case.jl", "heat_case.jl"]) ∪ source_files("NuriGeometry", ["step/assembly.jl"]), ["assembly_faces", "auto", "solved"]),
              (CHECKED_SOLVERS[6:7], source_files("NuriHeat3D", ["case_solver.jl", "heat_assembly_case.jl"]) ∪ source_files("NuriGeometry", ["step/assembly.jl"]), ["assembly_faces", "number", "force"]),
              (CHECKED_SOLVERS[8:8], source_files("NuriFlow3D", ["case_solver.jl", "octree_case.jl", "octree_resolution.jl", "internal_flow_case.jl", "internal_heat_case.jl", "free_surface_case.jl"]), String[]),
              (CHECKED_SOLVERS, source_files("NuriGeometry", ["shape_table.jl"]), String[])]
    for (solvers, files, ignored) in groups
        reads = keys_read_by(files)
        @test length(reads) > 9
        # 여기서 실패하면 packages/NuriOperations/src/schema_*.jl에 그 키를 더한다.
        @test isempty(sort!(collect(setdiff(reads, schema_names(solvers), ignored))))
    end
end
