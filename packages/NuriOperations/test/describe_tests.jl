# 솔버, 블록, 형상을 저장소의 코드를 읽지 않고 알아내기.

@testset "솔버와 블록과 형상 보기" begin
    call(name; input...) = call_operation(EXAMPLES, name, Dict{String, Any}(String(key) => value for (key, value) in input))
    solvers = call("solver_list")["solvers"]
    @test [entry["name"] for entry in solvers] == NuriCore.available_solvers()
    for solver in ("solid3d_static", "solid3d_modal", "solid3d_harmonic", "solid3d_random", "solid3d_contact", "heat3d_steady", "heat3d_transient"), variant in ("",)
        @test occursin("solver = \"$(solver)\"", call("solver_describe"; solver=solver)["example_text"])
    end
    @test length(call("solver_describe"; solver="flow3d")["variants"]) == 5
    for (position, variant) in enumerate(("external", "internal", "free_surface", "compressible", "zones"))
        description = call("solver_describe"; solver="flow3d", variant=variant)
        # 예제가 정말 그 갈래로 검사된다.
        @test check_case_text(EXAMPLES, description["example_text"])["variant"] == variant
    end
    # 에이전트는 저장소의 파일을 읽을 수 없으므로, 답에 예제의 글이 통째로 든다.
    for solver in ("multibody", "system", "conjugate_heat3d")
        if solver in NuriCore.available_solvers()
            @test occursin("solver = \"$(solver)\"", call("solver_describe"; solver=solver)["example_text"])
        end
    end
    @test occursin("type = \"gain\"", call("block_describe"; name="gain")["example_text"])
    @test !call("solver_describe"; solver="echo")["keys_checked"]
    @test failure_code(EXAMPLES, "solver_describe", Dict("solver" => "없음")) == "not_found"

    found = call("block_list"; search="resistor", limit=1000)
    @test "resistor" in [entry["name"] for entry in found["blocks"]]
    resistor = call("block_describe"; name="resistor")["models"][1]
    @test resistor["keys"][1]["name"] == "R" && resistor["keys"][1]["field"] == "resistance_Ohm"
    @test length(call("block_describe"; name="diode")["models"]) > 1
    gain = call("block_describe"; name="gain")
    @test [(entry["name"], entry["required"]) for entry in gain["keys"]] == [("k", "always")]
    @test !isempty(gain["documentation"]) && occursin("required(params, \"k\")", gain["reading_code"])
    @test get(only(call("block_describe"; name="sample_hold")["keys"]), "default", "") == "0"
    integrator = Dict(entry["name"] => entry["required"] for entry in call("block_describe"; name="integrator")["keys"])
    @test call("block_describe"; name="switch")["block_with_same_name"]["kind"] == "block"
    @test all(name -> !isempty(call("block_describe"; name=name)["documentation"]), ("saturation", "dead_zone"))
    @test integrator["xu"] == "sometimes" && integrator["saturation_spec"] == "no"
    @test failure_code(EXAMPLES, "block_describe", Dict("name" => "resistr")) == "not_found"

    shape = call("shape_inspect"; path="examples/step/plate_hole.step")
    @test shape["face_count"] == 7
    @test collect(shape["size_m"]) ≈ [0.1, 0.06, 0.01]
    # 판 100 × 60 × 10 mm에서 반지름 8 mm 구멍을 뺀 부피. 삼각형으로 바꾼 오차가 있다.
    @test shape["volume_m3"] ≈ (0.1 * 0.06 - π * 0.008^2) * 0.01 rtol=1e-3
    @test only(face["radius_m"] for face in shape["faces"] if haskey(face, "is_hole")) ≈ 0.008
    shapes = call("shape_inspect"; path="examples/solid3d/bolted_plates.toml")["shapes"]
    @test length(shapes) == 3
end

# 예제가 쓰는 블록의 키를 모두 block_describe로 알 수 있다 (찾은 키나, 함께 보이는 코드에 있다).
@testset "1D 블록의 키" begin
    folder = joinpath(REPOSITORY, "examples", "system")
    checked = 0
    for file in filter(endswith(".toml"), readdir(folder)), block in get(TOML.parsefile(joinpath(folder, file)), "block", [])
        if block["type"] ∉ keys(NuriSystem.BLOCK_TYPES) || block["type"] in ("physical_network", "electrical_network")
            continue
        end
        description = call_operation(EXAMPLES, "block_describe", Dict("name" => block["type"]))
        description = get(description, "block_with_same_name", description)
        names = [entry["name"] for entry in description["keys"]]
        for key in setdiff(keys(block), ("name", "type"))
            checked += 1
            @test key in names || occursin(key, description["reading_code"])
        end
    end
    @test checked > 20
end
