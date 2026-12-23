# 솔버, 블록, 형상을 저장소의 코드를 읽지 않고 알아내기.

@testset "솔버와 블록과 형상 보기" begin
    call(name; input...) = call_operation(EXAMPLES, name, Dict{String, Any}(String(key) => value for (key, value) in input))
    solvers = call("solver_list")["solvers"]
    @test [entry["name"] for entry in solvers] == NuriCore.available_solvers()
    for solver in ("solid3d_static", "solid3d_modal", "solid3d_harmonic", "solid3d_contact", "heat3d_steady", "heat3d_transient"), variant in ("",)
        @test occursin("solver = \"$(solver)\"", call("solver_describe"; solver=solver)["example_text"])
    end
    @test length(call("solver_describe"; solver="flow3d")["variants"]) == 3
    for (position, variant) in enumerate(("external", "internal", "free_surface"))
        description = call("solver_describe"; solver="flow3d", variant=variant)
        # 예제가 정말 그 갈래로 검사된다.
        @test check_case_text(EXAMPLES, description["example_text"])["variant"] == variant
    end
    @test !call("solver_describe"; solver="echo")["keys_checked"]
    @test failure_code(EXAMPLES, "solver_describe", Dict("solver" => "없음")) == "not_found"

    found = call("block_list"; search="resistor", limit=1000)
    @test "resistor" in [entry["name"] for entry in found["blocks"]]
    resistor = call("block_describe"; name="resistor")["models"][1]
    @test resistor["keys"][1]["name"] == "R" && resistor["keys"][1]["field"] == "resistance_Ohm"
    @test length(call("block_describe"; name="diode")["models"]) > 1
    @test call("block_describe"; name="gain")["kind"] == "block"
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
