# 주석과 순서를 지키는 케이스 고치기.

const EDIT_SAMPLE = """
# 머리 주석
[case]
name = "판"   # 이름 주석
solver = "solid3d_static"

[mesh]
element_size = "auto"   # 크기 # 주석

# 첫 하중 설명
[[load]]
faces = [6]             # x = 0.05
force = [
    1.0,  # 안쪽 주석
    2.0,
    3.0,
]

# 둘째 하중 설명
[[load]]
faces = [7]
pressure = 1e6

[[part]]
name = "a # b"
[part.mesh]
element_size = 0.1
[[part]]
name = 'c'
geometry = { step = "x.step", step_tolerance = 0.1 }
"""

edited(edits...) = edit_toml(EDIT_SAMPLE, collect(Any, edits))
set(path, value) = Dict{String, Any}("set" => path, "value" => value)
append(path, value) = Dict{String, Any}("append" => path, "value" => value)
remove(path) = Dict{String, Any}("remove" => path)

@testset "케이스 고치기" begin
    @testset "문장의 자리" begin
        statements = toml_statements(split(EDIT_SAMPLE, '\n'))
        @test toml_line_of(statements, parse_path("load[2].pressure")) == 21
        @test toml_line_of(statements, parse_path("load[1].force")) == 12
        @test toml_line_of(statements, parse_path("part[1].mesh.element_size")) == 26
        @test toml_line_of(statements, parse_path("part[2].geometry.step")) == 29
        @test toml_line_of(statements, parse_path("mesh.없는키")) == 6
        @test path_text(parse_path("load[2].\"a b\".c")) == "load[2].\"a b\".c"
        @test_throws OperationError parse_path("load..x")
        @test_throws OperationError parse_path("[1]")
        @test_throws OperationError parse_path("")
    end
    @testset "값 바꾸기는 그 줄만 바꾼다" begin
        text = edited(set("mesh.element_size", 0.002))
        @test text == replace(EDIT_SAMPLE, "element_size = \"auto\"   # 크기" => "element_size = 0.002   # 크기")
        text = edited(set("load[1].force", Any[0, 0, 5.5]))
        @test occursin("faces = [6]             # x = 0.05\nforce = [0, 0, 5.5]\n\n# 둘째", text)
        @test TOML.parse(edited(set("load[1].force[2]", 9.0)))["load"][1]["force"] == [1.0, 9.0, 3.0]
        @test TOML.parse(edited(set("case.name", "따옴표 \" # 와 \\")))["case"]["name"] == "따옴표 \" # 와 \\"
        @test occursin("\"   # 이름 주석", edited(set("case.name", "x # y")))
    end
    @testset "안쪽 표의 값" begin
        parsed = TOML.parse(edited(set("part[2].geometry.step", "y.step")))
        @test parsed["part"][2]["geometry"] == Dict("step" => "y.step", "step_tolerance" => 0.1)
    end
    @testset "새 키와 새 표" begin
        text = edited(set("mesh.max_dofs", 1000), set("analysis.buckling_check", "off"), set("load[2].part", "a"))
        parsed = TOML.parse(text)
        @test parsed["mesh"] == Dict("element_size" => "auto", "max_dofs" => 1000)
        @test parsed["analysis"] == Dict("buckling_check" => "off")
        @test parsed["load"][2]["part"] == "a"
        @test all(comment -> occursin(comment, text), ("# 머리 주석", "# 첫 하중 설명", "# 안쪽 주석", "# 둘째 하중 설명"))
        # 배열 표의 원소에 딸린 새 표는 그 원소에 붙는다.
        @test TOML.parse(edited(set("part[1].material.density", 1.0)))["part"][1]["material"] == Dict("density" => 1.0)
        @test TOML.parse(edited(set("part[2].material.density", 1.0)))["part"][2]["material"] == Dict("density" => 1.0)
        @test TOML.parse(edited(set("mesh", Dict("element_size" => 0.5))))["mesh"] == Dict("element_size" => 0.5)
        @test TOML.parse(edited(set("load[1]", Dict("faces" => [1], "pressure" => 2))))["load"][1] == Dict("faces" => [1], "pressure" => 2)
    end
    @testset "목록에 더하기" begin
        parsed = TOML.parse(edited(append("load", Dict("faces" => ["bolt.1.wall"], "force" => [1, 2, 3])), append("fixed", Dict("face" => "x_min")),
                                   append("load[2].faces", 8), append("part[1].geometry.shapes", Dict("type" => "sphere"))))
        @test length(parsed["load"]) == 3 && parsed["load"][3]["force"] == [1, 2, 3]
        @test parsed["fixed"] == [Dict("face" => "x_min")]
        @test parsed["load"][2]["faces"] == [7, 8]
        @test parsed["part"][1]["geometry"]["shapes"] == [Dict("type" => "sphere")]
        @test !haskey(parsed["part"][2]["geometry"], "shapes")
    end
    @testset "지우기" begin
        text = edited(remove("load[1]"))
        @test TOML.parse(text)["load"] == [Dict("faces" => [7], "pressure" => 1e6)]
        @test occursin("# 둘째 하중 설명", text) && !occursin("안쪽 주석", text)
        @test !haskey(TOML.parse(edited(remove("load[1]"), remove("load[1]"))), "load")
        @test !haskey(TOML.parse(edited(remove("mesh"))), "mesh")
        @test TOML.parse(edited(remove("part[1]")))["part"][1]["name"] == "c"
        @test TOML.parse(edited(remove("load[1].force[3]")))["load"][1]["force"] == [1.0, 2.0]
        @test TOML.parse(edited(remove("part[2].geometry.step_tolerance")))["part"][2]["geometry"] == Dict("step" => "x.step")
    end
    @testset "Windows 줄 끝을 지킨다" begin
        text = edit_toml(replace(EDIT_SAMPLE, "\n" => "\r\n"), [set("mesh.element_size", 0.002)])
        @test count("\r\n", text) == count("\n", EDIT_SAMPLE) && !occursin(r"[^\r]\n", text)
    end
    @testset "틀린 고치기: $(edit)" for edit in (set("load[3].pressure", 1), set("load..x", 1), remove("mesh.없음"), set("mesh.element_size", nothing), Dict("set" => "mesh.x"),
                                            Dict("remove" => "mesh", "value" => 1), Dict("set" => "a", "remove" => "b"), append("mesh.element_size", 1), 3,
                                            set("case.name.x", 1), append("fixed", 1))
        @test_throws OperationError edit_toml(EDIT_SAMPLE, Any[edit])
    end
end
