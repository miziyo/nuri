# 화면 모양: 바꾸기, 되돌리기, 저장한 모양, 틀린 값 막기, 손으로 고친 파일.

panel(look, name) = look["layout"]["panels"][name]
theme(look, name) = only(filter(entry -> entry["name"] == name, look["theme"]))["value"]
object(pairs...) = Dict{String, Any}(pairs...)

@testset "화면 모양" begin
    with_project() do project, folder
        file(name) = joinpath(folder, "ui", name)
        edit(; input...) = call(project, "ui_edit"; input...)
        first_look = call(project, "ui_read")
        @test isempty(first_look["problems"]) && !first_look["can_undo"]
        @test !ispath(joinpath(folder, "ui"))
        # 패널마다 코드 파일이 있고, 그 이름이 배치에 있다.
        code = readdir(joinpath(pkgdir(NuriScreen), "web", "panels"))
        @test sort!([splitext(name)[1] for name in code]) == sort!(collect(keys(first_look["layout"]["panels"])))
        @test all(entry -> !isempty(entry["text"]), first_look["theme"])

        moved = edit(; layout=object("panels" => object("faces" => object("area" => "right", "hidden" => true))), author="claude")
        @test panel(moved, "faces")["area"] == "right" && panel(moved, "faces")["hidden"]
        @test panel(moved, "faces")["title"] == panel(first_look, "faces")["title"]
        @test parse_json(read(file("layout.json"), String)) == object("panels" => object("faces" => object("area" => "right", "hidden" => true)))
        # 처음 값으로 돌아가면 파일에서 빠진다.
        edit(; layout=object("panels" => object("faces" => object("hidden" => false))))
        @test !occursin("hidden", read(file("layout.json"), String))

        colored = edit(; theme=object("accent" => "#00aa77", "font-size" => "16px"), css=".bar { color: red; }")
        @test theme(colored, "accent") == "#00aa77" && theme(colored, "text") == theme(first_look, "text")
        @test colored["css"] == ".bar { color: red; }"
        @test theme(edit(; theme=object("accent" => nothing)), "accent") == theme(first_look, "accent")
        @test occursin("--font-size: 16px;", read(file("theme.css"), String))

        @testset "한 줄에 여러 변수를 적은 CSS" begin
            css = ":root { --accent: #123456; --background: #0000ff; /* 바탕 */ --accent-text: #eee }\n.x { color: red; }"
            values(text) = Dict(entry.name => entry.value for entry in NuriScreen.theme_values(text))
            @test values(css) == Dict("accent" => "#123456", "background" => "#0000ff", "accent-text" => "#eee")
            @test values(NuriScreen.change_theme(css, object("accent" => "#fff"))) == merge(values(css), Dict("accent" => "#fff"))
            @test values(NuriScreen.change_theme(css, object("accent" => nothing))) == Dict("background" => "#0000ff", "accent-text" => "#eee")
            @test values(NuriScreen.change_theme(css, object("accent-text" => "#000"))) == merge(values(css), Dict("accent-text" => "#000"))
            added = NuriScreen.change_theme(css, object("line" => "#111"))
            @test values(added) == merge(values(css), Dict("line" => "#111")) && occursin("/* 바탕 */", added)
            @test NuriScreen.free_css(added) == ".x { color: red; }"
        end

        @testset "틀린 값은 아무것도 바꾸지 않는다" begin
            before = (read(file("layout.json")), read(file("theme.css")))
            @test failure(project, "ui_edit"; layout=object("panels" => object("facs" => object("hidden" => true)))) == ("invalid_input", "layout.panels.facs")
            @test failure(project, "ui_edit"; layout=object("panels" => object("faces" => object("area" => "middle")))) == ("invalid_input", "layout.panels.faces.area")
            @test failure(project, "ui_edit"; layout=object("areas" => object("left" => object("size" => 1e9)))) == ("invalid_input", "layout.areas.left.size")
            @test failure(project, "ui_edit"; theme=object("accent" => "red; } body { display: none")) == ("invalid_input", "theme.accent")
            @test failure(project, "ui_edit"; theme=object("accent" => "url(http://example.com)")) == ("invalid_input", "theme.accent")
            @test failure(project, "ui_edit"; theme=object("font-size" => "크게")) == ("invalid_input", "theme.font-size")
            @test failure(project, "ui_edit"; theme=object("none" => "1px")) == ("invalid_input", "theme.none")
            @test failure(project, "ui_edit"; save_as="../x")[1] == "invalid_input"
            @test failure(project, "ui_edit"; use="없는 모양")[1] == "not_found"
            @test failure(project, "ui_edit"; undo=true, reset=true)[1] == "invalid_input"
            @test failure(project, "ui_edit")[1] == "invalid_input"
            @test (read(file("layout.json")), read(file("theme.css"))) == before
        end

        @testset "저장한 모양" begin
            saved = edit(; save_as="내 모양")
            @test saved["presets"]["own"] == ["내 모양"]
            dark = edit(; use="어둡게")
            @test theme(dark, "panel") != theme(first_look, "panel")
            @test panel(dark, "faces")["area"] == "right" # 색만 바꾸는 모양이다.
            back = edit(; use="내 모양")
            @test theme(back, "font-size") == "16px" && back["css"] == ".bar { color: red; }"
            for name in back["presets"]["built_in"]
                @test isempty(edit(; use=name)["problems"])
            end
            @test isempty(edit(; remove_preset="내 모양")["presets"]["own"])
            @test failure(project, "ui_edit"; remove_preset="어둡게")[1] == "not_found"
        end

        @testset "되돌리기와 처음 모양" begin
            before = edit(; theme=object("accent" => "#123456"))
            reset = edit(; reset=true)
            @test reset["layout"] == first_look["layout"] && !isfile(file("theme.css")) && !isfile(file("layout.json"))
            undone = edit(; undo=true)
            @test undone["layout"] == before["layout"] && theme(undone, "accent") == "#123456"
            write(file("theme.css"), ":root {\n  --accent: #654321; /* 내가 고름 */\n}\n")
            @test failure(project, "ui_edit"; undo=true)[1] == "conflict"
            @test theme(edit(; theme=object("line" => "#111")), "accent") == "#654321"
            @test occursin("내가 고름", read(file("theme.css"), String))
        end

        @testset "손으로 고친 파일이 틀려도 화면은 열린다" begin
            write(file("layout.json"), "{\"panels\": {\"faces\": {\"area\": \"달\", \"title\": \"표면\"}, \"x\": 3}}")
            write(file("theme.css"), ":root { --accent: 12px; }")
            look = call(project, "ui_read")
            @test panel(look, "faces")["title"] == "표면" && panel(look, "faces")["area"] == "left"
            @test sort!([problem["where"] for problem in look["problems"]]) == ["panels.faces.area", "panels.x", "theme.accent"]
            write(file("layout.json"), "{")
            broken = call(project, "ui_read")
            @test broken["layout"] == first_look["layout"] && broken["problems"][1]["where"] == "ui/layout.json"
            @test call(project, "ui_read"; default=true)["problems"] == []
        end
    end
end
