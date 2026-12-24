# 열전도 케이스의 온도로 푸는 열응력. 이 패키지는 열전도 패키지를 모르므로, 정해진 온도를 주는 가짜 열 솔버를 잠시 등록한다.

struct KnownTemperature
    field::Any
end

const HEAT_RUNS = Ref(0)

function NuriCore.temperature_field(result::KnownTemperature; time_s=nothing)
    return x -> result.field(x, time_s === nothing ? 1.0 : time_s)
end

function with_known_heat_solver(body)
    previous = get(NuriCore.SOLVERS, "heat3d_steady", nothing)
    HEAT_RUNS[] = 0
    register_solver!("heat3d_steady", function (_)
        HEAT_RUNS[] += 1
        return KnownTemperature((x, time_s) -> 300 + 1000 * time_s * x[1])
    end)
    try
        mktempdir(body)
    finally
        previous === nothing ? delete!(NuriCore.SOLVERS, "heat3d_steady") : (NuriCore.SOLVERS["heat3d_steady"] = previous)
    end
end

@testset "열전도 케이스의 온도로 푸는 열응력" begin
    with_known_heat_solver() do folder
        heat_file = joinpath(folder, "heat.toml")
        write(heat_file, "[case]\nname = \"heat\"\nsolver = \"heat3d_steady\"\n")
        part(name, x) = """
            [[part]]
            name = "$(name)"
            [part.geometry]
            shapes = [{ type = "box", center = [$(x), 0.05, 0.05], size = [0.1, 0.1, 0.1] }]
            """
        text(solver, geometry, temperature, rest) = """
            [case]
            name = "bar"
            solver = "$(solver)"
            $(geometry)
            [material]
            youngs_modulus = 200e9
            poisson_ratio = 0.3
            density = 8000.0
            thermal_expansion = 1e-5
            [mesh]
            element_size = 0.05
            [temperature]
            $(temperature)
            $(rest)
            """
        box = "[[geometry.shapes]]\ntype = \"box\"\ncenter = [0.1, 0.05, 0.05]\nsize = [0.2, 0.1, 0.1]\n"
        fixed = "[[fixed]]\nface = \"x_min\"\ncomponents = [\"normal\"]\n[[fixed]]\nedge = [[0.0, 0.0, 0.0], [0.0, 0.1, 0.0]]\ncomponents = [\"z\"]\n" *
                "[[fixed]]\nedge = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.1]]\ncomponents = [\"y\"]\n"
        function solve_text(content)
            path = joinpath(folder, "bar.toml")
            write(path, content)
            return run_case(load_case(path))
        end
        from_heat = "heat_case = $(repr(heat_file))\nreference = 280.0\n"

        # ΔT = 20 + 1000 x. 1차식 온도에서는 응력이 없고 u_x = α (20 x + 500 (x² − y² − z²)) + 모서리를 잡은 만큼의 보정. 식을 적어 준 케이스와 같아야 한다.
        result = solve_text(text("solid3d_static", box, from_heat, fixed))
        written = solve_text(text("solid3d_static", box, "rise = 20.0\ngradient = [1000.0, 0.0, 0.0]\n", fixed))
        @test HEAT_RUNS[] == 1
        @test result.solution.u ≈ written.solution.u rtol = 1e-9
        @test any(decision -> decision.name == "temperature.heat_case", result.decisions.decisions)

        halfway = solve_text(text("solid3d_static", box, from_heat * "time = 0.5\n", fixed))
        written = solve_text(text("solid3d_static", box, "rise = 20.0\ngradient = [500.0, 0.0, 0.0]\n", fixed))
        @test halfway.solution.u ≈ written.solution.u rtol = 1e-9

        # 부품과 격자를 여러 번 만들어도 열전도는 한 번만 푼다.
        HEAT_RUNS[] = 0
        two_parts = part("left", 0.05) * part("right", 0.15)
        bonded = "[[fixed]]\nface = \"x_min\"\npart = \"left\"\n[[contact]]\nparts = [\"left\", \"right\"]\ntype = \"bonded\"\n" *
                 "[[point]]\nname = \"tip\"\nposition = [0.2, 0.05, 0.05]\npart = \"right\"\n"
        assembled = solve_text(text("solid3d_contact", two_parts, from_heat, bonded))
        @test HEAT_RUNS[] == 1
        @test only(assembled.points).displacement_m[1] ≈ 1e-5 * (20 * 0.2 + 500 * 0.2^2) rtol = 0.05

        for wrong in ("heat_case = $(repr(heat_file))\n", from_heat * "rise = 1.0\n", "heat_case = $(repr(joinpath(folder, "bar.toml")))\nreference = 280.0\n")
            @test_throws ArgumentError solve_text(text("solid3d_static", box, wrong, fixed))
        end
    end
end
