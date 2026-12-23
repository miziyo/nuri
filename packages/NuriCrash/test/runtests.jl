# NuriCrash 단위 시험: 격자, 재료, 이론식, 입력 파일, 기록 읽기, 결과 검사, 케이스 표, 바깥 프로그램 오류.
# OpenCourant 없이 돈다. 실제로 푸는 시험은 benchmarks/bench_crash3d.jl에 있다.

using Test
using NuriCore
using NuriCrash

function example_params()
    return Dict{String, Any}(
        "geometry" => Dict{String, Any}("shape" => "box_tube", "width" => 0.06, "length" => 0.24, "thickness" => 0.0015),
        "material" => Dict{String, Any}("density" => 7800.0, "youngs_modulus" => 205e9, "poisson_ratio" => 0.3,
                                        "yield_stress" => 300e6, "hardening_coefficient" => 200e6,
                                        "hardening_exponent" => 0.5),
        "impact" => Dict{String, Any}("speed" => 10.0, "mass" => 80.0))
end

# 일정한 힘으로 멈추는 기록을 만든다: 거리 δ(t) = v t − a t² / 2.
function steady_history(; duration_s=0.02, drift_J=0.0, stop=true)
    time_s = collect(range(0.0, duration_s; length=101))
    speed_m_s = 10.0
    deceleration = stop ? speed_m_s / duration_s : 0.5 * speed_m_s / duration_s
    velocity = speed_m_s .- deceleration .* time_s
    distance = speed_m_s .* time_s .- deceleration .* time_s .^ 2 ./ 2
    kinetic = 40.0 .* velocity .^ 2
    internal = kinetic[1] .- kinetic .+ drift_J .* time_s ./ duration_s
    zero_record = zero(time_s)
    return CrashHistory(time_s, internal, kinetic, zero_record, zero_record, zero_record,
                        80.0 .* (speed_m_s .- velocity), distance, velocity)
end

@testset "NuriCrash" begin
    problem = tube_impact_from_params(example_params())

    @testset "각관 격자" begin
        mesh = box_tube_mesh(0.06, 0.04, 0.2, 0.01)
        @test element_count(mesh) == (6 + 4) * 2 * 20
        @test node_count(mesh) == (6 + 4) * 2 * 21
        @test sort(unique(vec(mesh.quads))) == 1:node_count(mesh)
        # 휨이 없으면 넓이는 둘레 × 길이다.
        @test NuriCrash.mesh_area(mesh) ≈ 2 * (0.06 + 0.04) * 0.2 rtol = 1e-12
        # 바깥 법선: (모서리 1→2) × (모서리 1→4)가 단면 중심에서 멀어진다.
        for element in 1:element_count(mesh)
            corners = mesh.nodes_m[:, mesh.quads[:, element]]
            along = corners[:, 2] - corners[:, 1]
            up = corners[:, 4] - corners[:, 1]
            normal = [along[2] * up[3] - along[3] * up[2], along[3] * up[1] - along[1] * up[3]]
            @test normal[1] * corners[1, 1] + normal[2] * corners[2, 1] > 0
        end
        # 휨은 모서리를 움직이지 않고, 첫 접힘 길이 밖에는 없다.
        bent = box_tube_mesh(0.06, 0.06, 0.2, 0.01; imperfection_m=0.0003, fold_length_m=0.034)
        straight = box_tube_mesh(0.06, 0.06, 0.2, 0.01)
        moved = abs.(bent.nodes_m - straight.nodes_m)
        @test 0.0002 < maximum(moved) <= 0.0003
        @test maximum(moved[:, straight.nodes_m[3, :] .> 0.034]) == 0
        corner = (abs.(straight.nodes_m[1, :]) .> 0.0299) .& (abs.(straight.nodes_m[2, :]) .> 0.0299)
        @test maximum(moved[:, corner]) < 1e-15
        @test_throws ArgumentError box_tube_mesh(0.0, 0.06, 0.2, 0.01)
    end

    @testset "재료와 접힘 이론" begin
        material = problem.material
        @test plastic_stress(material, 0.25) ≈ 400e6
        # 평균 응력을 수치 적분과 비교한다.
        strains = range(0.0, 0.2; length=200_001)
        midpoints = (strains[1:end-1] .+ strains[2:end]) ./ 2
        average = sum(strain -> plastic_stress(material, strain), midpoints) / length(midpoints)
        @test mean_flow_stress(material) ≈ average rtol = 1e-6
        # 손 계산: 13.06 · 360 MPa · 1.5^(5/3) · 60^(1/3) mm² = 36.2 kN, 1.966 · 1.5^(1/3) · 60^(2/3) = 34.5 mm
        @test box_tube_mean_crush_force(360e6, 0.06, 0.0015) ≈ 36.2e3 rtol = 2e-3
        @test box_tube_fold_length(0.06, 0.0015) ≈ 34.5e-3 rtol = 2e-3
        @test_throws ArgumentError PowerLawPlastic(density_kg_m3=7800, youngs_modulus_Pa=2e11, poisson_ratio=0.5,
                                                   yield_stress_Pa=3e8)
    end

    @testset "입력 파일" begin
        mktempdir() do folder
            model_path, settings_path = write_opencourant_input(folder, problem; name="tube")
            lines = readlines(model_path)
            after(keyword) = findfirst(==(keyword), lines)
            # 절점 줄: 번호 10칸, 좌표 20칸씩 (mm). 첫 절점은 (−30, −30, 처음 틈)이다.
            first_node = lines[after("/NODE") + 1]
            @test length(first_node) == 70
            @test parse(Int, first_node[1:10]) == 1
            @test parse(Float64, first_node[11:30]) ≈ -30.0
            node_lines = after("/PART/1") - after("/NODE") - 1
            @test node_lines == node_count(problem.mesh) + 1
            @test after("/RBODY/1") - after("/SHELL/1") - 1 == element_count(problem.mesh)
            # 단위 바꾸기: 밀도 kg/mm³, 응력 GPa, 속도 mm/ms
            material_line = after("/MAT/PLAS_JOHNS/1")
            @test parse(Float64, lines[material_line + 3][1:20]) ≈ 7.8e-6
            @test parse(Float64, lines[material_line + 5][1:20]) ≈ 205.0
            @test parse(Float64, lines[material_line + 7][1:20]) ≈ 0.3
            @test parse(Float64, lines[after("/INIVEL/TRA/1") + 2][41:60]) ≈ -10.0
            @test lines[end] == "/END"
            settings = readlines(settings_path)
            @test parse(Float64, settings[2]) ≈ 1e3 * problem.end_time_s
            @test "/ANIM/DT" in settings
            write_opencourant_input(folder, problem; name="tube", save_frames=false)
            @test !("/ANIM/DT" in readlines(settings_path))
        end
    end

    @testset "시간 기록 읽기" begin
        names = ["time", "INTERNAL ENERGY", "KINETIC ENERGY", "ROTATION ENERGY", "EXTERNAL WORK", "CONTACT ENERGY",
                 "HOURGLASS ENERGY"]
        append!(names, ["nuri_wall   1 nuri_wall  var $(i)" for i in 1:6])
        append!(names, ["nuri_mass   2353   var $(i)" for i in 7:12])
        header = join(["\"$(name)\"" for name in names], ",")
        gap_mm = 1e3 * NuriCrash.start_gap(problem)
        record(time, crush, velocity, impulse) =
            join([time, 1.0, 2.0, 0.5, -0.25, 0.125, 0.0, 0, 0, -impulse, 0, 0, 0, 0, 0, -(crush + gap_mm), 0, 0, -velocity], ",")
        mktempdir() do folder
            path = joinpath(folder, "history.csv")
            write(path, join([header, record(0.0, 0.0, 10.0, 0.0), record(2.0, 15.0, 5.0, 400.0)], "\n") * "\n")
            history = read_opencourant_history(path, problem)
            @test history.time_s ≈ [0.0, 0.002]
            @test history.kinetic_energy_J ≈ [2.5, 2.5]
            @test history.external_work_J ≈ [-0.25, -0.25]
            @test history.mass_displacement_m ≈ [0.0, 0.015] atol = 1e-15
            @test history.mass_velocity_m_s ≈ [10.0, 5.0]
            @test history.wall_impulse_N_s ≈ [0.0, 400.0]
            write(path, replace(read(path, String), "nuri_wall" => "other"))
            @test_throws ErrorException read_opencourant_history(path, problem)
        end
    end

    @testset "결과 검사" begin
        result = CrashResult(problem, steady_history())
        @test result.crush_m ≈ 0.1
        @test result.mean_force_N ≈ 4000 / 0.1
        @test energy_drift(result.history) < 1e-12
        @test isempty(result.warnings)
        @test occursin("전체 에너지", only(crash_warnings(problem, steady_history(drift_J=100.0))))
        @test occursin("end_time", only(crash_warnings(problem, steady_history(duration_s=0.01, stop=false))))
        @test occursin("70%", only(crash_warnings(problem, steady_history(duration_s=0.04))))
        @test occursin("질량", only(crash_warnings(problem, steady_history(); added_mass_fraction=0.05)))
    end

    @testset "케이스 표와 자동 설정" begin
        log = NuriCore.DecisionLog()
        automatic = tube_impact_from_params(example_params(); log=log)
        @test [decision.name for decision in log] == ["mesh.element_size", "impact.end_time"]
        @test all(decision -> decision.mode == :auto, log)
        # 폭 60 mm가 정수 개로 나뉜다.
        @test 0.06 / automatic.element_size_m ≈ round(0.06 / automatic.element_size_m)
        @test initial_kinetic_energy(automatic) ≈ 4034 rtol = 1e-3
        wrong_key = example_params()
        wrong_key["impact"]["spede"] = 1.0
        @test_throws ArgumentError tube_impact_from_params(wrong_key)
        wrong_shape = example_params()
        wrong_shape["geometry"]["shape"] = "sphere"
        @test_throws ArgumentError tube_impact_from_params(wrong_shape)
        coarse = example_params()
        coarse["mesh"] = Dict{String, Any}("element_size" => 0.03)
        @test_throws ArgumentError tube_impact_from_params(coarse)
        @test "crash3d" in available_solvers()
    end

    @testset "바깥 프로그램 찾기와 오류" begin
        withenv("NURI_OPENCOURANT_PATH" => nothing) do
            message = try
                find_opencourant()
            catch exception
                sprint(showerror, exception)
            end
            @test occursin("NURI_OPENCOURANT_PATH", message)
        end
        mktempdir() do folder
            @test_throws ArgumentError find_opencourant(folder)
        end
        if Sys.islinux()
            # 가짜 프로그램으로 실패 경로를 확인한다: starter가 오류를 내면 그 글이 예외에 담긴다.
            mktempdir() do folder
                mkpath(joinpath(folder, "hm_cfg_files"))
                mkpath(joinpath(folder, "exec"))
                programs = [NuriCrash.executable_path(folder, "starter", "double"),
                            NuriCrash.executable_path(folder, "engine", "double"),
                            NuriCrash.converter_path(folder, "th_to_csv")]
                for program in programs
                    write(program, "#!/bin/sh\necho ' ** ERROR TRAPPED'\necho ' ERROR ID : 760'\nexit 3\n")
                    chmod(program, 0o755)
                end
                solver = OpenCourant(path=folder, threads=1)
                @test_throws "ERROR ID : 760" solve_crash(solver, problem)
                @test_throws ArgumentError solve_crash(solver, problem; name="bad name")
                write(programs[1], "#!/bin/sh\necho ok\n")
                write(programs[2], "#!/bin/sh\necho 'stopped early'\n")
                @test_throws "stopped early" solve_crash(solver, problem)
            end
        end
    end
end
