# NuriCrash 단위 시험: 격자, 재료, 이론식, 입력 파일, 기록 읽기, 결과 검사, 케이스 표, 바깥 프로그램 오류.
# OpenCourant 없이 돈다. 실제로 푸는 시험은 benchmarks/bench_crash3d.jl에 있다.

using Test
using NuriCore
using NuriCrash
using NuriGeometry

const EXAMPLE_STEP = joinpath(@__DIR__, "..", "..", "..", "examples", "step")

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
                        80.0 .* (speed_m_s .- velocity), distance, velocity, reshape(internal, :, 1), reshape(distance, :, 1),
                        zeros(101, 0), zeros(101, 0), Matrix{Bool}(undef, 101, 0))
end

@testset "NuriCrash" begin
    problem = wall_impact_from_params(example_params())

    @testset "각관 격자" begin
        mesh = box_tube_mesh(0.06, 0.04, 0.2, 0.01, 0.0015)
        @test element_count(mesh) == (6 + 4) * 2 * 20
        @test node_count(mesh) == (6 + 4) * 2 * 21
        @test sort(unique(vec(mesh.quads))) == 1:node_count(mesh)
        # 휨이 없으면 재료 부피는 둘레 × 길이 × 두께다.
        @test NuriCrash.material_volume(mesh) ≈ 2 * (0.06 + 0.04) * 0.2 * 0.0015 rtol = 1e-12
        # 바깥 법선: (모서리 1→2) × (모서리 1→4)가 단면 중심에서 멀어진다.
        for element in 1:element_count(mesh)
            corners = mesh.nodes_m[:, mesh.quads[:, element]]
            along = corners[:, 2] - corners[:, 1]
            up = corners[:, 4] - corners[:, 1]
            normal = [along[2] * up[3] - along[3] * up[2], along[3] * up[1] - along[1] * up[3]]
            @test normal[1] * corners[1, 1] + normal[2] * corners[2, 1] > 0
        end
        # 휨은 모서리를 움직이지 않고, 첫 접힘 길이 밖에는 없다.
        bent = box_tube_mesh(0.06, 0.06, 0.2, 0.01, 0.0015; imperfection_m=0.0003, fold_length_m=0.034)
        straight = box_tube_mesh(0.06, 0.06, 0.2, 0.01, 0.0015)
        moved = abs.(bent.nodes_m - straight.nodes_m)
        @test 0.0002 < maximum(moved) <= 0.0003
        @test maximum(moved[:, straight.nodes_m[3, :] .> 0.034]) == 0
        corner = (abs.(straight.nodes_m[1, :]) .> 0.0299) .& (abs.(straight.nodes_m[2, :]) .> 0.0299)
        @test maximum(moved[:, corner]) < 1e-15
        @test_throws ArgumentError box_tube_mesh(0.0, 0.06, 0.2, 0.01, 0.0015)
    end

    @testset "재료와 접힘 이론" begin
        material = only(problem.parts).material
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
            model_path, settings_path = write_opencourant_input(folder, problem; name="part")
            lines = readlines(model_path)
            after(keyword) = findfirst(==(keyword), lines)
            # 절점 줄: 번호 10칸, 좌표 20칸씩 (mm). 첫 절점은 (−30, −30, 처음 틈)이다.
            first_node = lines[after("/NODE") + 1]
            @test length(first_node) == 70
            @test parse(Int, first_node[1:10]) == 1
            @test parse(Float64, first_node[11:30]) ≈ -30.0
            node_lines = after("/PART/1") - after("/NODE") - 1
            @test node_lines == NuriCrash.total_node_count(problem) + 1
            @test after("/SURF/PART/201") - after("/SHELL/1") - 1 == NuriCrash.total_element_count(problem)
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
            write_opencourant_input(folder, problem; name="part", save_frames=false)
            @test !("/ANIM/DT" in readlines(settings_path))
        end
    end

    @testset "시간 기록 읽기" begin
        names = ["time", "INTERNAL ENERGY", "KINETIC ENERGY", "ROTATION ENERGY", "EXTERNAL WORK", "CONTACT ENERGY",
                 "HOURGLASS ENERGY"]
        append!(names, ["nuri_wall   1 nuri_wall  var $(i)" for i in 1:6])
        append!(names, ["nuri_nodes   1 $(NuriCrash.node_record(NuriCrash.tracked_node(problem)))   var $(i)" for i in 7:12])
        front, rear = NuriCrash.end_nodes(problem, 1)
        for name in ("nuri_part_001", NuriCrash.node_record(front), NuriCrash.node_record(rear))
            append!(names, ["$(name)  7   var $(i)" for i in 1:6])
        end
        header = join(["\"$(name)\"" for name in names], ",")
        gap_mm = 1e3 * NuriCrash.start_gap(problem)
        record(time, crush, velocity, impulse) =
            join([time, 1.0, 2.0, 0.5, -0.25, 0.125, 0.0, 0, 0, -impulse, 0, 0, 0, 0, 0, -(crush + gap_mm), 0, 0, -velocity,
                  crush / 10, 0, 0, 0, 0, 0, 0, 0, -0.5, 0, 0, 0, 0, 0, -crush, 0, 0, 0], ",")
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
            @test history.part_energy_J ≈ [0.0; 1.5;;]
            # 짧아진 길이 = 앞 절점의 DZ − 뒤 절점의 DZ
            @test history.part_shortening_m ≈ [-0.5e-3; 14.5e-3;;]
            write(path, replace(read(path, String), "nuri_wall" => "other"))
            @test_throws ErrorException read_opencourant_history(path, problem)
        end
    end

    @testset "일반 부품의 충돌 문제" begin
        for direction in ([0, 0, -1], [1, 0, 0], [0.3, -2.0, 0.7], [0, 0, 5])
            rotation = NuriCrash.wall_frame_rotation(direction)
            @test rotation * rotation' ≈ [1 0 0; 0 1 0; 0 0 1] atol = 1e-14
            @test rotation * direction ./ sqrt(sum(abs2, direction)) ≈ [0, 0, -1] atol = 1e-14
        end
        @test NuriCrash.wall_frame_rotation([0, 0, -1]) == [1 0 0; 0 1 0; 0 0 1]
        @test_throws ArgumentError NuriCrash.wall_frame_rotation([0, 0, 0])

        # 셸 관을 +x로 날린다. 단 질량이 없으면 E₀ = ρ V v² / 2이고, 벽에서 가장 먼 절점을 잰다.
        tube = box_tube_mesh(0.06, 0.06, 0.2, 0.01, 0.0015)
        impact = part_impact(tube, only(problem.parts).material; direction=[0, 1, 0], speed_m_s=20, element_size_m=0.01, end_time_s=0.01)
        @test minimum(only(impact.parts).mesh.nodes_m[3, :]) == 0
        @test impact.length_m ≈ 0.06
        @test initial_kinetic_energy(impact) ≈ 7800 * 4 * 0.06 * 0.2 * 0.0015 * 20^2 / 2 rtol = 1e-12
        @test only(impact.parts).mesh.nodes_m[3, NuriCrash.tracked_node(impact)] ≈ 0.06
        @test_throws ArgumentError part_impact(tube, only(problem.parts).material; direction=[0, 1, 0], speed_m_s=20,
                                               element_size_m=0.01, end_time_s=0.01, mass_kg=1.0)

        # 일반 부품의 처음 휨은 각관의 휨과 같은 모양이다: 모서리는 그대로, 이웃한 벽은 반대로 휜다.
        given = box_tube_mesh(0.06, 0.06, 0.2, 0.01, 0.0015; imperfection_m=3e-4, fold_length_m=0.034).nodes_m - tube.nodes_m
        general = NuriCrash.front_imperfection(tube, 3e-4, 0.034).nodes_m - tube.nodes_m
        @test maximum(abs, general - given) < 1e-4
        @test sum(general .* given) > 0.9 * sqrt(sum(abs2, general) * sum(abs2, given))
        # 벽에 나란한 판은 휘지 않는다.
        flat = shell_mesh([0.0 1 1 0; 0 0 1 1; 0 0 0 0], [1; 2; 3; 4;;], 0.01)
        @test NuriCrash.front_imperfection(flat, 1e-3, 0.1).nodes_m == flat.nodes_m
    end

    @testset "여러 부품" begin
        material = only(problem.parts).material
        # 1 mm 판 두 장을 가운데 면 1 mm 간격으로 겹친다. 두 판은 x 방향으로 절반만 겹친다.
        plate(x, z, h) = begin
            count = round(Int, 0.04 / h)
            nodes = [axis == 1 ? x + h * i : axis == 2 ? h * j : z for axis in 1:3, i in 0:count, j in 0:count]
            number(i, j) = 1 + i + (count + 1) * j
            quads = [(number(i, j), number(i + 1, j), number(i + 1, j + 1), number(i, j + 1)) for i in 0:count-1, j in 0:count-1]
            shell_mesh(reshape(nodes, 3, :), reduce(hcat, collect.(vec(quads))), 0.001)
        end
        lower = CrashPart("lower", plate(0.0, 0.0, 0.01), material, 10.0, 0.01)
        upper = CrashPart("upper", plate(0.02, 0.001, 0.005), material, 10.0, 0.005)
        assembly = assembly_impact([lower, upper]; direction=[0, 0, -1], end_time_s=0.01, bonded_pairs=[(1, 2)])
        # 요소가 작은 위 판의 절점을 아래 판에 붙인다: 겹친 0.02 × 0.04 m에 5 × 9개
        tie = only(assembly.ties)
        @test (tie.main, tie.secondary, length(tie.nodes)) == (1, 2, 45)
        @test minimum(tie.nodes) > node_count(lower.mesh)
        # 두 판의 모서리가 함께 벽에 닿으면, 닿은 줄의 절점 5개는 붙이지 않고 벽이 받친다. 벽이 없으면 모두 붙인다.
        edge_on(has_wall) = assembly_impact([lower, upper]; direction=[0, -1, 0], end_time_s=0.01, bonded_pairs=[(1, 2)],
                                            has_wall=has_wall)
        @test length(only(edge_on(true).ties).nodes) == 40
        @test length(only(edge_on(false).ties).nodes) == 45
        mass_kg = 7800 * 0.04^2 * 0.001
        @test impact_mass(assembly) ≈ 2 * mass_kg
        @test initial_kinetic_energy(assembly) ≈ mass_kg * (10^2 + 10^2) / 2
        # 속도가 다른 부품은 맞닿아 있어도 붙이지 않는다.
        slow = CrashPart("slow", upper.mesh, material, 5.0, 0.005)
        @test initial_kinetic_energy(assembly_impact([lower, slow]; direction=[0, 0, -1], end_time_s=0.01)) ≈
              mass_kg * (10^2 + 5^2) / 2
        @test_throws ArgumentError assembly_impact([lower, slow]; direction=[0, 0, -1], end_time_s=0.01, bonded_pairs=[(1, 2)])
        @test isempty(NuriCrash.bonded_pairs!(NuriCore.DecisionLog(), Dict{String, Any}(), [lower, slow]))
        separate = CrashPart("far", plate(0.0, 0.003, 0.01), material, 10.0, 0.01)
        @test_throws ArgumentError assembly_impact([lower, separate]; direction=[0, 0, -1], end_time_s=0.01, bonded_pairs=[(1, 2)])
        @test_throws ArgumentError assembly_impact([lower]; direction=[0, 0, -1], end_time_s=0.01, has_wall=false,
                                                   continue_until_stopped=true)

        # 맞닿은 쌍은 자동으로 붙이고, [[contact]]에 적은 쌍은 적은 대로 한다.
        log = NuriCore.DecisionLog()
        @test NuriCrash.bonded_pairs!(log, Dict{String, Any}(), [lower, upper, separate]) == [(1, 2)]
        @test length(log) == 1
        sliding = Dict{String, Any}("contact" => [Dict{String, Any}("parts" => ["lower", "upper"], "type" => "friction")])
        @test isempty(NuriCrash.bonded_pairs!(NuriCore.DecisionLog(), sliding, [lower, upper]))
        sliding["contact"][1]["parts"] = ["lower", "middle"]
        @test_throws ArgumentError NuriCrash.bonded_pairs!(NuriCore.DecisionLog(), sliding, [lower, upper])

        mktempdir() do folder
            model_path, _ = write_opencourant_input(folder, assembly)
            lines = readlines(model_path)
            @test count(startswith("/INTER/TYPE7/"), lines) == 4
            @test count(startswith("/INTER/TYPE2/"), lines) == 1
            @test count(startswith("/MAT/"), lines) == 2
            # 둘째 부품의 요소는 첫 부품 다음의 요소 번호와 절점 번호를 쓴다.
            first_quad = parse.(Int, split(lines[findfirst(==("/SHELL/2"), lines) + 1]))
            @test first_quad == [17; node_count(lower.mesh) .+ upper.mesh.quads[:, 1]]
            speeds = [parse(Float64, lines[findfirst(==("/INIVEL/TRA/$(k)"), lines) + 2][41:60]) for k in 1:2]
            @test speeds == [-10.0, -10.0]
            # 붙은 절점은 벽 절점에서 빠진다.
            position = findfirst(==("/GRNOD/NODE/5"), lines)
            last_line = findnext(startswith("/"), lines, position + 1) - 1
            wall_nodes = parse.(Int, reduce(vcat, split.(lines[position+2:last_line])))
            @test isempty(intersect(wall_nodes, tie.nodes))
            @test length(wall_nodes) == NuriCrash.total_node_count(assembly) - 45
        end

        # 점 용접: 두 점을 적으면 양쪽 가운데 면 (z = 0과 1 mm)으로 옮긴다.
        entry = Dict{String, Any}("parts" => ["lower", "upper"], "type" => "spot_weld", "diameter" => 0.006,
                                  "points" => [[0.025, 0.01, 0.0005]], "lines" => [[[0.03, 0.0, 0.0], [0.03, 0.03, 0.0]]],
                                  "pitch" => 0.011, "shear_strength" => 9000.0)
        weld_params = Dict{String, Any}("contact" => [entry])
        @test isempty(NuriCrash.bonded_pairs!(NuriCore.DecisionLog(), weld_params, [lower, upper]))
        requests = NuriCrash.spot_welds_from_params(weld_params, [lower, upper])
        joined = assembly_impact([lower, upper]; direction=[0, 0, -1], end_time_s=0.01, spot_welds=requests)
        welds = only(joined.welds)
        # 30 mm에 11 mm 간격이면 간격 3개, 용접점 4개다. 점 하나를 더해 5개다.
        @test weld_count(welds) == 5
        @test welds.first_points_m[:, 1] ≈ [0.025, 0.01, 0.0] atol = 1e-12
        @test welds.second_points_m[:, 1] ≈ [0.025, 0.01, 0.001] atol = 1e-12
        @test welds.first_points_m[2, 2:5] ≈ [0.0, 0.01, 0.02, 0.03] atol = 1e-12
        @test NuriCrash.can_fail(welds)
        stiffness = NuriCrash.weld_stiffness(0.006, 0.001, material)
        @test stiffness.axial ≈ 205e9 * pi * 0.003^2 / 0.001
        @test stiffness.shear / stiffness.axial ≈ 1 / 2.6
        @test stiffness.bending / stiffness.torsion ≈ 1.3
        mktempdir() do folder
            lines = readlines(first(write_opencourant_input(folder, joined)))
            # 접촉은 그대로 있고, 용접점의 두 끝을 각 부품의 면에 붙인다.
            @test count(startswith("/INTER/TYPE7/"), lines) == 4
            @test count(startswith("/INTER/TYPE2/"), lines) == 2
            node_total, element_total = NuriCrash.total_node_count(joined), NuriCrash.total_element_count(joined)
            first_weld = parse.(Int, split(lines[findfirst(==("/SPRING/3"), lines) + 1]))
            @test first_weld[1:3] == [element_total + 1, node_total + 1, node_total + 6]
            property = findfirst(==("/PROP/TYPE13/3"), lines)
            # 떼는 힘의 한계는 적지 않았으므로 없고 (0), 미끄러뜨리는 힘의 한계는 ± 9 kN이다.
            limits(direction) = parse.(Float64, split(lines[property + 6 + 4 * (direction - 1)])[6:7])
            @test limits(1) == [0, 0]
            @test limits(2) == limits(3) == [-9, 9]
        end
        # 용접점의 기록: OFF, FX, FY, FZ (kN)
        elements = collect(Iterators.flatten(NuriCrash.weld_elements(joined)))
        weld_names = ["nuri_welds  $(NuriCrash.weld_record(element))  var $(k)" for element in elements for k in 1:4]
        tension_N, shear_N, is_intact = NuriCrash.weld_records([repeat([1, -2.0, 3.0, 4.0], 5), zeros(20)], weld_names, joined)
        @test tension_N[1, :] == fill(-2000.0, 5)
        @test shear_N == [fill(5000.0, 1, 5); zeros(1, 5)]
        @test is_intact == [trues(1, 5); falses(1, 5)]

        # 잘못 적은 용접은 거절한다.
        reject(changes...) = @test_throws ArgumentError begin
            changed = merge(entry, Dict{String, Any}(changes...))
            requested = Dict{String, Any}("contact" => [filter(pair -> pair.second !== nothing, changed)])
            NuriCrash.bonded_pairs!(NuriCore.DecisionLog(), requested, [lower, upper])
            assembly_impact([lower, upper]; direction=[0, 0, -1], end_time_s=0.01,
                            spot_welds=NuriCrash.spot_welds_from_params(requested, [lower, upper]))
        end
        reject("type" => "friction")
        reject("pitch" => nothing)
        reject("points" => nothing, "lines" => nothing, "pitch" => nothing)
        reject("points" => [[0.025, 0.01]])
        reject("diameter" => -0.006)
        reject("shear_strength" => 0.0)
        reject("points" => [[0.025, 0.01, 0.02]])   # 판에서 20 mm 떨어진 점
        reject("points" => [[0.005, 0.01, 0.0]])    # 두 판이 겹치지 않는 자리
        @test_throws ArgumentError assembly_impact([lower, separate]; direction=[0, 0, -1], end_time_s=0.01,
                                                   spot_welds=[(1, 2, [0.02; 0.01; 0.0;;], 0.006, Inf, Inf)])

        # 사면체의 바깥 면: 요소 하나면 면 4개 × 작은 삼각형 4개이고, 넓이의 합은 0이 되는 닫힌 면이다.
        corners = 0.01 .* [0.0 1 0 0; 0 0 1 0; 0 0 0 1]
        middle(a, b) = (corners[:, a] + corners[:, b]) ./ 2
        nodes = hcat(corners, middle(1, 2), middle(2, 3), middle(3, 1), middle(1, 4), middle(2, 4), middle(3, 4))
        triangles = NuriCrash.surface_triangles(solid_tetra_mesh(nodes, reshape(collect(1:10), 10, 1)))
        @test length(triangles) == 16
        @test sum(triangle -> NuriCrash.shell_area_vector(nodes, collect(triangle)), triangles) ≈ zeros(3) atol = 1e-18
        @test sum(sum(NuriCrash.shell_area_vector(nodes, collect(t)) .* nodes[:, t[1]]) for t in triangles) / 3 ≈ 1e-6 / 6
        # 솔리드 두 개 사이에는 틈이 없는 접촉 (TYPE24)을 한 번만 쓰고, 자신과의 접촉은 TYPE7이다.
        tetrahedron(name) = CrashPart(name, solid_tetra_mesh(copy(nodes), reshape(collect(1:10), 10, 1)), material, 1.0, 0.01)
        pair = assembly_impact([tetrahedron("a"), tetrahedron("b")]; direction=[0, 0, -1], end_time_s=0.01)
        mktempdir() do folder
            model_path, settings_path = write_opencourant_input(folder, pair)
            lines = readlines(model_path)
            # 부딪히는 솔리드에만 시간 간격 하한 0.01 h / c와 그 하한을 쓸 수 있는 요소 식 (Ismstr = 2)이 있다.
            (; youngs_modulus_Pa, poisson_ratio, density_kg_m3) = material
            stiffness_Pa = youngs_modulus_Pa * (1 - poisson_ratio) / ((1 + poisson_ratio) * (1 - 2 * poisson_ratio))
            settings = readlines(settings_path)
            time_step = split(settings[findfirst(==("/DT/BRICK/CST"), settings) + 1])
            @test parse(Float64, time_step[2]) ≈ 1e3 * 0.01 * 0.01 / sqrt(stiffness_Pa / density_kg_m3) rtol = 1e-6
            @test split(lines[findfirst(==("/PROP/TYPE14/1"), lines) + 3])[2] == "2"
            @test filter(startswith("/INTER/"), lines) == ["/INTER/TYPE7/1", "/INTER/TYPE24/2", "/INTER/TYPE7/3"]
        end
        @test NuriCrash.smallest_time_step_ms(assembly) === nothing
        @test NuriCrash.faces_by_solid([(faces=1:3,), (faces=1:4,)], [2, 4, 7]) == [[2], [1, 4]]
    end

    @testset "솔리드 입력 파일" begin
        # 사면체 하나, 변 가운데 절점 순서 12, 23, 31, 14, 24, 34. 부피 = 1/6 · (10 mm)³
        corners = 0.01 .* [0.0 1 0 0; 0 0 1 0; 0 0 0 1]
        middle(a, b) = (corners[:, a] + corners[:, b]) ./ 2
        nodes = hcat(corners, middle(1, 2), middle(2, 3), middle(3, 1), middle(1, 4), middle(2, 4), middle(3, 4))
        solid = solid_tetra_mesh(nodes, reshape(collect(1:10), 10, 1))
        @test NuriCrash.material_volume(solid) ≈ 1e-6 / 6
        impact = part_impact(solid, only(problem.parts).material; direction=[0, 0, -1], speed_m_s=50, element_size_m=0.01, end_time_s=1e-4)
        mktempdir() do folder
            model_path, settings_path = write_opencourant_input(folder, impact)
            @test !("/DT/BRICK/CST" in readlines(settings_path))
            lines = readlines(model_path)
            position = findfirst(==("/TETRA10/1"), lines)
            @test parse.(Int, split(lines[position + 2])) == 1:10
            @test "/PROP/TYPE14/1" in lines
            @test "/SURF/PART/EXT/201" in lines
            # 단 질량이 없으면 강체 카드가 없다.
            @test !any(startswith("/RBODY"), lines)
        end
    end

    @testset "얇은 판 찾기" begin
        tube = boundary_faces(read_step(joinpath(EXAMPLE_STEP, "box_tube.step")))
        wall, _ = find_thin_wall(tube)
        # 바깥 벽 네 면 (폭 61.5 mm)을 고른다. 안쪽 네 면과 양 끝 면은 빠진다.
        @test wall.skin == [1, 2, 4, 6]
        @test wall.thickness_m[wall.skin] ≈ fill(0.0015, 4)
        channel = boundary_faces(read_step(joinpath(EXAMPLE_STEP, "rounded_channel.step")))
        wall, _ = find_thin_wall(channel)
        # 평면 셋과 굽은 모서리 둘
        @test length(wall.skin) == 5
        @test all(face -> isapprox(wall.thickness_m[face], 0.0015; rtol=0.02), wall.skin)
        tee, reason = find_thin_wall(boundary_faces(read_step(joinpath(@__DIR__, "data", "tee_plate.step"))))
        @test tee === nothing
        @test occursin("T자", reason)
        plate, _ = find_thin_wall(boundary_faces(read_step(joinpath(EXAMPLE_STEP, "stepped_plate.step"))))
        @test plate === nothing
    end

    @testset "Gmsh 격자 바꾸기" begin
        mktempdir() do folder
            path = joinpath(folder, "part.msh")
            # 절점 번호는 연속이 아니어도 된다. 형식 3은 사각형, 두 번째 꼬리표가 CAD 면 번호다.
            write(path, "\$MeshFormat\n2.2 0 8\n\$EndMeshFormat\n\$Nodes\n4\n2 0 0 0\n5 10 0 0\n7 10 10 0\n9 0 10 0\n\$EndNodes\n" *
                        "\$Elements\n1\n1 3 2 0 6 2 5 7 9\n\$EndElements\n")
            raw = read_gmsh_mesh(path)
            @test raw.nodes_m[:, 3] ≈ [0.01, 0.01, 0]
            @test raw.kinds == [3] && raw.entities == [6] && raw.corners == [[1, 2, 3, 4]]
            write(path, "empty")
            @test_throws ErrorException read_gmsh_mesh(path)
        end

        # Gmsh 대신 바깥 표면 (폭 61.5 mm)의 각관 격자를 넣는다. 가운데 면의 폭은 60 mm가 되어야 한다.
        catalog = boundary_faces(read_step(joinpath(EXAMPLE_STEP, "box_tube.step")))
        wall, _ = find_thin_wall(catalog)
        outer = box_tube_mesh(0.0615, 0.0615, 0.24, 0.01, 0.0015)
        elements = [outer.quads[:, element] for element in 1:element_count(outer)]
        side(corners) = argmax([sum(NuriCrash.shell_area_vector(outer.nodes_m, corners)[1:2] .* n) for n in ([1, 0], [0, 1], [-1, 0], [0, -1])])
        # 절반은 방향을 뒤집어 넣는다. 결과의 법선은 모두 바깥이어야 한다.
        mixed = [isodd(number) ? reverse(corners) : corners for (number, corners) in enumerate(elements)]
        raw = NuriCrash.GmshElements(outer.nodes_m, fill(3, length(elements)), side.(elements), mixed)
        shell = shell_mesh_from_gmsh(catalog, wall, raw)
        @test maximum(shell.nodes_m[1, :]) ≈ 0.03 rtol = 1e-9
        @test NuriCrash.material_volume(shell) ≈ 4 * 0.06 * 0.24 * 0.0015 rtol = 1e-9
        for element in 1:element_count(shell)
            corners = shell.quads[:, element]
            outward = NuriCrash.shell_area_vector(shell.nodes_m, corners)
            @test sum(outward .* sum(shell.nodes_m[:, corners]; dims=2) .* [1, 1, 0]) > 0
        end
        rear = NuriCrash.shell_face_nodes(catalog, shell, [3])
        @test shell.nodes_m[3, rear] ≈ fill(0.24, 24)
        # 빠진 면이 있으면 넓이 검사가 막는다.
        missing_side = side.(elements) .!= 1
        partial = NuriCrash.GmshElements(outer.nodes_m, raw.kinds[missing_side], raw.entities[missing_side], mixed[missing_side])
        @test_throws ErrorException shell_mesh_from_gmsh(catalog, wall, partial)

        withenv("NURI_GMSH_PATH" => joinpath(@__DIR__, "no_such_gmsh")) do
            @test_throws ArgumentError find_gmsh()
        end
        if Sys.which("gmsh") === nothing
            println("NuriCrash: Gmsh meshing tests not run, gmsh is not installed (docs/crash.md)")
        else
            shape = read_step(joinpath(EXAMPLE_STEP, "stepped_plate.step"))
            solid, rear_nodes = step_crash_mesh(joinpath(EXAMPLE_STEP, "stepped_plate.step"), boundary_faces(shape), nothing,
                                                0.01; mass_faces=[1])
            @test NuriCrash.material_volume(solid) ≈ enclosed_volume(shape) rtol = 0.01
            # 변 가운데 절점은 솔버의 순서대로 두 꼭짓점의 가운데에 있다.
            ends = ((1, 2), (2, 3), (3, 1), (1, 4), (2, 4), (3, 4))
            largest_error_m = maximum(maximum(abs, solid.nodes_m[:, solid.tetrahedra[4 + edge, element]] -
                                              sum(solid.nodes_m[:, solid.tetrahedra[collect(pair), element]]; dims=2) ./ 2)
                                      for element in 1:element_count(solid) for (edge, pair) in enumerate(ends))
            @test largest_error_m < 1e-9
            @test length(rear_nodes) > 3
            # 입체가 둘인 파일: 입체마다 따로 만든다. 두 막대의 길이는 같다.
            rods = joinpath(EXAMPLE_STEP, "two_copper_rods.step")
            for (number, rod) in enumerate(NuriGeometry.assembly_solids(read_step(rods)))
                mesh, _ = step_crash_mesh(rods, boundary_faces(rod), nothing, 0.0016; solid=number, solid_total=2)
                @test NuriCrash.material_volume(mesh) ≈ enclosed_volume(rod) rtol = 0.03
                @test minimum(mesh.nodes_m[3, :]) ≈ bounding_box(rod).lo[3] atol = 1e-8
            end
            tube, _ = step_crash_mesh(joinpath(EXAMPLE_STEP, "box_tube.step"), catalog, wall, 0.01)
            @test NuriCrash.material_volume(tube) ≈ 4 * 0.06 * 0.24 * 0.0015 rtol = 1e-6
        end
    end

    @testset "이어 푼 기록 잇기" begin
        whole = steady_history()
        part(rows) = CrashHistory([collect(selectdim(getfield(whole, name), 1, rows)) for name in fieldnames(CrashHistory)]...)
        joined = NuriCrash.join_histories([part(1:51), part(51:101)])
        @test joined.time_s == whole.time_s
        @test joined.mass_displacement_m == whole.mass_displacement_m
        @test joined.part_shortening_m == whole.part_shortening_m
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
        automatic = wall_impact_from_params(example_params(); log=log)
        @test [decision.name for decision in log] == ["mesh.element_size", "mesh.imperfection", "impact.end_time"]
        @test all(decision -> decision.mode == :auto, log)
        # 폭 60 mm가 정수 개로 나뉜다.
        @test 0.06 / only(automatic.parts).element_size_m ≈ round(0.06 / only(automatic.parts).element_size_m)
        @test initial_kinetic_energy(automatic) ≈ 4034 rtol = 1e-3
        wrong_key = example_params()
        wrong_key["impact"]["spede"] = 1.0
        @test_throws ArgumentError wall_impact_from_params(wrong_key)
        wrong_shape = example_params()
        wrong_shape["geometry"]["shape"] = "sphere"
        @test_throws ArgumentError wall_impact_from_params(wrong_shape)
        coarse = example_params()
        coarse["mesh"] = Dict{String, Any}("element_size" => 0.03)
        @test_throws ArgumentError wall_impact_from_params(coarse)
        turned = example_params()
        turned["impact"]["direction"] = [1, 0, 0]
        @test_throws ArgumentError wall_impact_from_params(turned)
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
