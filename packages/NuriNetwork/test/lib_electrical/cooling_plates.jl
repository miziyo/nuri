# 작업 320e: 냉각판의 겹침 무게, 관 연결표, 등록, 기준 망 비교를 검증한다.

using NuriODE: BDF
include(joinpath(REPO, "benchmarks", "lib_electrical", "cooling_plates_fixtures.jl"))

@testset "320e Cooling Plates" begin
    @testset "1. 판 격자와 겹침 무게" begin
        # 기본값: 셀 중심 (1, 1), 크기 1 × 1 → X_max = Y_max = 1.5, Δx 0.75, Δy 0.3.
        plate = BatteryCoolingPlate()
        @test plate.dx_m ≈ 0.75
        @test plate.dy_m ≈ 0.3
        expected = [0.0, 0.0, 1 / 9, 1 / 3, 1 / 3, 1.0, 1 / 3, 1.0, 1 / 3, 1.0]
        @test vec(plate.side1_weights) ≈ expected
        # 채널 줄: 평행 n_c 4 → 1~4, U자 n_c 2 → 2, 4 (MATLAB round).
        @test cooling_channel_rows(BatteryCoolingPlate(; kind=:parallel)) == [1, 2, 3, 4]
        @test cooling_channel_rows(BatteryCoolingPlate(; kind=:flat)) == [2, 4]
        @test NuriNetwork.cooling_plate_matlab_round(2.5) == 3
    end

    @testset "2. 관 연결표" begin
        edge = cooling_pipe_layout("c", BatteryCoolingPlate(; kind=:edge, direction=:yl), "IN", "OUT")
        @test [entry[4] for entry in edge] == [9, 10]
        @test edge[1][2:3] == ("IN", "c/n1")
        flat = cooling_pipe_layout("c", BatteryCoolingPlate(; kind=:flat), "IN", "OUT")
        connections = [(entry[2], entry[3], entry[4]) for entry in flat]
        @test connections == [("IN", "c/F1_1", 3), ("c/F1_1", "c/U1", 4), ("c/U1", "c/J2_1", 0),
            ("c/J2_1", "OUT", 7), ("c/dead2", "c/J2_1", 8)]
        parallel = cooling_pipe_layout("c", BatteryCoolingPlate(; kind=:parallel), "IN", "OUT")
        @test length(parallel) == 4 + 8 + 4
        @test parallel[end][2:3] == ("c/O1", "OUT")
        @test_throws ArgumentError BatteryCoolingPlate(; sheet_temperatures=:both)
    end

    @testset "3. 매개변수 검사와 등록" begin
        @test_throws ArgumentError BatteryCoolingPlate(; kind=:spiral)
        @test_throws ArgumentError BatteryCoolingPlate(; kind=:edge, direction=:x)
        @test_throws ArgumentError BatteryCoolingPlate(; kind=:flat, pass_count=2)
        @test_throws ArgumentError BatteryCoolingPlate(; kind=:parallel, channel_count=6)
        @test_throws ArgumentError BatteryCoolingPlate(; kind=:flat, barrier_width_m=2.0)
        params = Dict{String, Any}("name" => "plate", "type" => "battery_flat_channels",
            "nodes" => ["in", "out", "cell"], "NumPasses" => 1, "BarrierWidth" => 1e-3, "Direction" => "x")
        plate = NuriNetwork.network_component_from_params(params)
        @test plate.kind == :flat
        @test plate.barrier_width_m == 1e-3
        network = PhysicalNetwork()
        indices = add_component!(network, "plate", plate, "in", "out", "cell")
        @test length(indices) > 20
        @test_throws ArgumentError add_component!(PhysicalNetwork(), "plate", plate, "in", "out", "a", "b")
    end

    @testset "4. 기준 망 비교 (BDF, Q3)" begin
        case = ElectricalCoolingPlatesFixtures.COOLING_CASES["Q3"]
        method = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
        outputs = simulate(ElectricalCoolingPlatesFixtures.cooling_case_system("Q3"), method; t_end=case.stop_s,
            n_steps=case.steps).outputs["net"]
        reference = simulate(ElectricalCoolingPlatesFixtures.cooling_reference_system("Q3"), method;
            t_end=case.stop_s, n_steps=case.steps).outputs["net"]
        @test ElectricalCoolingPlatesFixtures.cooling_relative_error(outputs, reference) <= 1e-9
        # 셀은 데워지고 물은 출구에서 더 뜨겁다 (dT > 0), 압력은 흐름 방향으로 떨어진다 (dP < 0).
        @test outputs[end, end] > 300
        @test outputs[end - 2, end] > 0
        @test outputs[end - 1, end] < 0
    end
end
