# 작업 312l: DC Cable의 껍질 모델, 이론 수렴, 짧은 케이블 기준해, 등록을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "dc_cable_fixtures.jl"))

@testset "312l Electrical DC Cable" begin
    fixtures = ElectricalDCCableFixtures
    @testset "1. 껍질 분할과 직류 저항" begin
        shells = NuriNetwork.ee_cable_layer_shells(0.0, 0.025, 1e-3, 2.0, true)
        @test shells[end][2] == 0.025
        @test shells[end][2] - shells[end][1] ≈ 1e-3
        @test shells[1][1] == 0.0
        # 직류 (s → 0)에서 심선 전류 고리의 저항 = 심선 R + 시스·외장·땅 병렬 귀로 (땅이 거의 0).
        cable = DCCable(; length_km=1, segments=1)
        series = cable.series
        n = series.shells - 1
        A = reshape(series.state_matrix, n, n)
        E = reshape(series.drop_matrix, n, 3)
        G = zeros(3, n)
        for j in 1:n
            if series.conductor[j] != 0
                G[series.conductor[j], j] = 1.0
            end
        end
        # 직류 어드미턴스 −G A⁻¹ E. 심선 전압만 주고 다른 끝 전류 합의 크기.
        direct = -G * (A \ E)
        core_Ohm = 2.1e-8 / (pi * 0.025^2) * 1e3
        @test 1 / direct[1, 1] > core_Ohm
    end

    @testset "2. 껍질 모델이 관 공식 이론에 수렴" begin
        for s in (1000.0, 1e4)
            theory = fixtures.theory_impedance(s)
            fine = fixtures.reference_segment(1.0; shell_thickness_m=1e-4, shell_growth=1.2, earth_shells=30)
            A, E, G = fine
            admittance = G * ((s * I - A) \ E)
            impedance = inv(admittance)
            # 심선–시스 고리 (Z_cc − 2Z_cs + Z_ss)는 땅과 무관하다: 관 공식과 1e-3 안.
            loop = impedance[1, 1] - 2 * impedance[1, 2] + impedance[2, 2]
            theory_loop = theory[1, 1] - 2 * theory[1, 2] + theory[2, 2]
            @test abs(loop - theory_loop) / abs(theory_loop) <= 1e-3
            # 전체 행렬은 땅 근사 (반지름 3 km 동심 대지, 지표면 항 상수 μ₀/4π) 때문에 5e-3 안.
            @test maximum(abs, impedance .- theory) / maximum(abs, theory) <= 5e-3
        end
    end

    @testset "3. 짧은 케이블 기준해 (5 km, 10구간)" begin
        times_s = collect(range(0.0, 10e-3; length=5001))
        # C2 회로에서 길이만 5 km로 바꾼 사례.
        merge!(fixtures.CABLE_CASES, Dict("T1" => (length_km=5.0, record="")))
        reference = fixtures.cable_reference_outputs("T1", times_s; segments=10)
        result = simulate(fixtures.cable_case_system("T1"; segments=10),
            BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-10); t_end=10e-3, n_steps=5000)
        keep = setdiff(eachindex(times_s), 51)
        @test fixtures.cable_relative_error(result.outputs["net"][:, keep], reference[:, keep]) <= 1e-6
    end

    @testset "4. 등록과 검사" begin
        params = Dict{String, Any}("name" => "k", "type" => "dc_cable", "nodes" => ["c1", "s1", "a1", "c2", "s2", "a2"],
            "length_km" => 10, "segments" => 4)
        cable = NuriNetwork.network_component_from_params(params)
        @test cable.segments == 4
        @test_throws ArgumentError DCCable(; shell_growth=0.5)
        @test_throws ArgumentError DCCable(; earth_radius_m=0.01)
    end
end
