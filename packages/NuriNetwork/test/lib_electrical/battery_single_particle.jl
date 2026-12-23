# 작업 311o: Battery Single Particle의 시작 상태, 전하 보존, 반응 역함수, 입력 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "battery_single_particle_fixtures.jl"))

@testset "311o Electrical Battery Single Particle" begin
    @testset "1. 상태 수와 시작값" begin
        battery = BatterySingleParticle()
        @test NuriNetwork.component_states(battery) == 10 + 10 + 25 + 1
        @test NuriNetwork.component_states(BatterySingleParticle(; sei=true, plating=true)) == 49
        x = NuriNetwork.initial_states(battery)
        # 음극 z = 0.5, 양극 z = 0.5 (부반응 없음).
        @test x[1] ≈ 30555 * (0.0132 + 0.5 * (0.811 - 0.0132))
        @test x[11] ≈ 22806 * (0.035 + 0.5 * (0.74 - 0.035))
        @test x[end] == 298.15
        # SEI를 켜면 시작 막의 리튬만큼 양극이 덜 찬다.
        @test NuriNetwork.initial_states(BatterySingleParticle(; sei=true))[11] < x[11]
    end

    @testset "2. 입자 전하 보존 (가중치 k², 끝 N(N−1)/2)" begin
        battery = BatterySingleParticle()
        x = NuriNetwork.initial_states(battery)
        x[1:10] .= range(10000.0, 20000.0; length=10)
        dx = similar(x)
        NuriNetwork.battery_single_particle_rates!(dx, battery, x, 2.0, 0.0, 1)
        weights = [k < 10 ? k^2 : 45 for k in 1:10]
        # Σ w ċ = (N² − 1) j/(F Δr), j = J r/(3ε).
        j = 2.0 / (0.18 * 3.4e-5) * 5e-6 / (3 * 0.58)
        @test sum(weights .* dx[1:10]) ≈ 99 * j / (96485.33 * 5e-7) rtol = 1e-10
        # 전해질 리튬 총량 변화 = 음극·양극 반응 항의 합 (= 0).
        widths = vcat(fill(3.4e-5 / 10, 10), fill(2.5e-5 / 5, 5), fill(8e-5 / 10, 10))
        porosity = vcat(fill(0.3874, 10), fill(0.45, 5), fill(0.5725, 10))
        @test abs(sum(widths .* porosity .* dx[21:45])) < 1e-12 * maximum(abs, widths .* porosity .* dx[21:45]) * 25
    end

    @testset "3. 반응 역함수 (|ξ| > 5 접선 연장)" begin
        @test NuriNetwork.bsp_asinh(sinh(2.0)) ≈ 2.0
        @test NuriNetwork.bsp_asinh(sinh(5.0) + cosh(5.0)) ≈ 6.0
        @test NuriNetwork.bsp_asinh(-sinh(5.0) - 2 * cosh(5.0)) ≈ -7.0
    end

    @testset "4. 입력 검사" begin
        @test_throws ArgumentError BatterySingleParticle(; anode_shells=1)
        @test_throws ArgumentError BatterySingleParticle(; anode_volume_fraction=1.2)
        @test_throws ArgumentError BatterySingleParticle(; initial_soc=1.5)
        @test_throws ArgumentError BatterySingleParticle(; ocv_axis=:other)
        @test_throws ArgumentError BatterySingleParticle(; anode_ocv_points=[0, 1, 0.5], anode_ocv_V=[1, 2, 3])
    end

    @testset "5. 케이스 파일 등록" begin
        battery = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "b",
            "type" => "battery_single_particle", "nodes" => ["p", "n", "h"], "ocv_axis" => "absolute",
            "sei" => true))
        @test battery.p.absolute_axis
        @test battery.p.sei
    end

    @testset "6. 기준해 비교 (BDF)" begin
        for name in ElectricalBatterySingleParticleFixtures.SINGLE_PARTICLE_CASE_NAMES
            case = ElectricalBatterySingleParticleFixtures.SINGLE_PARTICLE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalBatterySingleParticleFixtures.single_particle_reference_outputs(name, times_s)
            system = ElectricalBatterySingleParticleFixtures.single_particle_case_system(name)
            result = simulate(system, BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            @test ElectricalBatterySingleParticleFixtures.single_particle_relative_error(result.outputs["net"],
                reference) <= 1e-6
        end
    end
end
