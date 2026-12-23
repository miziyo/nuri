# 작업 310n: Constant Current Load (Three-Phase)의 식, 야코비안, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "constant_current_load_fixtures.jl"))

@testset "310n Electrical Constant Current Load (Three-Phase)" begin
    @testset "1. 등가 컨덕턴스와 검사" begin
        load = ConstantCurrentLoadThreePhase(; current_rms_A=5, minimum_line_voltage_V=50)
        # G = √3 I / max(V, V_min): 평형 400 V면 상 실효 전류 = 400/√3 G = I.
        @test constant_current_load_conductance(load, 400.0) * 400 / sqrt(3) ≈ 5
        @test constant_current_load_conductance(load, 20.0) ≈ sqrt(3) * 5 / 50
        @test !(load.has_fault)
        @test component_guards(load) == 0
        faulted = ConstantCurrentLoadThreePhase(; fault_time_s=0.1)
        @test component_guards(faulted) == 1
        @test_throws ArgumentError ConstantCurrentLoadThreePhase(; current_rms_A=0)
        @test_throws ArgumentError ConstantCurrentLoadThreePhase(; minimum_line_voltage_V=-1)
    end

    @testset "2. 야코비안 (차분 비교)" begin
        load = ConstantCurrentLoadThreePhase(; current_rms_A=5, minimum_line_voltage_V=50)
        view = NuriNetwork.LocalView([1, 2, 3], 1:0, 1:0, 1:0, 1:0, 1:0)
        node_count = 3
        function residual_at(z)
            local_residual = zeros(node_count)
            local_jacobian = zeros(node_count, node_count)
            NuriNetwork.evaluate!(local_residual, local_jacobian, load, view, NuriNetwork.NetworkPoint(z, Float64[], Float64[], 0.0), 0)
            return local_residual, local_jacobian
        end
        z = [120.0, -70.0, 15.0]
        residual, jacobian = residual_at(z)
        for j in 1:node_count
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            @test (residual_at(shifted)[1] .- residual) ./ step ≈ jacobian[:, j] rtol = 1e-5 atol = 1e-9
        end
        # 기본은 중성점 접지라 세 상 전류의 합이 G Σv로 땅으로 간다.
        @test abs(sum(residual)) > 1
        floating = ConstantCurrentLoadThreePhase(; current_rms_A=5, minimum_line_voltage_V=50, neutral=:floating)
        floating_residual = zeros(node_count)
        NuriNetwork.evaluate!(floating_residual, zeros(node_count, node_count), floating, view,
            NuriNetwork.NetworkPoint(z, Float64[], Float64[], 0.0), 0)
        @test sum(floating_residual) ≈ 0 atol = 1e-12
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "l", "type" => "constant_current_load_three_phase",
            "nodes" => ["a", "b", "c"], "I_rms" => 3, "V_min" => 20, "t_fault" => 0.5)
        component = NuriNetwork.network_component_from_params(params)
        @test component.current_rms_A == 3
        @test component.fault_time_s == 0.5
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalConstantCurrentLoadFixtures.CURRENT_LOAD_CASE_NAMES
            case = ElectricalConstantCurrentLoadFixtures.CURRENT_LOAD_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalConstantCurrentLoadFixtures.current_load_reference_outputs(name, times_s)
            system = ElectricalConstantCurrentLoadFixtures.current_load_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalConstantCurrentLoadFixtures.current_load_relative_error(outputs, reference) <= 1e-10
        end
    end
end
