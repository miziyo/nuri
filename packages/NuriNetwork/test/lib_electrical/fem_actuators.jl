# 작업 313d: FEM-Parameterized Linear·Rotary Actuator를 PC Simscape 기록 (docs/problems/313c-pc-probe.md 2절)에
# 비교한다. 전체 8사례는 benchmarks/lib_electrical/bench_fem_actuator.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fem_actuator_fixtures.jl"))

@testset "313d FEM Actuator" begin
    @testset "1. 매개변수" begin
        linear = FEMLinearActuator()
        @test NuriNetwork.port_domains(linear)[3] == MechanicalTranslational
        @test NuriNetwork.component_guards(linear) == 2
        @test linear.magnetizing_conductance_S == 0
        @test linear.position_max == 2e-4
        rotary = FEMRotaryActuator()
        @test NuriNetwork.port_domains(rotary)[4] == MechanicalRotational
        @test NuriNetwork.component_guards(rotary) == 0
        @test rotary.force.period ≈ pi
        @test_throws ArgumentError FEMLinearActuator(; parameterization=:other)
        @test_throws ArgumentError FEMLinearActuator(; force_model=:other)
        @test_throws ArgumentError FEMLinearActuator(; interpolation=:cubic)
        @test_throws ArgumentError FEMLinearActuator(; extrapolation=:clip)
        @test_throws ArgumentError FEMLinearActuator(; positions_m=[0, 1, 0.5, 2] .* 1e-3)
        @test_throws ArgumentError FEMLinearActuator(; forces_N=zeros(2, 4))
        @test_throws ArgumentError FEMLinearActuator(; mass_kg=0)
        @test_throws ArgumentError FEMLinearActuator(; stroke_m=[1e-3, 0])
        @test_throws ArgumentError FEMLinearActuator(; magnetizing_resistance_Ohm=0)
        # 주기 표는 첫 열과 마지막 열이 같아야 한다.
        @test_throws ArgumentError FEMRotaryActuator(; torques_N_m=[0 0 0 0; 5 -9 4 6; 20 -35 15 20] .* 1e-3)
        @test FEMRotaryActuator(; periodic=false, torques_N_m=[0 0 0 0; 5 -9 4 6; 20 -35 15 20] .* 1e-3) isa
            EEFEMActuator
    end

    @testset "2. 표 읽기" begin
        linear = FEMLinearActuator()
        # 0.3 A, x = 0: 선형 보간 0.75·(−3) N. 음의 전류는 짝 (힘), 홀 (∂Φ/∂x)로 읽는다.
        @test NuriNetwork.fem_actuator_force(linear, 0.3, 0.0) ≈ -2.25
        @test NuriNetwork.fem_actuator_force(linear, -0.3, 0.0) ≈ -2.25
        slopes_positive = NuriNetwork.fem_actuator_flux_slopes(linear, 0.3, 0.25e-3)
        slopes_negative = NuriNetwork.fem_actuator_flux_slopes(linear, -0.3, 0.25e-3)
        @test slopes_negative[1] ≈ slopes_positive[1]
        @test slopes_negative[2] ≈ -slopes_positive[2]
        # 표 밖은 끝 구간 직선으로 늘린다: x = −0.3 mm에서 −2.25 − 0.6·0.75 N.
        @test NuriNetwork.fem_actuator_force(linear, 0.3, -0.3e-3) ≈ -2.7
        nearest = FEMLinearActuator(; extrapolation=:nearest)
        @test NuriNetwork.fem_actuator_force(nearest, 0.3, -0.3e-3) ≈ -2.25
        # 공동 에너지 힘: F(0.4) = 0.4·(0 − 20)/2 = −4 N (x = 0).
        calculated = FEMLinearActuator(; force_model=:calculated)
        @test NuriNetwork.fem_actuator_force(calculated, 0.4, 0.0) ≈ -4
        @test NuriNetwork.fem_actuator_force(calculated, 1.0, 0.0) ≈ -4 + 0.6 * (-30)
        # 자속 표의 ∂Φ/∂x: 안쪽 점은 양쪽 기울기의 평균, 끝은 한쪽 기울기.
        slopes = NuriNetwork.fem_actuator_position_slopes([0.0, 1.0, 3.0], [0.0 1.0 5.0], false)
        @test slopes ≈ [1.0 1.5 2.0]
        # 주기 축: θ와 θ + P는 같은 값이다.
        rotary = FEMRotaryActuator(; interpolation=:smooth)
        @test NuriNetwork.fem_actuator_force(rotary, 0.3, deg2rad(-60)) ≈
            NuriNetwork.fem_actuator_force(rotary, 0.3, deg2rad(120))
        # smooth는 절점에서 표 값을 지난다.
        smooth = FEMLinearActuator(; interpolation=:smooth)
        @test NuriNetwork.fem_actuator_force(smooth, 0.4, 1e-3) ≈ -1.5
        @test NuriNetwork.fem_actuator_force(smooth, 0.0, 0.7e-3) ≈ 0 atol = 1e-14
    end

    @testset "3. 자속 표 미분 (이중수 vs 차분)" begin
        for device in (FEMLinearActuator(; parameterization=:flux, interpolation=:smooth),
                FEMLinearActuator(; parameterization=:flux))
            current = 0.31
            position = 0.73e-3
            current_slope, position_slope = NuriNetwork.fem_actuator_flux_slopes(device, current, position)
            flux(i, x) = NuriNetwork.fem_actuator_surface_value(device.inductance, i, x)
            step_current = 1e-7
            step_position = 1e-10
            @test current_slope ≈ (flux(current + step_current, position) - flux(current - step_current, position)) /
                (2step_current) rtol = 1e-6
            @test position_slope ≈ (flux(current, position + step_position) -
                flux(current, position - step_position)) / (2step_position) rtol = 1e-6
        end
    end

    @testset "4. 야코비안 (차분 비교)" begin
        view = NuriNetwork.LocalView([1, 2, 3, 4], 5:5, 1:3, 1:0, 1:0, 1:2)
        device = FEMLinearActuator(; magnetizing_resistance_Ohm=200)
        x = [0.4, 1e-4, 0.01]
        function residual_at(unknowns)
            local_residual = zeros(5)
            local_jacobian = zeros(5, 5)
            NuriNetwork.evaluate!(local_residual, local_jacobian, device, view,
                NuriNetwork.NetworkPoint(unknowns, x, Float64[], 0.0), 0)
            return local_residual, local_jacobian
        end
        unknowns = [9.0, -1.5, 0.02, 0.005, 0.3]
        residual, jacobian = residual_at(unknowns)
        for column in 1:5
            step = 1e-6
            shifted = copy(unknowns)
            shifted[column] += step
            @test (residual_at(shifted)[1] .- residual) ./ step ≈ jacobian[:, column] rtol = 1e-6 atol = 1e-9
        end
    end

    @testset "5. Simscape 기록: $name" for name in ("fa_l_position", "fa_l_smooth", "fa_l_flux", "fa_r_cyclic")
        solver = BDF(; relative_tolerance=1e-12, absolute_tolerance=1e-14)
        errors = ElectricalFEMActuatorFixtures.fem_actuator_errors(name, solver)[1]
        for column in keys(errors)
            if column == "v_V" || startswith(column, "magnetic")
                limit = 1e-7
            elseif startswith(column, "position")
                limit = 5e-8
            else
                limit = 1e-9
            end
            @test errors[column] <= limit
        end
    end
end

@testset "313d FEM Actuator case file keys" begin
    linear = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "a", "type" => "fem_linear_actuator",
        "nodes" => ["p", "n", "r", "c"], "parameterization" => "flux", "force_model" => "calculated",
        "fluxes_Wb" => Any[Any[0, 0, 0, 0], Any[0.038, 0.031, 0.026, 0.022], Any[0.08, 0.067, 0.056, 0.046]],
        "mass_kg" => 0.1), "fem_linear_actuator")
    @test linear isa EEFEMActuator
    @test linear.flux_model
    @test linear.mass == 0.1
    rotary = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "a", "type" => "fem_rotary_actuator",
        "nodes" => ["p", "n", "r", "c"], "interpolation" => "smooth", "periodic" => false, "resistance_Ohm" => 5),
        "fem_rotary_actuator")
    @test rotary.rotary
    @test rotary.resistance_Ohm == 5
    @test rotary.force.smooth
    @test rotary.force.period == 0
end
