# 작업 503d 가변 용량 펌프·모터 (TL)의 매개변수, D = D_nom에서 고정 용량과 같음, 야코비안, 시험 모델을 검증한다.
# tl_machines.jl의 tl_machine_residual, tl_machine_jacobian_mismatches를 쓴다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "tl_variable_machines_fixtures.jl"))
using .TLVariableMachinesFixtures

@testset "503d. 가변 용량 펌프·모터 (TL)" begin
    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError VariableDisplacementPumpTL(; nominal_viscosity_Pa_s=0)
        @test_throws ArgumentError VariableDisplacementMotorTL(; area_m2=0)
        @test_throws ArgumentError VariableDisplacementPumpTL(; displacement_threshold_m3_rad=0)
        @test NuriNetwork.component_inputs(VariableDisplacementPumpTL()) == 1
        @test NuriNetwork.component_inputs(VariableDisplacementMotorTL(; loss_model=:input_efficiency)) == 3
        @test NuriNetwork.port_domains(VariableDisplacementPumpTL()) ==
            NuriNetwork.port_domains(FixedDisplacementPumpTL())
    end

    @testset "2. D = D_nom이면 고정 용량 기계와 같다" begin
        D = 30e-6 / (2π)
        z = [1e6, 330.0, 3.2e6, 331.0, 80.0, 0.0, 0.4, 1e5, -1e5, 2.4e5, 330.5, 331.2]
        for model in (:analytical, :input_efficiency, :input_loss), is_pump in (true, false)
            fixed = is_pump ? FixedDisplacementPumpTL : FixedDisplacementMotorTL
            variable = is_pump ? VariableDisplacementPumpTL : VariableDisplacementMotorTL
            losses = model === :input_efficiency ? [0.9, 0.85] : (model === :input_loss ? [2e-5, 0.3] : Float64[])
            expected, _ = tl_machine_residual(fixed(; loss_model=model, displacement_m3_rad=D), z, losses)
            actual, _ = tl_machine_residual(variable(; loss_model=model, nominal_displacement_m3_rad=D), z, [D; losses])
            @test actual ≈ expected rtol = 1e-13
        end
    end

    @testset "3. 야코비안" begin
        # ω_C = 0이면 차분 폭이 1e-7이라 토크 (≈ 10 N·m)의 반올림 잡음이 작은 ∂τ/∂ω_C를 덮는다. ω_C = 5로 둔다.
        points = ([1e6, 330.0, 3.2e6, 331.0, 85.0, 5.0, 0.4, 1e5, -1e5, 2.4e5, 330.5, 331.2],
            [2e6, 320.0, 6e6, 321.0, 250.0, -60.0, 1.1, 3e5, -3e5, 2e5, 320.5, 321.5])
        for variant in TL_VARIABLE_MACHINE_VARIANTS
            constants = collect(Float64, TLVariableMachinesFixtures.FIXED.input_values(variant))
            for constructor in (VariableDisplacementPumpTL, VariableDisplacementMotorTL), D in (2.1e-6, 4.3e-6)
                component = constructor(; variant...)
                for z in points
                    @test isempty(tl_machine_jacobian_mismatches(component, z, [D; constants]))
                end
            end
        end
    end

    @testset "4. 시험 모델과 기준해" begin
        for name in TL_VARIABLE_MACHINES_MODELS
            reference = tl_variable_machines_reference(name)
            result = simulate(build_tl_variable_machines_system(name),
                BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=TL_VARIABLE_MACHINES_END_S,
                n_steps=TL_VARIABLE_MACHINES_STEPS)
            @test tl_variable_machines_relative_error(result.outputs["net"], reference.outputs, name) < 1e-8
        end
    end
end
