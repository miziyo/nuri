# 작업 503b 가변 용량 펌프·모터 (IL)의 매개변수, 3차원 표, 고정 용량 기계와의 일치, 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "il_variable_machines_fixtures.jl"))
using .ILVariableMachinesFixtures

const VARIABLE_MACHINE_FLUID = NuriNetwork.IsothermalLiquidFluid(;
    ILVariableMachinesFixtures.FIXED.IL_MACHINES_FLUID...)

# 기계 하나의 잔차와 야코비안. z = (p_A, p_B, ω_R, ω_C), u는 입력 (D, 손실 입력)이다.
function variable_machine_residual(component, z, u)
    component = NuriNetwork.with_domain_parameters(component,
        (VARIABLE_MACHINE_FLUID, VARIABLE_MACHINE_FLUID, nothing, nothing))
    view = NuriNetwork.LocalView([1, 2, 3, 4], 5:4, 1:0, 1:length(u), 1:0, 1:0)
    residual = zeros(4)
    jacobian = zeros(4, 4)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, Float64[], u, 0.0), nothing)
    return residual, jacobian
end

function variable_machine_jacobian_mismatches(component, z, u)
    residual, jacobian = variable_machine_residual(component, z, u)
    difference_jacobian = zeros(4, 4)
    for k in 1:4
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus, _ = variable_machine_residual(component, setindex!(copy(z), z[k] + h, k), u)
        residual_minus, _ = variable_machine_residual(component, setindex!(copy(z), z[k] - h, k), u)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

variable_machine_inputs(variant, D) = [D; collect(Float64, ILVariableMachinesFixtures.input_values(variant))]

@testset "503b. 가변 용량 펌프·모터 (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError VariableDisplacementPumpIL(; nominal_displacement_m3_rad=0)
        @test_throws ArgumentError VariableDisplacementPumpIL(; displacement_threshold_m3_rad=-1)
        @test_throws ArgumentError VariableDisplacementMotorIL(; loss_model=:tabulated_loss,
            displacement_table_m3_rad=[1e-6, -1e-6, 2e-6, 3e-6])
        @test_throws ArgumentError VariableDisplacementPumpIL(; loss_model=:tabulated_efficiency,
            volumetric_efficiency_table=ones(3, 6, 3))
        @test NuriNetwork.component_inputs(VariableDisplacementPumpIL()) == 1
        @test NuriNetwork.component_inputs(VariableDisplacementMotorIL(; loss_model=:input_loss)) == 3
    end

    @testset "2. D = D_nom이면 고정 용량 기계와 같다 (해석, 입력 방식)" begin
        D = 30e-6 / (2π)
        for (model, inputs) in ((:analytical, Float64[]), (:input_efficiency, [0.9, 0.85]), (:input_loss, [2e-5, 0.3]))
            for (variable, fixed) in ((VariableDisplacementPumpIL, FixedDisplacementPumpIL),
                    (VariableDisplacementMotorIL, FixedDisplacementMotorIL))
                for z in ([3e6, 5e6, 80.0, 0.0], [3e6, 1.5e6, -40.0, 5.0])
                    residual_variable, _ = variable_machine_residual(variable(; loss_model=model), z, [D; inputs])
                    fixed_component = NuriNetwork.with_domain_parameters(fixed(; loss_model=model),
                        (VARIABLE_MACHINE_FLUID, VARIABLE_MACHINE_FLUID, nothing, nothing))
                    view = NuriNetwork.LocalView([1, 2, 3, 4], 5:4, 1:0, 1:length(inputs), 1:0, 1:0)
                    residual_fixed = zeros(4)
                    NuriNetwork.evaluate!(residual_fixed, zeros(4, 4), fixed_component, view,
                        NuriNetwork.NetworkPoint(z, Float64[], inputs, 0.0), nothing)
                    @test residual_variable ≈ residual_fixed rtol = 1e-13
                end
            end
        end
    end

    @testset "3. 3차원 표: 용량 방향 선형 보간과 끝값 연장" begin
        variant = ILVariableMachinesFixtures.VARIABLE_MACHINE_VARIANTS[3]
        component = VariableDisplacementPumpIL(; variant...)
        table = component.mechanical_table
        # 격자점 (Δp 2e6, ω 50)에서 D = 0이면 −10, 10 cm³/rev 쪽의 평균이다.
        @test NuriNetwork.variable_table_lookup(component, table, 2e6, 50.0, 0.0) ≈ (table[2, 2, 2] + table[2, 2, 3]) / 2
        # 용량 표 밖은 끝 쪽 값이다.
        @test NuriNetwork.variable_table_lookup(component, table, 2e6, 50.0, 1.0) == table[2, 2, 4]
    end

    @testset "4. 야코비안" begin
        points = ([3e6, 5.1e6, 80.0, 0.0], [3e6, 1.5e6, -40.0, 5.0], [2e6, 6e6, 250.0, -60.0])
        for variant in ILVariableMachinesFixtures.VARIABLE_MACHINE_VARIANTS
            for constructor in (VariableDisplacementPumpIL, VariableDisplacementMotorIL)
                component = constructor(; variant...)
                for z in points, D in (3.5e-6, -1.2e-6)
                    @test isempty(variable_machine_jacobian_mismatches(component, z, variable_machine_inputs(variant, D)))
                end
            end
        end
    end

    @testset "5. 시험 모델과 기준해" begin
        for name in IL_VARIABLE_MACHINES_MODELS
            reference = il_variable_machines_reference(name)
            result = simulate(build_il_variable_machines_system(name),
                BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13); t_end=IL_VARIABLE_MACHINES_END_S,
                n_steps=IL_VARIABLE_MACHINES_STEPS)
            @test il_variable_machines_relative_error(result.outputs["net"], reference.outputs) < 1e-8
        end
    end
end
