# 작업 503 고정 용량 펌프·모터 (IL)의 매개변수, 공칭 효율, 효율 방식의 암시 식, 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "il_machines_fixtures.jl"))
using .ILMachinesFixtures

const MACHINE_FLUID = NuriNetwork.IsothermalLiquidFluid(; ILMachinesFixtures.IL_MACHINES_FLUID...)

# 기계 하나의 잔차와 야코비안. z = (p_A, p_B, ω_R, ω_C), u는 입력이다.
function machine_residual(component, z, u)
    component = NuriNetwork.with_domain_parameters(component, (MACHINE_FLUID, MACHINE_FLUID, nothing, nothing))
    view = NuriNetwork.LocalView([1, 2, 3, 4], 5:4, 1:0, 1:length(u), 1:0, 1:0)
    residual = zeros(4)
    jacobian = zeros(4, 4)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, Float64[], u, 0.0), nothing)
    return residual, jacobian
end

# 해석 야코비안과 중심 차분 야코비안을 비교해 어긋난 항목을 반환한다.
function machine_jacobian_mismatches(component, z, u)
    residual, jacobian = machine_residual(component, z, u)
    difference_jacobian = zeros(4, 4)
    for k in 1:4
        h = 1e-6 * max(1.0, abs(z[k]))
        residual_plus, _ = machine_residual(component, setindex!(copy(z), z[k] + h, k), u)
        residual_minus, _ = machine_residual(component, setindex!(copy(z), z[k] - h, k), u)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

machine_inputs(variant) = collect(Float64, ILMachinesFixtures.input_values(variant))

@testset "503. 고정 용량 펌프·모터 (IL)" begin
    @testset "1. 매개변수 검사" begin
        @test_throws ArgumentError FixedDisplacementPumpIL(; loss_model=:efficiency_map)
        @test_throws ArgumentError FixedDisplacementPumpIL(; displacement_m3_rad=0)
        @test_throws ArgumentError FixedDisplacementPumpIL(; volumetric_efficiency=1.2)
        @test_throws ArgumentError FixedDisplacementMotorIL(; mechanical_efficiency=0)
        @test_throws ArgumentError FixedDisplacementPumpIL(; no_load_torque_N_m=100)
        @test_throws ArgumentError FixedDisplacementPumpIL(; loss_model=:tabulated_efficiency, pressure_table_Pa=[0, 1e6, 2e6])
        @test_throws ArgumentError FixedDisplacementPumpIL(; loss_model=:tabulated_loss, speed_table_rad_s=[10, 5, 20, 30, 40, 50])
        @test_throws ArgumentError FixedDisplacementPumpIL(; loss_model=:tabulated_efficiency,
            volumetric_efficiency_table=ones(2, 6))
        @test_throws ArgumentError FixedDisplacementMotorIL(; volumetric_efficiency_limits=(0.5, 0.4))
        @test NuriNetwork.component_inputs(FixedDisplacementPumpIL()) == 0
        @test NuriNetwork.component_inputs(FixedDisplacementPumpIL(; loss_model=:input_efficiency)) == 2
        @test NuriNetwork.component_inputs(FixedDisplacementMotorIL(; loss_model=:input_loss)) == 2
        @test NuriNetwork.port_domains(FixedDisplacementMotorIL()) ==
            (IsothermalLiquid, IsothermalLiquid, MechanicalRotational, MechanicalRotational)
    end

    @testset "2. 해석 방식의 공칭 효율" begin
        # 공칭 각속도와 공칭 압력 차에서 펌프 η_v = ṁ/ṁ_i, η_m = τ_i/τ, 모터 η_v = ṁ_i/ṁ, η_m = τ/τ_i다.
        D = 30e-6 / (2π)
        ω = 1800 * 2π / 60
        p_low = 1e6
        p_high = p_low + 10e6
        density = (NuriNetwork.liquid_density(MACHINE_FLUID, p_low) + NuriNetwork.liquid_density(MACHINE_FLUID, p_high)) / 2
        residual, _ = machine_residual(FixedDisplacementPumpIL(), [p_low, p_high, ω, 0.0], Float64[])
        @test residual[1] / (density * D * ω) ≈ 0.92 rtol = 1e-12
        @test D * 10e6 / residual[3] ≈ 0.88 rtol = 1e-12
        residual, _ = machine_residual(FixedDisplacementMotorIL(), [p_high, p_low, ω, 0.0], Float64[])
        @test density * D * ω / residual[1] ≈ 0.92 rtol = 1e-12
        @test -residual[3] / (D * 10e6) ≈ 0.88 rtol = 1e-12
        # 질량과 토크는 두 포트 사이에서 보존된다.
        @test residual[1] == -residual[2]
        @test residual[3] == -residual[4]
    end

    @testset "3. 효율 방식의 암시 식" begin
        # 블록의 닫힌 꼴 해가 문서의 암시 식 (펌프 ṁ_leak = a e ṁ_i − b e ṁ, τ_fr = a f τ − b f τ_i)을 만족하는지 본다.
        component = NuriNetwork.with_domain_parameters(FixedDisplacementPumpIL(; loss_model=:input_efficiency),
            (MACHINE_FLUID, MACHINE_FLUID, nothing, nothing))
        D = component.displacement_m3_rad
        for (Δp, ω) in ((3e6, 80.0), (-2e6, 50.0), (500.0, -3.0), (-4e6, -120.0))
            flow, torque = NuriNetwork.displacement_machine_flows(component.losses, true, D, 870.0, Δp, ω, 0.9, 0.85)
            α = tanh(4Δp / 1e3) * tanh(4ω / (100 * 2π / 60))
            ideal_flow = 870.0 * D * ω
            ideal_torque = D * Δp
            leakage = ideal_flow - flow
            friction = torque - ideal_torque
            @test leakage ≈ 0.1 * ideal_flow * (1 + α) / 2 - 0.1 * flow * (1 - α) / 2 atol = 1e-14
            @test friction ≈ 0.15 * torque * (1 + α) / 2 - 0.15 * ideal_torque * (1 - α) / 2 atol = 1e-12
        end
        component = NuriNetwork.with_domain_parameters(FixedDisplacementMotorIL(; loss_model=:input_efficiency),
            (MACHINE_FLUID, MACHINE_FLUID, nothing, nothing))
        for (Δp, ω) in ((3e6, 80.0), (-2e6, 50.0), (-4e6, -120.0))
            flow, torque = NuriNetwork.displacement_machine_flows(component.losses, false, D, 870.0, Δp, ω, 0.9, 0.85)
            α = tanh(4Δp / 1e3) * tanh(4ω / (100 * 2π / 60))
            ideal_flow = 870.0 * D * ω
            ideal_torque = D * Δp
            leakage = flow - ideal_flow
            friction = ideal_torque - torque
            @test leakage ≈ 0.1 * flow * (1 + α) / 2 - 0.1 * ideal_flow * (1 - α) / 2 atol = 1e-14
            @test friction ≈ 0.15 * ideal_torque * (1 + α) / 2 - 0.15 * torque * (1 - α) / 2 atol = 1e-12
        end
    end

    @testset "4. 표 방식의 4사분면 확장" begin
        variant = ILMachinesFixtures.MACHINE_VARIANTS[3]
        component = NuriNetwork.with_domain_parameters(FixedDisplacementPumpIL(; variant...),
            (MACHINE_FLUID, MACHINE_FLUID, nothing, nothing))
        losses = component.losses
        # 누설은 Δp에 홀함수, ω에 짝함수다. 표 첫 압력보다 작으면 0을 지나는 직선이다.
        @test NuriNetwork.displacement_leakage_lookup(losses, -2e6, -50.0) == -9e-6
        @test NuriNetwork.displacement_leakage_lookup(losses, 2.5e5, 10.0) ≈ 1e-6 rtol = 1e-14
        @test NuriNetwork.displacement_leakage_lookup(losses, 0.0, 10.0) == 0
        # 표 밖은 끝값이다.
        @test NuriNetwork.displacement_leakage_lookup(losses, 9e6, 900.0) == 3e-5
        # 마찰 손실은 Δp에 짝함수, ω에 홀함수다. 표 첫 각속도보다 작으면 0을 지나는 직선이다.
        @test NuriNetwork.displacement_friction_lookup(losses, -1.25e6, -75.0) ≈
            -(0.12 + 0.15 + 0.32 + 0.35) / 4 rtol = 1e-14
        @test NuriNetwork.displacement_friction_lookup(losses, 5e5, 5.0) ≈ 0.05 rtol = 1e-14
        @test NuriNetwork.displacement_friction_lookup(losses, 5e5, 0.0) == 0
    end

    @testset "5. 야코비안" begin
        # 표 격자점 (꺾인 곳)과 문턱보다 좁은 차분 폭을 피한다.
        points = ([3e6, 5.1e6, 80.0, 0.0], [3e6, 1.5e6, -40.0, 5.0], [3e6, 3.003e6, 0.3, 0.0], [2e6, 6e6, 250.0, -60.0])
        for variant in ILMachinesFixtures.MACHINE_VARIANTS
            for constructor in (FixedDisplacementPumpIL, FixedDisplacementMotorIL)
                component = constructor(; variant...)
                for z in points
                    @test isempty(machine_jacobian_mismatches(component, z, machine_inputs(variant)))
                end
            end
        end
    end

    @testset "6. 시험 모델과 기준해" begin
        for name in IL_MACHINES_MODELS
            reference = il_machines_reference(name)
            result = simulate(build_il_machines_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=IL_MACHINES_END_S, n_steps=IL_MACHINES_STEPS)
            @test il_machines_relative_error(result.outputs["net"], reference.outputs) < 1e-7
        end
    end
end
