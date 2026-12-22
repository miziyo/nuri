# 작업 503c 고정 용량 펌프·모터 (TL)의 매개변수, 점성 배율, 에너지 균형, 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "tl_machines_fixtures.jl"))
using .TLMachinesFixtures

# 기계 하나의 잔차와 야코비안. z = (p_A, T_A, p_B, T_B, ω_R, ω_C, ṁ, Φ_A, Φ_B, u_I, T_cA, T_cB), u는 입력이다.
function tl_machine_residual(component, z, u)
    fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
    component = NuriNetwork.with_domain_parameters(component, (fluid, fluid, fluid, fluid, nothing, nothing))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:6), 7:N, 1:0, 1:length(u), 1:0, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, Float64[], u, 0.0), nothing)
    return residual, jacobian
end

function tl_machine_jacobian_mismatches(component, z, u)
    N = length(z)
    _, jacobian = tl_machine_residual(component, z, u)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = tl_machine_residual(component, setindex!(copy(z), z[k] + h, k), u)
        residual_minus, _ = tl_machine_residual(component, setindex!(copy(z), z[k] - h, k), u)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    # 포트 대류 행의 작은 기울기는 차분 반올림 잡음보다 작아 행 크기의 1e-7을 잡음 바닥으로 더한다.
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

tl_machine_inputs(variant) = collect(Float64, TLMachinesFixtures.input_values(variant))

@testset "503c. 고정 용량 펌프·모터 (TL)" begin
    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError FixedDisplacementPumpTL(; nominal_viscosity_Pa_s=0)
        @test_throws ArgumentError FixedDisplacementMotorTL(; area_m2=-1)
        @test_throws ArgumentError FixedDisplacementPumpTL(; volumetric_efficiency=1.2)
        @test NuriNetwork.component_inputs(FixedDisplacementPumpTL()) == 0
        @test NuriNetwork.component_inputs(FixedDisplacementMotorTL(; loss_model=:input_loss)) == 2
        @test NuriNetwork.component_internals(FixedDisplacementPumpTL()) == 6
        @test NuriNetwork.port_domains(FixedDisplacementMotorTL()) == (ThermalLiquid, ThermalLiquidEnergy, ThermalLiquid,
            ThermalLiquidEnergy, MechanicalRotational, MechanicalRotational)
    end

    @testset "2. 해석 누설의 점성 배율과 에너지 균형" begin
        # 공칭 점성에서 펌프 η_v = ṁ/ṁ_i = 0.92가 되도록 μ_nom을 μ̄로 둔다.
        fluid = NuriNetwork.DEFAULT_THERMAL_LIQUID
        D = 30e-6 / (2π)
        ω = 1800 * 2π / 60
        p_low = 1e6
        p_high = 11e6
        T = 320.0
        density = (NuriNetwork.tl_density(fluid, T, p_low).value + NuriNetwork.tl_density(fluid, T, p_high).value) / 2
        # μ̄ = ρ̄ ν̄.
        viscosity = density * (NuriNetwork.tl_kinematic_viscosity(fluid, T, p_low).value +
            NuriNetwork.tl_kinematic_viscosity(fluid, T, p_high).value) / 2
        z = [p_low, T, p_high, T, ω, 0.0, 0.0, 0.0, 0.0, 2e5, T, T]
        residual, _ = tl_machine_residual(FixedDisplacementPumpTL(; nominal_viscosity_Pa_s=viscosity), z, Float64[])
        # 식 1 잔차는 ṁ − ṁ_기계이고 ṁ = 0이다.
        @test -residual[7] / (density * D * ω) ≈ 0.92 rtol = 1e-12
        # 점성 μ̄를 반으로 보면 누설이 두 배다.
        residual_half, _ = tl_machine_residual(FixedDisplacementPumpTL(; nominal_viscosity_Pa_s=2viscosity), z, Float64[])
        @test -residual_half[7] / (density * D * ω) ≈ 0.84 rtol = 1e-12
        # 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄.
        flow = 0.5
        z_flow = [p_low, T, p_high, T, ω, 0.0, flow, 3e4, -2e4, 2e5, T, T]
        residual, _ = tl_machine_residual(FixedDisplacementPumpTL(), z_flow, Float64[])
        @test residual[8] ≈ 3e4 - 2e4 + (p_high - p_low) * flow / density rtol = 1e-12
        residual, _ = tl_machine_residual(FixedDisplacementMotorTL(), z_flow, Float64[])
        @test residual[8] ≈ 3e4 - 2e4 + (p_high - p_low) * flow / density rtol = 1e-12
        # 토크는 R과 C 사이에서 보존된다.
        @test residual[5] == -residual[6]
    end

    @testset "3. 야코비안" begin
        points = ([1e6, 330.0, 3.2e6, 331.0, 80.0, 0.0, 0.4, 1e5, -1e5, 2.4e5, 330.5, 331.2],
            [3e6, 330.0, 1.2e6, 310.0, -40.0, 5.0, -0.2, -5e4, 5e4, 2.2e5, 329.5, 311.0],
            [2e6, 320.0, 6e6, 321.0, 250.0, -60.0, 1.1, 3e5, -3e5, 2e5, 320.5, 321.5])
        for variant in TL_MACHINE_VARIANTS
            for constructor in (FixedDisplacementPumpTL, FixedDisplacementMotorTL)
                component = constructor(; variant...)
                for z in points
                    @test isempty(tl_machine_jacobian_mismatches(component, z, tl_machine_inputs(variant)))
                end
            end
        end
    end

    @testset "4. 국부 저항 (TL)의 Δp 부호 뒤집힘 제한" begin
        component = LocalResistanceTL()
        view = NuriNetwork.LocalView([1, 2, 3, 4], 5:10, 1:0, 1:0, 1:0, 1:0)
        values = [1.06e6, 330.0, 1e6, 300.0, 0.02, 0.0, 0.0, 2e5, 330.0, 330.0]
        p = NuriNetwork.NetworkPoint(values, Float64[], Float64[], 0.0)
        step = zeros(10)
        # 새 Δp = 6e4 − 1.1e5 < 0이면 걸음을 줄여 새 Δp = 6e4/4로 둔다.
        step[1] = 1.1e5
        NuriNetwork.limit_pressure_sign_flip_step!(step, view, p)
        @test (values[1] - step[1]) - (values[3] - step[3]) ≈ 1.5e4 rtol = 1e-12
        # 부호가 같으면 그대로 둔다.
        step = zeros(10)
        step[1] = 3e4
        NuriNetwork.limit_pressure_sign_flip_step!(step, view, p)
        @test step[1] == 3e4
    end

    @testset "5. 시험 모델과 기준해" begin
        for name in TL_MACHINES_MODELS
            reference = tl_machines_reference(name)
            result = simulate(build_tl_machines_system(name), BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13);
                t_end=TL_MACHINES_END_S, n_steps=TL_MACHINES_STEPS)
            @test tl_machines_relative_error(result.outputs["net"], reference.outputs, name) < 1e-8
        end
    end
end
