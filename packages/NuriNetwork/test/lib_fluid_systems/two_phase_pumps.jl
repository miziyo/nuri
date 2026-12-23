# 작업 510 2상 유체 펌프 (고정·가변 용량, 원심)의 매개변수, 문서 식, 에너지 균형, 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "two_phase_pumps_fixtures.jl"))
using .TwoPhasePumpsFixtures

# 펌프 하나의 잔차와 야코비안. z = (p_A, u_A, p_B, u_B, ω_R, ω_C, ṁ, Φ_A, Φ_B, ht_I), inputs는 입력이다.
function two_phase_pump_residual(component, z, inputs)
    fluid = NuriNetwork.DEFAULT_TWO_PHASE_FLUID
    component = NuriNetwork.with_domain_parameters(component, (fluid, fluid, fluid, fluid, nothing, nothing))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:6), 7:N, 1:0, 1:length(inputs), 1:0, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, Float64[], inputs, 0.0),
        nothing)
    return residual, jacobian
end

function two_phase_pump_jacobian_mismatches(component, z, inputs)
    N = length(z)
    _, jacobian = two_phase_pump_residual(component, z, inputs)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = two_phase_pump_residual(component, setindex!(copy(z), z[k] + h, k), inputs)
        residual_minus, _ = two_phase_pump_residual(component, setindex!(copy(z), z[k] - h, k), inputs)
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-7 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# 문서 식을 이 파일에서 다시 세운다. 포트 비체적 v와 점성 계수 μ는 물 표에서 (ũ는 0 이하로 자른다).
# μ는 표 격자점의 ν/v를 보간한다 (PC Simscape simlog 누설 유량에서 확인).
function documented_port_properties(p, u)
    fluid = NuriNetwork.DEFAULT_TWO_PHASE_FLUID
    unorm, _, _ = NuriNetwork.two_phase_normalized_energy(fluid, u, p)
    unorm = min(unorm, 0.0)
    volume = NuriNetwork.two_phase_specific_volume(fluid, unorm, p)
    viscosity_table = fluid.kinematic_viscosity_m2_s ./ fluid.specific_volume_m3_kg
    viscosity = NuriNetwork.two_phase_bilinear_nearest(fluid.unorm, fluid.pressures_Pa, viscosity_table, unorm, p)
    return volume, viscosity
end

# 기본 해석 손실 펌프의 (ṁ, τ). D는 용량, D_nom은 공칭 용량 (고정 용량은 D와 같다) [m³/rad].
function documented_pump_flows(p_a, u_a, p_b, u_b, ω, D, D_nom; no_load_torque=0.0)
    ω_nom = 1800 * 2π / 60
    Δp_nom = 10e6
    μ_nom = 0.9e-3
    volume_a, viscosity_a = documented_port_properties(p_a, u_a)
    volume_b, viscosity_b = documented_port_properties(p_b, u_b)
    ρ = 2 / (volume_a + volume_b)
    μ = (viscosity_a + viscosity_b) / 2
    Δp = p_b - p_a
    K_HP = D_nom * ω_nom * μ_nom * (1 - 0.92) / Δp_nom
    flow = ρ * D * ω - K_HP * ρ * Δp / μ
    K_TP = ((1 - 0.88) / 0.88 * D_nom * Δp_nom - no_load_torque) / Δp_nom
    friction = (no_load_torque + K_TP * abs(Δp * D / D_nom)) * tanh(4ω / (5e-5 * ω_nom))
    return flow, D * Δp + friction
end

const TWO_PHASE_PUMP_D_NOM = 30e-6 / (2π)

@testset "510. 고정·가변 용량 펌프 (2P)" begin
    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError FixedDisplacementPump2P(; nominal_viscosity_Pa_s=0)
        @test_throws ArgumentError VariableDisplacementPump2P(; area_m2=-1)
        @test_throws ArgumentError FixedDisplacementPump2P(; volumetric_efficiency=1.2)
        @test NuriNetwork.component_inputs(FixedDisplacementPump2P()) == 0
        @test NuriNetwork.component_inputs(VariableDisplacementPump2P()) == 1
        @test NuriNetwork.component_inputs(FixedDisplacementPump2P(; loss_model=:input_loss)) == 2
        @test NuriNetwork.component_internals(VariableDisplacementPump2P()) == 4
        @test NuriNetwork.port_domains(FixedDisplacementPump2P()) == (TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy,
            MechanicalRotational, MechanicalRotational)
    end

    @testset "2. 문서 식과 에너지 균형" begin
        p_a = 1e6
        u_a = 1.1e5
        p_b = 4e6
        u_b = 1.2e5
        ω = 150.0
        z = [p_a, u_a, p_b, u_b, ω, 0.0, 0.0, 0.0, 0.0, 1.2e5]
        flow, torque = documented_pump_flows(p_a, u_a, p_b, u_b, ω, TWO_PHASE_PUMP_D_NOM, TWO_PHASE_PUMP_D_NOM;
            no_load_torque=0.2)
        residual, _ = two_phase_pump_residual(FixedDisplacementPump2P(; no_load_torque_N_m=0.2), z, Float64[])
        # 식 1 잔차는 ṁ − ṁ_기계이고 ṁ = 0이다. 토크는 R로 +τ, C로 −τ다.
        @test -residual[7] ≈ flow rtol = 1e-12
        @test residual[5] ≈ torque rtol = 1e-12
        @test residual[6] == -residual[5]
        D = 3e-6
        flow, torque = documented_pump_flows(p_a, u_a, p_b, u_b, ω, D, TWO_PHASE_PUMP_D_NOM)
        residual, _ = two_phase_pump_residual(VariableDisplacementPump2P(), z, [D])
        @test -residual[7] ≈ flow rtol = 1e-12
        @test residual[5] ≈ torque rtol = 1e-12
        # 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ̄.
        mass_flow = 0.5
        z_flow = [p_a, u_a, p_b, u_b, ω, 0.0, mass_flow, 6e4, -5e4, 1.2e5]
        density = 2 / (documented_port_properties(p_a, u_a)[1] + documented_port_properties(p_b, u_b)[1])
        residual, _ = two_phase_pump_residual(FixedDisplacementPump2P(), z_flow, Float64[])
        @test residual[8] ≈ 6e4 - 5e4 + (p_b - p_a) * mass_flow / density rtol = 1e-12
        # 2상 상태 (ũ > 0)의 밀도는 포화 액체 밀도로 자른다.
        liquid_energy = NuriNetwork.two_phase_saturation_energies(NuriNetwork.DEFAULT_TWO_PHASE_FLUID, p_a)[1]
        wet = documented_port_properties(p_a, liquid_energy + 2e5)
        @test wet[1] ≈ documented_port_properties(p_a, liquid_energy)[1] rtol = 1e-12
    end

    @testset "3. 야코비안" begin
        points = ([1e6, 1.1e5, 3e6, 1.2e5, 150.0, 0.0, 0.6, 7e4, -7e4, 1.2e5],
            [2e6, 2e5, 1.5e6, 1.9e5, -80.0, 5.0, -0.3, -6e4, 6e4, 1.9e5],
            [5e5, 3e5, 8e6, 3.1e5, 300.0, -20.0, 1.2, 3.6e5, -3.6e5, 3.1e5])
        for constructor in (FixedDisplacementPump2P, VariableDisplacementPump2P)
            component = constructor(; no_load_torque_N_m=0.2)
            inputs = constructor === FixedDisplacementPump2P ? Float64[] : [4e-6]
            for z in points
                @test isempty(two_phase_pump_jacobian_mismatches(component, z, inputs))
            end
        end
    end

    @testset "4. 시험 모델: 기록의 포트 상태로 다시 계산한 문서 식" begin
        times_s = range(0.0, TWO_PHASE_PUMPS_END_S; length=TWO_PHASE_PUMPS_STEPS + 1)
        for name in ("Q1", "Q2")
            result = simulate(build_two_phase_pumps_system(name), BDF(; relative_tolerance=1e-10,
                absolute_tolerance=1e-13); t_end=TWO_PHASE_PUMPS_END_S, n_steps=TWO_PHASE_PUMPS_STEPS)
            y = result.outputs["net"]
            worst_flow = 0.0
            worst_torque = 0.0
            # t = 0의 출력은 시작값이라 첫 열은 뺀다.
            for column in 2:length(times_s)
                t = times_s[column]
                ω = TWO_PHASE_PUMP_SPEED[1] * sin(2π * TWO_PHASE_PUMP_SPEED[3] * t) + TWO_PHASE_PUMP_SPEED[2]
                D = TWO_PHASE_PUMP_D_NOM
                if name == "Q2"
                    D = TWO_PHASE_PUMP_DISPLACEMENT[1] * sin(2π * TWO_PHASE_PUMP_DISPLACEMENT[3] * t) +
                        TWO_PHASE_PUMP_DISPLACEMENT[2]
                end
                flow, torque = documented_pump_flows(y[4, column], y[5, column], y[6, column], y[8, column], ω, D,
                    TWO_PHASE_PUMP_D_NOM)
                worst_flow = max(worst_flow, abs(y[1, column] - flow) / abs(flow))
                worst_torque = max(worst_torque, abs(y[3, column] - torque) / abs(torque))
            end
            @test worst_flow < 1e-10
            @test worst_torque < 1e-10
            # 출구는 액체로 남고 펌프가 압력을 올린다.
            @test maximum(y[6, :]) > 2e6
        end
    end

    @testset "5. 원심 펌프 (2P)" begin
        @test_throws ArgumentError CentrifugalPump2P(; area_m2=0)
        @test NuriNetwork.component_internals(CentrifugalPump2P()) == 4
        @test NuriNetwork.port_domains(CentrifugalPump2P()) == (TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy,
            MechanicalRotational, MechanicalRotational)
        # 시작 ṁ은 공칭 유량 45 lpm (물 1000 kg/m³)이다.
        @test NuriNetwork.initial_internals(CentrifugalPump2P())[1] ≈ 0.75 rtol = 1e-12
        component = CentrifugalPump2P()
        curve = component.curve
        p_a = 1e6
        u_a = 1.1e5
        p_b = 1.3e6
        mass_flow = 0.9
        ω = 185.0
        z = [p_a, u_a, p_b, 1.1e5, ω, 0.0, mass_flow, 4e4, -3e4, 1.1e5]
        residual, _ = two_phase_pump_residual(component, z, Float64[])
        density = 1 / documented_port_properties(p_a, u_a)[1]
        gain, torque = NuriNetwork.centrifugal_pump_pressure_torque(curve, mass_flow / density, ω, density)
        # 식 1: p_B − p_A − Δp(ṁ/ρ_A, ω, ρ_A). 식 2: Φ_A + Φ_B + (p_B − p_A) ṁ/ρ_A. 토크는 R로 +τ.
        @test residual[7] ≈ p_b - p_a - gain rtol = 1e-12
        @test residual[8] ≈ 4e4 - 3e4 + (p_b - p_a) * mass_flow / density rtol = 1e-12
        @test residual[5] ≈ torque rtol = 1e-12
        @test residual[6] == -residual[5]
        for z in ([1e6, 1.1e5, 1.3e6, 1.2e5, 185.0, 0.0, 0.9, 6e4, -6e4, 1.2e5],
                [2e6, 2.5e5, 2.2e6, 2.5e5, 220.0, 10.0, 0.5, 1.2e5, -1.2e5, 2.5e5])
            @test isempty(two_phase_pump_jacobian_mismatches(component, z, Float64[]))
        end
        # 시험 모델 Q3: 기록의 포트 상태로 다시 계산한 곡선 식과 같다.
        result = simulate(build_two_phase_pumps_system("Q3"), BDF(; relative_tolerance=1e-10,
            absolute_tolerance=1e-13); t_end=TWO_PHASE_PUMPS_END_S, n_steps=TWO_PHASE_PUMPS_STEPS)
        y = result.outputs["net"]
        times_s = range(0.0, TWO_PHASE_PUMPS_END_S; length=TWO_PHASE_PUMPS_STEPS + 1)
        worst_pressure = 0.0
        worst_torque = 0.0
        for column in 2:length(times_s)
            ω = CENTRIFUGAL_PUMP_SPEED[1] * sin(2π * CENTRIFUGAL_PUMP_SPEED[3] * times_s[column]) + CENTRIFUGAL_PUMP_SPEED[2]
            density = 1 / documented_port_properties(y[4, column], y[5, column])[1]
            gain, torque = NuriNetwork.centrifugal_pump_pressure_torque(curve, y[1, column] / density, ω, density)
            worst_pressure = max(worst_pressure, abs(y[6, column] - y[4, column] - gain) / gain)
            worst_torque = max(worst_torque, abs(y[3, column] - torque) / torque)
        end
        @test worst_pressure < 1e-9
        @test worst_torque < 1e-10
    end
end
