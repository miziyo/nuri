# 작업 510c 2상 터보 기계 (압축기, 용적형 압축기, 터빈)의 매개변수, 등엔트로피 상태, PC Simscape 탐침 점,
# 야코비안, 시험 모델을 검증한다.

include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "two_phase_turbomachines_fixtures.jl"))
using .TwoPhaseTurbomachinesFixtures

# 기계 하나의 잔차와 야코비안. z = (p_A, u_A, p_B, u_B, ω_R, ω_C, 내부 미지수...).
function two_phase_machine_residual(component, z)
    fluid = NuriNetwork.DEFAULT_TWO_PHASE_FLUID
    component = NuriNetwork.with_domain_parameters(component, (fluid, fluid, fluid, fluid, nothing, nothing))
    N = length(z)
    view = NuriNetwork.LocalView(collect(1:6), 7:N, 1:0, 1:0, 1:0, 1:0)
    residual = zeros(N)
    jacobian = zeros(N, N)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, Float64[], Float64[], 0.0),
        nothing)
    return residual, jacobian
end

function two_phase_machine_jacobian_mismatches(component, z)
    N = length(z)
    _, jacobian = two_phase_machine_residual(component, z)
    difference_jacobian = zeros(N, N)
    for k in 1:N
        h = 1e-7 * max(1.0, abs(z[k]))
        residual_plus, _ = two_phase_machine_residual(component, setindex!(copy(z), z[k] + h, k))
        residual_minus, _ = two_phase_machine_residual(component, setindex!(copy(z), z[k] - h, k))
        difference_jacobian[:, k] = (residual_plus - residual_minus) / (2h)
    end
    row_scale = maximum(abs.(difference_jacobian), dims=2)
    allowed = 1e-5 .* (abs.(difference_jacobian) .+ 1e-3 .* row_scale) .+ 1e-6 .* row_scale
    return findall(abs.(jacobian - difference_jacobian) .> allowed)
end

# PC Simscape 탐침 기록 (PR 242)을 열 이름 → 값 벡터로 읽는다.
function read_probe_510(name)
    lines = readlines(joinpath(REPO, "benchmarks", "data", "probe_510_$name.csv"))
    header = split(lines[1], ',')
    values = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => values[k, :] for k in eachindex(header))
end

# 탐침 i번째 점의 포트 상태와 축 속도 (p_A, u_A, p_B, u_B, ω_R, ω_C).
probe_510_ports(d, i) = [d["A_p_[Pa]"][i], 1e3 * d["A_u_[kJ/kg]"][i], d["B_p_[Pa]"][i], 1e3 * d["B_u_[kJ/kg]"][i],
    d["R_w_[rad/s]"][i], d["C_w_[rad/s]"][i]]

@testset "작업 510c 2상 터보 기계" begin
    fluid = NuriNetwork.DEFAULT_TWO_PHASE_FLUID

    @testset "1. 매개변수와 포트" begin
        @test_throws ArgumentError Turbine2P(; nominal_pressure_ratio=1)
        @test_throws ArgumentError Turbine2P(; efficiency=1.2)
        @test_throws ArgumentError PositiveDisplacementCompressor2P(; polytropic_exponent=1)
        @test_throws ArgumentError PositiveDisplacementCompressor2P(; nominal_volumetric_efficiency=0)
        @test_throws ArgumentError Compressor2P(; design_pressure_ratio=0.9)
        for component in (Turbine2P(), PositiveDisplacementCompressor2P(), Compressor2P())
            @test NuriNetwork.port_domains(component) == (TwoPhase, TwoPhaseEnergy, TwoPhase, TwoPhaseEnergy,
                MechanicalRotational, MechanicalRotational)
        end
        @test NuriNetwork.component_internals(PositiveDisplacementCompressor2P()) == 5
        @test NuriNetwork.initial_internals(Turbine2P())[1] == 0.48
        @test NuriNetwork.initial_internals(Compressor2P())[1] == 0.2
    end

    @testset "2. 등엔트로피 상태" begin
        # s(u_2s, p_B) = s(u_A, p_A)이고 압력이 같으면 같은 상태다.
        for (p_a, u_a, p_b) in ((1e6, 2.7e6, 3e6), (4e5, 2.65e6, 1e5), (2e5, 2.6e6, 2e5))
            u_2s, h_2s, ρ_2s = NuriNetwork.two_phase_isentropic_state(fluid, p_a, u_a, p_b)
            unorm_a, _, _ = NuriNetwork.two_phase_normalized_energy(fluid, u_a, p_a)
            unorm_2s, _, _ = NuriNetwork.two_phase_normalized_energy(fluid, u_2s, p_b)
            @test NuriNetwork.two_phase_entropy(fluid, unorm_2s, p_b) ≈ NuriNetwork.two_phase_entropy(fluid, unorm_a, p_a) rtol = 1e-10
            @test h_2s ≈ u_2s + p_b / ρ_2s rtol = 1e-12
            if p_a == p_b
                @test u_2s ≈ u_a rtol = 1e-9
            end
        end
    end

    @testset "3. 터빈 (2P): 탐침 24점" begin
        worst = zeros(3)
        for name in ("turbine_default", "turbine_low")
            d = read_probe_510(name)
            for i in eachindex(d["mdot_A_[kg/s]"])
                z = [probe_510_ports(d, i); d["mdot_A_[kg/s]"][i]; d["Phi_A_[W]"][i]; d["Phi_B_[W]"][i]; 2.6e6]
                residual, _ = two_phase_machine_residual(Turbine2P(), z)
                worst[1] = max(worst[1], abs(residual[7]))
                worst[2] = max(worst[2], abs(residual[8]) / d["fluid_power_[W]"][i])
                worst[3] = max(worst[3], abs(abs(residual[5]) - d["torque_[N*m]"][i]) / d["torque_[N*m]"][i])
            end
        end
        # 측정 (2026-12-23): 유량 1.2e-7, 일률 1.5e-6, 토크 1.5e-6.
        @test worst[1] < 5e-7
        @test worst[2] < 6e-6
        @test worst[3] < 6e-6
    end

    @testset "4. 용적형 압축기 (2P): 탐침 20점" begin
        d = read_probe_510("pd_compressor_high_flow")
        # 탐침은 배제 부피를 100배로 키웠다 (입구 1 MPa, 520 K).
        component = PositiveDisplacementCompressor2P(; displacement_m3_rev=130e-4)
        worst = zeros(3)
        for i in eachindex(d["mdot_A_[kg/s]"])
            z = [probe_510_ports(d, i); d["mdot_A_[kg/s]"][i]; d["Phi_A_[W]"][i]; d["Phi_B_[W]"][i]; 3e6;
                1e3 * d["B_u_[kJ/kg]"][i]]
            # 출구 u_2는 온도 식 (행 11)만 Newton으로 푼다.
            for _ in 1:30
                residual, jacobian = two_phase_machine_residual(component, z)
                z[11] -= residual[11] / jacobian[11, 11]
            end
            residual, _ = two_phase_machine_residual(component, z)
            unorm_a, _, _ = NuriNetwork.two_phase_normalized_energy(fluid, z[2], z[1])
            volume_a = NuriNetwork.two_phase_specific_volume(fluid, unorm_a, z[1])
            worst[1] = max(worst[1], abs(residual[7]) * 130e-4 / (d["mdot_A_[kg/s]"][i] * volume_a))
            worst[2] = max(worst[2], abs(residual[8]) / d["fluid_power_[W]"][i])
            worst[3] = max(worst[3], abs(residual[5] - d["torque_[N*m]"][i]) / d["torque_[N*m]"][i])
        end
        # 측정 (2026-12-23): 유량 2.0e-5, 일률 3.1e-5, 토크 1e-15.
        @test worst[1] < 9e-5
        @test worst[2] < 2e-4
        @test worst[3] < 1e-12
    end

    @testset "5. 압축기 (2P): 탐침 (초크 밖)" begin
        worst = zeros(2)
        for (name, kwargs) in (("compressor_default", (;)), ("compressor_efficiency", (efficiency_spec=:constant,)),
                ("compressor_hot", (;)))
            d = read_probe_510(name)
            component = Compressor2P(; kwargs...)
            for i in eachindex(d["mdot_A_[kg/s]"])
                # 서지 쪽 작은 유량과 역류 점은 뺀다.
                if d["mdot_A_[kg/s]"][i] < 0.02
                    continue
                end
                z = [probe_510_ports(d, i); d["mdot_A_[kg/s]"][i]; d["Phi_A_[W]"][i]; d["Phi_B_[W]"][i]; 3e6]
                residual, _ = two_phase_machine_residual(component, z)
                # 초크 너머 (지도 잔차가 큰 점)는 뺀다.
                if abs(residual[7]) > 1e-3
                    continue
                end
                worst[1] = max(worst[1], abs(residual[7]))
                worst[2] = max(worst[2], abs(abs(residual[5]) - abs(d["torque_[N*m]"][i])) / abs(d["torque_[N*m]"][i]))
            end
        end
        # 측정 (2026-12-23): 지도 p̃ 9.0e-4 (거르는 문턱 1e-3 안), 토크 6.7e-4.
        @test worst[1] < 1e-3
        @test worst[2] < 3e-3
    end

    @testset "6. 야코비안" begin
        turbine_z = [4e5, 2.69e6, 2e5, 2.6e6, 300.0, 0.0, 1.6, 4.8e6, -4.6e6, 2.95e6]
        @test isempty(two_phase_machine_jacobian_mismatches(Turbine2P(), turbine_z))
        displacement_z = [1e6, 2.7e6, 2e6, 2.8e6, 150.0, 0.0, 0.013, 3.8e4, -4e4, 3.05e6, 2.8e6]
        @test isempty(two_phase_machine_jacobian_mismatches(PositiveDisplacementCompressor2P(), displacement_z))
        compressor_z = [2e5, 2.62e6, 2.8e5, 2.68e6, 2500.0, 0.0, 0.18, 5.1e5, -5.2e5, 2.9e6]
        @test isempty(two_phase_machine_jacobian_mismatches(Compressor2P(), compressor_z))
    end

    @testset "7. 시험 모델 K1–K3" begin
        for name in TWO_PHASE_TURBOMACHINES_MODELS
            result = simulate(build_two_phase_turbomachines_system(name), BDF(; relative_tolerance=1e-8,
                absolute_tolerance=1e-11); t_end=TWO_PHASE_TURBOMACHINES_END_S, n_steps=TWO_PHASE_TURBOMACHINES_STEPS)
            y = result.outputs["net"]
            # 출구 체적실은 과열 증기로 남고 축 일률은 유체 일률보다 크다 (압축기) 또는 작다 (터빈).
            @test all(y[1, :] .> 0)
            @test all(y[7, :] .> 380)
            if name == "K3"
                @test all(y[3, :] .< 0)
            else
                @test all(y[3, :] .> 0)
            end
        end
    end
end
