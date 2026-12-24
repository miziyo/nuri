# 작업 312z: Hybrid Excitation PMSM을 PC 측정 식과 Simscape 기록 (docs/problems/312z-pc-probe.md 3절)에 비교한다.
# 전체 3사례는 benchmarks/lib_electrical/bench_hybrid_excitation_pmsm.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "hybrid_excitation_pmsm_fixtures.jl"))

@testset "312z Hybrid Excitation PMSM" begin
    solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)

    @testset "1. 매개변수" begin
        machine = HybridExcitationPMSM()
        @test machine.pole_pairs == 6
        @test machine.flux_linkage_Wb == 0.09
        @test machine.angle_offset_rad == 0
        @test HybridExcitationPMSM(; rotor_angle=:q_axis).angle_offset_rad ≈ -pi / 2
        @test NuriNetwork.component_outputs(HybridExcitationPMSM(; instrumented=true)) == 7
        @test length(NuriNetwork.port_domains(machine)) == 8
        @test_throws ArgumentError HybridExcitationPMSM(; pole_pairs=0)
        @test_throws ArgumentError HybridExcitationPMSM(; rotor_angle=:x_axis)
        # L_d L_f ≤ (3/2) L_mf²이면 d축·계자 연립식을 풀 수 없다.
        @test_throws ArgumentError HybridExcitationPMSM(; mutual_inductance_H=0.4)
    end

    @testset "2. 야코비안 = 차분, dq0 식" begin
        machine = HybridExcitationPMSM(; instrumented=true)
        view = NuriNetwork.LocalView(collect(1:8), 9:9, 1:6, 1:0, 1:7, 1:0)
        z = [50.0, -20.0, -40.0, 1.0, 30.0, -2.0, 21.0, 0.5, 3.0]
        x = [-5.0, 12.0, 0.4, 6.0, 20.5, 0.37]
        point = NuriNetwork.NetworkPoint(z, x, Float64[], 0.0)
        residual = zeros(9)
        jacobian = zeros(9, 9)
        NuriNetwork.evaluate!(residual, jacobian, machine, view, point, 0)
        for j in 1:9
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            upper = zeros(9)
            NuriNetwork.evaluate!(upper, zeros(9, 9), machine, view, NuriNetwork.NetworkPoint(shifted, x, Float64[], 0.0), 0)
            @test (upper .- residual) ./ step ≈ jacobian[:, j] atol = 1e-6
        end
        # 상 전류 합 = 3 i_0이 중성점으로 나간다. 계자 전류는 f+로 들어간다.
        @test sum(residual[1:4]) ≈ 0 atol = 1e-12
        @test residual[5] ≈ 6.0
        # 상태 미분을 dq0 식에 넣으면 전압이 나온다.
        dx = zeros(6)
        NuriNetwork.state_derivatives!(dx, machine, view, point, 0)
        theta = 6 * x[6]
        phase = z[1:3] .- z[4]
        angles = [theta, theta - 2pi / 3, theta + 2pi / 3]
        v_d = 2 / 3 * sum(cos.(angles) .* phase)
        v_q = -2 / 3 * sum(sin.(angles) .* phase)
        omega_e = 6 * x[5]
        @test v_d ≈ 0.7 * x[1] + 3.1e-3 * dx[1] + 6.7e-3 * dx[4] - omega_e * 4.5e-3 * x[2]
        @test v_q ≈ 0.7 * x[2] + 4.5e-3 * dx[2] + omega_e * (3.1e-3 * x[1] + 6.7e-3 * x[4] + 0.09)
        @test z[5] - z[6] ≈ 2.85 * x[4] + 60e-3 * dx[4] + 1.5 * 6.7e-3 * dx[1]
        @test sum(phase) / 3 ≈ 0.7 * x[3] + 0.6e-3 * dx[3]
        torque = 1.5 * 6 * (x[2] * (3.1e-3 * x[1] + 6.7e-3 * x[4] + 0.09) - x[1] * 4.5e-3 * x[2])
        @test dx[5] ≈ (torque + z[9]) / 0.01
    end

    @testset "3. Simscape 기록: $name" for name in ("hm_field", "hm_free")
        errors = ElectricalHybridExcitationFixtures.hesm_errors(name, solver)[1]
        for column in keys(errors)
            @test errors[column] <= 1e-6
        end
    end
end

@testset "312z Hybrid Excitation PMSM case file keys" begin
    machine = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "m", "type" => "hybrid_excitation_pmsm",
        "nodes" => ["a", "b", "c", "n", "fp", "fn", "r", "c"], "rotor_angle" => "q_axis", "pole_pairs" => 4,
        "initial_field_current_A" => 3.5), "hybrid_excitation_pmsm")
    @test machine isa HybridExcitationPMSM
    @test machine.pole_pairs == 4
    @test machine.angle_offset_rad ≈ -pi / 2
    @test machine.initial_states[4] == 3.5
end
