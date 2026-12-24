# 작업 313c: FEM-Parameterized Synchronous Machine을 PC 측정 식과 Simscape 기록 (docs/problems/313c-pc-probe.md 4절, 8절)에
# 비교한다. 전체 3사례는 benchmarks/lib_electrical/bench_fem_synchronous_machine.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fem_synchronous_fixtures.jl"))

@testset "313c FEM-Parameterized Synchronous Machine" begin
    fixtures = ElectricalFEMSynchronousFixtures

    @testset "1. 매개변수" begin
        machine = fixtures.fem_synchronous_machine("fs_stator")
        @test machine.pole_pairs == 4
        @test length(NuriNetwork.port_domains(machine)) == 8
        @test length(NuriNetwork.port_domains(fixtures.fem_synchronous_machine("fs_stator"; winding=:delta))) == 7
        @test NuriNetwork.component_outputs(machine) == 9
        # 기본 Park 규칙은 q 앞섬, A상이 q축이다.
        @test fixtures.fem_synchronous_machine("fs_stator"; park_rule=:q_lead_a_q).park_offset_rad ≈ pi / 8
        # 표를 일부만 주면 오류다 (예시 표와 섞지 않는다).
        @test_throws ArgumentError FEMParameterizedSynchronousMachine(; angles_deg=collect(0.0:7.5:90))
        @test_throws ArgumentError fixtures.fem_synchronous_machine("fs_stator"; iron_loss=:empirical)
        # 등간격이 아니거나 구간 수가 3의 배수가 아닌 각은 받지 않는다 (측정 문서 8절 권장안).
        @test_throws ArgumentError fixtures.fem_synchronous_machine("fs_stator";
            angles_deg=vcat(0.0, 5.0, collect(15.0:7.5:90)))
        # 계자 자속 λ_f = λ_d(I_f) − λ_d(0)은 I_f = 0에서 0이고 미분 표는 계자 전류 축으로 기운다.
        table = machine.tables[:f_by_f]
        @test NuriNetwork.fem_interpolate(table, (0.0, 0.0, 1.0, 0.1)) > 0.03
    end

    @testset "1a. 기본 표 (상수 인덕턴스 예시)" begin
        # 표 키워드 없이 만들어지고 돌극 선형 동기기 (L_d = 3e-4 H, L_q = 2e-4 H, M_f = 0.01 H)를 낸다.
        machine = FEMParameterizedSynchronousMachine()
        @test machine.pole_pairs == 4
        currents_A = [10.0, -4.0, -6.0]
        field_A = 5.0
        angle_rad = 0.13
        inductance, _, _, _, _, _, _, torque = NuriNetwork.fem_synchronous_electrics(machine, currents_A, field_A,
            angle_rad, 50.0)
        @test inductance[1, 1] ≈ NuriNetwork.FEM_SYNCHRONOUS_EXAMPLE_D_INDUCTANCE_H rtol = 0.02
        @test inductance[2, 2] ≈ NuriNetwork.FEM_SYNCHRONOUS_EXAMPLE_Q_INDUCTANCE_H rtol = 0.02
        @test inductance[1, 4] ≈ NuriNetwork.FEM_SYNCHRONOUS_EXAMPLE_FIELD_MUTUAL_H rtol = 0.02
        @test inductance[4, 4] ≈ NuriNetwork.FEM_SYNCHRONOUS_EXAMPLE_FIELD_MUTUAL_H rtol = 0.02
        # 토크 T = 1.5 N (λ_d i_q − λ_q i_d)는 전류의 곱이라 표 보간 오차가 있다.
        @test isfinite(torque)
        @test FEMParameterizedSynchronousMachine(; interpolation=:smooth).pole_pairs == 4
        @test length(NuriNetwork.port_domains(FEMParameterizedSynchronousMachine(; winding=:delta))) == 7
    end

    @testset "2. 야코비안 = 차분, 상태 미분 = 전압 식" begin
        machine = fixtures.fem_synchronous_machine("fs_loss"; damping_N_m_s_rad=1e-3)
        view = NuriNetwork.LocalView(collect(1:8), 9:9, 1:6, 1:0, 1:9, 1:0)
        z = [1.2, -0.7, 0.4, 0.1, 3.0, -0.5, 6.0, 0.5, 0.02]
        x = [2.5, -1.8, -0.6, 2.7, 5.5, 0.37]
        point = NuriNetwork.NetworkPoint(z, x, Float64[], 0.0)
        residual = zeros(9)
        jacobian = zeros(9, 9)
        NuriNetwork.evaluate!(residual, jacobian, machine, view, point, 0)
        for j in 1:9
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            upper = zeros(9)
            NuriNetwork.evaluate!(upper, zeros(9, 9), machine, view, NuriNetwork.NetworkPoint(shifted, x, Float64[], 0.0),
                0)
            @test (upper .- residual) ./ step ≈ jacobian[:, j] atol = 1e-6
        end
        @test sum(residual[1:4]) ≈ 0 atol = 1e-12
        @test residual[5] ≈ 2.7
        @test residual[6] ≈ -2.7
        dx = zeros(6)
        NuriNetwork.state_derivatives!(dx, machine, view, point, 0)
        phase_V, field_V = NuriNetwork.fem_synchronous_voltages(machine, x[1:3], x[4], dx[1:3], dx[4], x[6], x[5])
        @test phase_V ≈ z[1:3] .- z[4]
        @test field_V ≈ z[5] - z[6]
        torque = NuriNetwork.fem_synchronous_torque_N_m(machine, x[1:3], x[4], x[6], x[5])[1]
        @test dx[5] ≈ (torque - 1e-3 * x[5] + z[9]) / 1e-6
    end

    @testset "3. Simscape 기록 (전류원, 식 비교): $name" for name in ("fs_stator", "fs_field", "fs_loss")
        errors, _, _, compared = fixtures.fem_synchronous_replay_errors(name)
        @test compared > 450
        for column in keys(errors)
            @test errors[column] <= 1e-7
        end
    end
end

@testset "313c FEM-Parameterized Synchronous Machine case file keys" begin
    flux_a, torque = ElectricalFEMSynchronousFixtures.fs_tables()
    nested(values) = [nested(selectdim(values, 1, k)) for k in axes(values, 1)]
    nested(values::AbstractVector) = collect(values)
    machine = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "m",
        "type" => "fem_parameterized_synchronous_machine", "nodes" => ["a", "b", "c", "n", "fp", "fn", "r", "c"],
        "pole_pairs" => 4, "park_rule" => "q_lead_a_d", "current_magnitudes_A" => [0.0, 2, 6],
        "current_advances_deg" => [-180.0, -90, 0, 90, 180], "field_currents_A" => [0.0, 2, 5],
        "angles_deg" => collect(0.0:7.5:90), "a_flux_table_Wb" => nested(flux_a), "torque_table_N_m" => nested(torque),
        "initial_field_current_A" => 3.0), "fem_parameterized_synchronous_machine")
    @test machine isa FEMParameterizedSynchronousMachine
    @test machine.park_offset_rad == 0
    @test machine.initial_states[4] == 3.0
    reference = ElectricalFEMSynchronousFixtures.fem_synchronous_machine("fs_stator")
    @test NuriNetwork.fem_interpolate(machine.tables[:torque], (2.0, 0.3, 1.0, 0.2)) ≈
          NuriNetwork.fem_interpolate(reference.tables[:torque], (2.0, 0.3, 1.0, 0.2))
end
