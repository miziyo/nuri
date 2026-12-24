# 작업 313c: FEM-Parameterized Induction Machine을 PC 측정 식과 Simscape 기록 (docs/problems/313c-pc-probe.md 5절)에
# 비교한다. 전체 5사례는 benchmarks/lib_electrical/bench_fem_induction_machine.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fem_induction_fixtures.jl"))

@testset "313c FEM-Parameterized Induction Machine" begin
    fixtures = ElectricalFEMInductionFixtures

    @testset "1. 매개변수와 대칭 표" begin
        machine = fixtures.fem_induction_machine("fi_squirrel")
        @test machine.pole_pairs == 2
        @test length(NuriNetwork.port_domains(machine)) == 8
        @test length(NuriNetwork.port_domains(fixtures.fem_induction_machine("fi_wound"))) == 14
        @test NuriNetwork.component_outputs(machine) == 12
        # 표를 일부만 주면 오류다 (예시 표와 섞지 않는다).
        @test_throws ArgumentError FEMParameterizedInductionMachine(; d_currents_A=[0.0, 1])
        @test_throws ArgumentError fixtures.fem_induction_machine("fi_squirrel"; rotor=:double_cage)
        @test_throws ArgumentError fixtures.fem_induction_machine("fi_squirrel"; rotor_resistance_frequencies_Hz=[0.0, 5],
            rotor_resistance_table_Ohm=[1.5])
        # Λ_d는 i_d의 홀함수·i_qs의 짝함수, Λ_q는 그 반대다.
        d_table = machine.tables[:d_flux]
        q_table = machine.tables[:q_flux]
        @test NuriNetwork.fem_interpolate(d_table, (-3.0, -4.0)) ≈ -NuriNetwork.fem_interpolate(d_table, (3.0, 4.0))
        @test NuriNetwork.fem_interpolate(q_table, (-3.0, -4.0)) ≈ -NuriNetwork.fem_interpolate(q_table, (3.0, 4.0))
        @test NuriNetwork.fem_interpolate(q_table, (-3.0, 4.0)) ≈ NuriNetwork.fem_interpolate(q_table, (3.0, 4.0))
        # 원래 Akima 미분 표: 대칭으로 늘린 i_d 축 (−6, −2, 0, 2, 6)의 0에서 (0.2, 0.2, 0.2, 0.2) 둘레 기울기는 0.2다.
        @test NuriNetwork.fem_interpolate(machine.tables[:d_by_d], (0.0, 0.0)) ≈ 0.2
        @test NuriNetwork.fem_akima_grid_derivative([0.0, 1, 2, 3], [0.0, 1, 2, 3], 1) ≈ ones(4)
    end

    @testset "1a. 기본 표 (상수 인덕턴스 예시)" begin
        # 표 키워드 없이 만들어지고 선형 유도기 (L_m = 0.03 H, L_σ = 2e-3 H)를 낸다.
        for rotor in (:squirrel_cage, :wound)
            machine = FEMParameterizedInductionMachine(; rotor=rotor)
            @test machine.wound == (rotor == :wound)
            @test NuriNetwork.fem_interpolate(machine.tables[:d_flux], (-7.0, 3.0)) ≈ -7.0 * 0.03
            @test NuriNetwork.fem_interpolate(machine.tables[:q_flux], (4.0, -3.0)) ≈ -3.0 * 2e-3
            @test NuriNetwork.fem_interpolate(machine.tables[:d_by_d], (2.0, 1.0)) ≈ 0.03
            @test NuriNetwork.fem_interpolate(machine.tables[:q_by_q], (2.0, 1.0)) ≈ 2e-3
        end
        @test length(NuriNetwork.port_domains(NuriNetwork.FEMParameterizedInductionMachineWoundRotor())) == 14
        @test !NuriNetwork.FEMParameterizedInductionMachineSquirrelCage(; interpolation=:smooth).wound
    end

    @testset "2. 미끄럼과 회전자 저항 표" begin
        machine = fixtures.fem_induction_machine("fi_frequency")
        for (voltage, current, flux) in ((0.0, 2.0, 0.12), (0.0, -3.0, 0.1), (5.0, 8.0, 0.2), (0.0, 20.0, 0.3))
            slip, resistance = NuriNetwork.fem_induction_slip(machine, voltage, current, flux)
            # 표 R_r(ω_s/2π) (끝 값 고정)와 미끄럼 식을 함께 만족한다.
            frequency = clamp(slip / (2pi), 0.0, 50.0)
            table = [1.5, 1.8, 2.5, 3.5]
            breaks = [0.0, 5, 20, 50]
            k = clamp(searchsortedlast(breaks, frequency), 1, 3)
            expected = table[k] + (frequency - breaks[k]) / (breaks[k + 1] - breaks[k]) * (table[k + 1] - table[k])
            @test resistance ≈ expected
            @test slip ≈ (voltage + resistance * current) * flux / (flux^2 + 1e-8)
        end
        constant = fixtures.fem_induction_machine("fi_squirrel")
        @test NuriNetwork.fem_induction_slip(constant, 0.0, 2.0, 0.1)[1] ≈ 1.5 * 2 * 0.1 / (0.01 + 1e-8)
    end

    @testset "3. 야코비안 = 차분, 상태 미분 = dq 식" begin
        machine = fixtures.fem_induction_machine("fi_wound"; damping_N_m_s_rad=0.01)
        view = NuriNetwork.LocalView(collect(1:14), 15:15, 1:6, 1:0, 1:12, 1:0)
        z = [30.0, -50.0, 20.0, 0.5, -0.2, 0.1, 130.0, 0.0, 4.0, -1.0, -3.0, 0.2, 0.1, 0.0, 0.3]
        x = [7.0, 1.5, -6.0, 0.4, 130.0, 0.9]
        point = NuriNetwork.NetworkPoint(z, x, Float64[], 0.0)
        residual = zeros(15)
        jacobian = zeros(15, 15)
        NuriNetwork.evaluate!(residual, jacobian, machine, view, point, 0)
        for j in 1:15
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            upper = zeros(15)
            NuriNetwork.evaluate!(upper, zeros(15, 15), machine, view,
                NuriNetwork.NetworkPoint(shifted, x, Float64[], 0.0), 0)
            @test (upper .- residual) ./ step ≈ jacobian[:, j] atol = 1e-6
        end
        # 앞쪽으로 들어간 전류가 뒤쪽으로 나오고, 영상 전류는 없다.
        @test residual[1:3] ≈ -residual[4:6]
        @test sum(residual[1:3]) ≈ 0 atol = 1e-12
        @test collect(NuriNetwork.fem_park(x[4], residual[1:3]...)) ≈ [x[1], x[2], 0.0] atol = 1e-12
        @test collect(NuriNetwork.fem_park(x[4] - 2x[6], residual[9:11]...)) ≈ [x[3], -x[2], 0.0] atol = 1e-12
        dx = zeros(6)
        NuriNetwork.state_derivatives!(dx, machine, view, point, 0)
        stator_V = z[1:3] .- z[4:6]
        rotor_V = z[9:11] .- z[12:14]
        rates, electrical_speed, slip, resistance = NuriNetwork.fem_induction_rates(machine, x[1:3], stator_V, rotor_V,
            x[4], x[6], x[5])
        @test dx[1:3] ≈ rates
        @test dx[4] ≈ electrical_speed ≈ slip + 2 * 130
        # dq 식에 상태 미분을 넣으면 전압이 나온다 (회전자 식은 λ_dr의 차분으로 본다).
        tables = machine.tables
        magnetizing = (x[1] + x[3], x[2])
        d_flux, q_flux, rotor_flux, leakage = NuriNetwork.fem_induction_fluxes(machine, x[1:3]...)
        v_ds, v_qs, _ = NuriNetwork.fem_park(x[4], stator_V...)
        v_dr, _, _ = NuriNetwork.fem_park(x[4] - 2x[6], rotor_V...)
        d_by_d = NuriNetwork.fem_interpolate(tables[:d_by_d], magnetizing)
        d_by_q = NuriNetwork.fem_interpolate(tables[:d_by_q], magnetizing)
        q_by_d = NuriNetwork.fem_interpolate(tables[:q_by_d], magnetizing)
        @test v_ds ≈ x[1] + d_by_d * (dx[1] + dx[3]) + d_by_q * dx[2] - dx[4] * q_flux
        @test v_qs ≈ x[2] + q_by_d * (dx[1] + dx[3]) + leakage * dx[2] + dx[4] * d_flux
        # dλ_dr/dt를 중앙 차분으로 본다 (전류 변화가 표 칸을 넘지 않을 만큼 작은 간격).
        step = 1e-6 / maximum(abs, dx[1:3])
        ahead = NuriNetwork.fem_induction_fluxes(machine, (x[1:3] .+ step .* dx[1:3])...)[3]
        behind = NuriNetwork.fem_induction_fluxes(machine, (x[1:3] .- step .* dx[1:3])...)[3]
        @test v_dr - 1.5 * x[3] ≈ (ahead - behind) / (2step) rtol = 1e-6
        torque = NuriNetwork.fem_induction_torque_N_m(machine, x[1:3]...)
        @test torque ≈ 1.5 * 2 * (d_flux * x[2] - q_flux * x[1])
        @test dx[5] ≈ (torque - 0.01 * x[5] + z[15]) / 0.02
    end

    @testset "4. Simscape 기록 (식 비교): $name" for name in ("fi_squirrel", "fi_frequency", "fi_free", "fi_wound")
        errors = fixtures.fem_induction_replay_errors(name)
        for column in keys(errors)
            @test errors[column] <= 1e-6
        end
    end

    @testset "5. Simscape 기록 (회로 풀이): fi_wound" begin
        solver = BDF(; relative_tolerance=1e-7, absolute_tolerance=1e-9)
        errors = fixtures.fem_induction_errors("fi_wound", solver)[1]
        for column in keys(errors)
            @test errors[column] <= 1e-2
        end
    end
end

@testset "313c FEM-Parameterized Induction Machine case file keys" begin
    params = Dict{String, Any}("name" => "m", "nodes" => ["a1", "b1", "c1", "a2", "b2", "c2", "r", "c"],
        "pole_pairs" => 2, "d_currents_A" => [0.0, 2, 6], "q_currents_A" => [0.0, 3, 8],
        "d_flux_table_Wb" => [[0.0, 0, 0], [0.4, 0.38, 0.34], [0.8, 0.77, 0.7]],
        "q_flux_table_Wb" => [[0.0, 0.03, 0.07], [0.0, 0.028, 0.066], [0.0, 0.025, 0.06]],
        "rotor_resistance_frequencies_Hz" => [0.0, 5, 20, 50], "rotor_resistance_table_Ohm" => [1.5, 1.8, 2.5, 3.5],
        "interpolation" => "linear")
    cage = NuriNetwork.lane_component_from_params(merge(params,
        Dict{String, Any}("type" => "fem_parameterized_induction_machine_squirrel_cage")),
        "fem_parameterized_induction_machine_squirrel_cage")
    @test cage isa FEMParameterizedInductionMachine
    @test !cage.wound
    @test cage.resistance_table_Ohm == [1.5, 1.8, 2.5, 3.5]
    wound = NuriNetwork.lane_component_from_params(merge(params,
        Dict{String, Any}("type" => "fem_parameterized_induction_machine_wound_rotor")),
        "fem_parameterized_induction_machine_wound_rotor")
    @test wound.wound
    @test NuriNetwork.fem_interpolate(wound.tables[:d_flux], (2.0, 3.0)) ≈ 0.38
end
