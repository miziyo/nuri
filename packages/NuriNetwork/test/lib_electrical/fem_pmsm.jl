# 작업 313c: FEM 표 도구와 FEM-Parameterized PMSM을 PC 측정 식과 Simscape 기록 (docs/problems/313c-pc-probe.md 1절, 3절)에
# 비교한다. 전체 14사례는 benchmarks/lib_electrical/bench_fem_pmsm.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fem_pmsm_fixtures.jl"))

@testset "313c FEM 표 도구" begin
    @testset "1. 직선 보간과 표 밖" begin
        axes2 = [[0.0, 1, 3], [-1.0, 0, 2]]
        values = [2x + 3y + x * y for x in axes2[1], y in axes2[2]]
        table = FEMTable(axes2, values)
        # 쌍선형 함수는 표 안팎에서 그대로 나온다 (직선으로 늘림).
        @test NuriNetwork.fem_interpolate(table, (0.5, 1.5)) ≈ 2 * 0.5 + 3 * 1.5 + 0.75
        @test NuriNetwork.fem_interpolate(table, (4.0, -2.0)) ≈ 8 - 6 - 8
        clamped = FEMTable(axes2, values; extrapolation=:clamp)
        @test NuriNetwork.fem_interpolate(clamped, (4.0, -2.0)) ≈ values[3, 1]
        @test NuriNetwork.fem_gradient(table, (0.5, 1.5), 1) ≈ 2 + 1.5
        @test NuriNetwork.fem_gradient(clamped, (4.0, 1.0), 1) == 0
        @test_throws ArgumentError FEMTable(axes2, values[:, 1:2])
        @test_throws ArgumentError FEMTable([[0.0, 0, 1], [0.0, 1, 2]], values)
        @test_throws ArgumentError FEMTable(axes2, values; periodic=(false, true))
        @test_throws ArgumentError FEMTable(axes2, values; extrapolation=:nearest)
    end

    @testset "2. 주기 축과 smooth" begin
        angles = collect(0.0:0.5:2.0)
        values = [sin(pi * a) + c for c in (0.0, 1.0), a in angles]
        table = FEMTable([[0.0, 1.0], angles], values; periodic=(false, true))
        @test NuriNetwork.fem_interpolate(table, (0.0, 0.25 + 2.0)) ≈ NuriNetwork.fem_interpolate(table, (0.0, 0.25))
        @test NuriNetwork.fem_interpolate(table, (1.0, -0.25)) ≈ NuriNetwork.fem_interpolate(table, (1.0, 1.75))
        # 1차원 smooth는 수정 Akima Hermite (ee_makima_slopes, ee_hermite)와 같다.
        x = [0.0, 1, 2, 4, 5, 7]
        y = [0.0, 1, 0.5, 3, 3.2, 1]
        line = FEMTable([x], y; method=:smooth)
        slopes = NuriNetwork.ee_makima_slopes(x, y)
        for position in (-0.5, 0.3, 2.7, 4.5, 6.9, 8.0)
            @test NuriNetwork.fem_interpolate(line, (position,)) ≈ NuriNetwork.ee_hermite(x, y, slopes, position)
        end
        # 1차식은 smooth도 그대로 낸다.
        plane = FEMTable([x, [0.0, 1, 3]], [2a - b for a in x, b in [0.0, 1, 3]]; method=:smooth)
        @test NuriNetwork.fem_interpolate(plane, (2.5, 2.2)) ≈ 2.8
    end

    @testset "3. 격자점 미분 표" begin
        axis = [0.0, 1, 3, 4]
        values = axis .^ 2
        slope = NuriNetwork.fem_grid_derivative(values, axis, 1)
        @test slope ≈ [1.0, 9 / 3, 15 / 3, 7.0]
        period = [0.0, 1, 2, 3, 4]
        wave = [0.0, 1, 0, -1, 0]
        periodic = NuriNetwork.fem_grid_derivative(wave, period, 1; periodic=true)
        @test periodic ≈ [1.0, 0, -1, 0, 1]
        # 극좌표 F = i_d = −I sin β의 미분은 (1, 0)이다.
        magnitudes = [0.0, 1, 2]
        advances = collect(range(-pi, pi; length=9))
        flux = [-i * sin(b) for i in magnitudes, b in advances]
        by_magnitude = NuriNetwork.fem_grid_derivative(flux, magnitudes, 1)
        by_advance = NuriNetwork.fem_grid_derivative(flux, advances, 2; periodic=true)
        by_d, by_q = NuriNetwork.fem_polar_to_dq_derivatives(by_magnitude, by_advance, magnitudes, advances, 1, 2)
        @test maximum(abs, by_d[3, :] .- 1) < 0.1
        @test by_d[1, :] == by_d[2, :]
        @test all(isapprox.(NuriNetwork.fem_park(0.3, NuriNetwork.fem_inverse_park(0.3, 1.0, -2.0, 0.5)...),
            (1.0, -2.0, 0.5)))
        @test NuriNetwork.fem_nested_array([[1, 2], [3, 4], [5, 6]]) == [1.0 2; 3 4; 5 6]
        @test NuriNetwork.fem_solve([2.0 1; 1 3], [3.0, 5]) ≈ [0.8, 1.4]
    end
end

@testset "313c FEM-Parameterized PMSM" begin
    @testset "1. 매개변수" begin
        machine = ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_2d")
        @test machine.pole_pairs == 4
        @test length(NuriNetwork.port_domains(machine)) == 6
        @test NuriNetwork.component_outputs(machine) == 8
        @test length(NuriNetwork.port_domains(ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_2d"; winding=:delta))) == 5
        @test ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_dq_park").q_sign == -1
        @test ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_dq_park").park_offset_rad ≈ -pi / 8
        # 표를 일부만 주면 오류다 (예시 표와 섞지 않는다).
        @test_throws ArgumentError FEMParameterizedPMSM(; currents_A=[-1.0, 0, 1])
        @test_throws ArgumentError ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_2d"; parameterization=:table_5d)
        @test_throws ArgumentError ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_2d"; angles_deg=[0.0, 20, 50, 80])
        @test_throws ArgumentError ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_2d"; iron_loss=:coefficients)
        # A상 자속 표는 등간격이고 구간 수가 3의 배수인 각만 받는다 (측정 문서 8절 권장안).
        @test_throws ArgumentError ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_a";
            angles_deg=[0.0, 10, 30, 45, 60, 75, 90])
        @test_throws ArgumentError ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_a"; angles_deg=collect(0.0:18:90),
            a_flux_table_Wb=zeros(5, 5, 6))
    end

    @testset "1a. 기본 표 (상수 인덕턴스 예시): $form" for form in NuriNetwork.FEM_PMSM_PARAMETERIZATIONS
        # 표 키워드 없이 만들어지고, 모든 표 방식이 같은 비돌극 선형 기계 (L = 2e-4 H, ψ = 0.02 Wb)를 낸다.
        machine = FEMParameterizedPMSM(; parameterization=form)
        @test machine.parameterization == form
        @test machine.pole_pairs == 6
        currents_A = [10.0, -4.0, -6.0]
        angle_rad = 0.13
        speed_rad_s = 50.0
        matrix, emf, torque = NuriNetwork.fem_pmsm_electrics(machine, currents_A, angle_rad, speed_rad_s)
        _, q_A, _ = NuriNetwork.fem_park(6 * angle_rad, currents_A...)
        flux_Wb = NuriNetwork.FEM_PMSM_EXAMPLE_PM_FLUX_Wb
        @test torque ≈ 1.5 * 6 * flux_Wb * q_A rtol = 0.02
        # A상 회전 전압 d(ψ cos Nθ)/dt = −N ψ sin(N θ) ω (각 격자 차분 오차 2 % 안쪽).
        @test emf[1] ≈ -6 * flux_Wb * sin(6 * angle_rad) * speed_rad_s rtol = 0.02
        # 평형 전류에 대한 인덕턴스 M_aa − M_ab = L.
        @test matrix[1, 1] - matrix[1, 2] ≈ NuriNetwork.FEM_PMSM_EXAMPLE_INDUCTANCE_H rtol = 0.02
        @test FEMParameterizedPMSM(; parameterization=form, interpolation=:smooth).parameterization == form
    end

    @testset "2. 야코비안 = 차분, 상태 미분 = 전압 식: $name" for name in ("fp_2d", "fp_3d", "fp_dq_polar", "fp_a")
        machine = ElectricalFEMPMSMFixtures.fem_pmsm_machine(name; damping_N_m_s_rad=1e-3)
        view = NuriNetwork.LocalView(collect(1:6), 7:7, 1:5, 1:0, 1:8, 1:0)
        z = [1.2, -0.7, 0.4, 0.1, 6.0, 0.5, 0.02]
        x = [1.5, -0.8, 0.6, 5.5, 0.37]
        point = NuriNetwork.NetworkPoint(z, x, Float64[], 0.0)
        residual = zeros(7)
        jacobian = zeros(7, 7)
        NuriNetwork.evaluate!(residual, jacobian, machine, view, point, 0)
        for j in 1:7
            step = 1e-6
            shifted = copy(z)
            shifted[j] += step
            upper = zeros(7)
            NuriNetwork.evaluate!(upper, zeros(7, 7), machine, view, NuriNetwork.NetworkPoint(shifted, x, Float64[], 0.0),
                0)
            @test (upper .- residual) ./ step ≈ jacobian[:, j] atol = 1e-6
        end
        # 상 전류 합이 중성점으로 나간다.
        @test sum(residual[1:4]) ≈ 0 atol = 1e-12
        @test residual[1:3] ≈ x[1:3]
        dx = zeros(5)
        NuriNetwork.state_derivatives!(dx, machine, view, point, 0)
        voltages = NuriNetwork.fem_pmsm_phase_voltages(machine, x[1:3], dx[1:3], x[5], x[4])
        @test voltages ≈ z[1:3] .- z[4]
        torque = NuriNetwork.fem_pmsm_torque_N_m(machine, x[1:3], x[5], x[4])[1]
        @test dx[4] ≈ (torque - 1e-3 * x[4] + z[7]) / 1e-6
        @test dx[5] == x[4]
    end

    @testset "3. 델타 결선의 단자 전류" begin
        machine = ElectricalFEMPMSMFixtures.fem_pmsm_machine("fp_2d"; winding=:delta)
        view = NuriNetwork.LocalView(collect(1:5), 6:6, 1:5, 1:0, 1:8, 1:0)
        point = NuriNetwork.NetworkPoint([1.0, 0.5, -0.2, 3.0, 0.0, 0.0], [1.5, -0.8, 0.6, 3.0, 0.1], Float64[], 0.0)
        residual = zeros(6)
        NuriNetwork.evaluate!(residual, zeros(6, 6), machine, view, point, 0)
        @test residual[1:3] ≈ [1.5 - 0.6, -0.8 - 1.5, 0.6 + 0.8]
        dx = zeros(5)
        NuriNetwork.state_derivatives!(dx, machine, view, point, 0)
        @test NuriNetwork.fem_pmsm_phase_voltages(machine, [1.5, -0.8, 0.6], dx[1:3], 0.1, 3.0) ≈ [0.5, 0.7, -1.2]
    end

    @testset "4. Simscape 기록 (전류원, 식 비교): $name" for name in ("fp_2d", "fp_2d_loss", "fp_4d", "fp_dq_polar",
            "fp_a_polar", "fp_dq_park", "fp_dq_loss_speed")
        errors = ElectricalFEMPMSMFixtures.fem_pmsm_replay_errors(name)[1]
        for column in keys(errors)
            @test errors[column] <= 1e-7
        end
    end

    @testset "5. Simscape 기록 (전압원 회로망): fp_2d_sine" begin
        solver = BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10)
        errors = ElectricalFEMPMSMFixtures.fem_pmsm_sine_errors(solver)[1]
        for column in keys(errors)
            @test errors[column] <= 1e-6
        end
    end
end

@testset "313c FEM-Parameterized PMSM case file keys" begin
    machine = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "m", "type" => "fem_parameterized_pmsm",
        "nodes" => ["a", "b", "c", "n", "r", "c"], "parameterization" => "mutual_2d", "pole_pairs" => 4,
        "currents_A" => [-2.0, 0, 1, 3], "angles_deg" => [0.0, 20, 50, 90],
        "flux_current_slope_table_H" => [[0.02, 0.03, 0.025, 0.02], [0.03, 0.04, 0.035, 0.03], [0.025, 0.03, 0.03, 0.025],
            [0.015, 0.02, 0.018, 0.015]],
        "flux_angle_slope_table_Wb_rad" => [[0.1, -0.3, 0.2, 0.1], [0.12, -0.35, 0.25, 0.12], [0.11, -0.33, 0.22, 0.11],
            [0.08, -0.25, 0.18, 0.08]], "iron_loss" => "empirical", "park_rule" => "q_lead_a_q"), "fem_parameterized_pmsm")
    @test machine isa FEMParameterizedPMSM
    @test machine.pole_pairs == 4
    @test machine.iron_loss == :empirical
    @test machine.park_offset_rad ≈ pi / 8
    @test NuriNetwork.fem_interpolate(machine.tables[:current_slope], (1.0, deg2rad(50))) ≈ 0.03
end

include("fem_massless.jl")
include("fem_park.jl")
include("fem_iron_limits.jl")
include("fem_interpolation.jl")
