# 작업 313b: Rotating Air Gap, Magnetic Rotor를 PC Simscape 기록 (docs/problems/312z-pc-probe.md 6~7절)에 비교한다.
# 전체 5사례는 benchmarks/lib_electrical/bench_air_gap.jl.

include(joinpath(REPO, "benchmarks", "lib_electrical", "air_gap_fixtures.jl"))

# 부품 잔차와 야코비안을 절점 값 z, 각 θ에서 계산한다 (내부 미지수 없음, 상태 1개).
function air_gap_residual(component, z, angle_rad)
    node_count = length(z)
    view = NuriNetwork.LocalView(collect(1:node_count), 1:0, 1:1, 1:0, 1:0, 1:0)
    residual = zeros(node_count)
    jacobian = zeros(node_count, node_count)
    NuriNetwork.evaluate!(residual, jacobian, component, view, NuriNetwork.NetworkPoint(z, [angle_rad], Float64[], 0.0), 0)
    return residual, jacobian
end

# 야코비안을 앞쪽 차분과 비교한다.
function air_gap_jacobian_matches(component, z, angle_rad)
    residual, jacobian = air_gap_residual(component, z, angle_rad)
    matches = true
    for j in eachindex(z)
        step = 1e-4
        shifted = copy(z)
        shifted[j] += step
        difference = (air_gap_residual(component, shifted, angle_rad)[1] .- residual) ./ step
        matches = matches && isapprox(difference, jacobian[:, j]; rtol=1e-6, atol=1e-12)
    end
    return matches
end

# 자유 관성 (C 축)과 일정 기자력: ½Jω² − W'(θ, F)가 보존되어야 한다.
function air_gap_free_rotor(component, mmf_A, inertia_kg_m2, speed_rad_s, stop_s)
    network = PhysicalNetwork()
    system = BlockSystem()
    add_component!(network, "mmf", MMFSource(; mmf_A), "north", "ground")
    add_component!(network, "gap", component, "ground", "shaft", "north", "ground")
    add_component!(network, "load", Inertia(; inertia_kg_m2, initial_velocity_rad_s=speed_rad_s), "shaft")
    add_component!(network, "sensor", RotationalMotionSensor(), "shaft", "ground")
    add_block!(system, "net", NetworkBlock(network))
    solver = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
    return simulate(system, solver; t_end=stop_s, n_steps=400).outputs["net"]
end

@testset "313b Rotating Air Gap" begin
    solver = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11)

    @testset "1. 매개변수" begin
        gap = RotatingAirGap()
        geometry = gap.geometry
        # 기본값: A = 2π·0.065·0.05/9, P = μ₀ A/(g + l_m/μ_r).
        area_m2 = 2pi * 0.065 * 0.05 / 9
        @test geometry.permeance_H ≈ 4pi * 1e-7 * area_m2 / (1e-3 + 5e-3 / 1.05) rtol = 1e-12
        # 기록 mg_gap0의 t = 0 자속 −Φ.
        @test geometry.magnet_flux_Wb ≈ 4.23223166584e-4 rtol = 1e-10
        @test NuriNetwork.component_outputs(gap) == 0
        @test NuriNetwork.component_outputs(RotatingAirGap(; instrumented=true)) == 4
        @test length(NuriNetwork.port_domains(gap)) == 4
        @test NuriNetwork.initial_states(RotatingAirGap(; initial_angle_rad=0.3)) == [0.3]
        @test_throws ArgumentError RotatingAirGap(; rotor_pole_pairs=0)
        @test_throws ArgumentError RotatingAirGap(; stator_teeth=2.5)
        @test_throws ArgumentError RotatingAirGap(; tooth_number=10)
        @test_throws ArgumentError RotatingAirGap(; air_gap_m=0)
        @test_throws ArgumentError RotatingAirGap(; relative_permeability=-1)
    end

    @testset "2. 야코비안 (차분 비교)" begin
        gap = RotatingAirGap(; tooth_number=2)
        for angle_rad in (0.0, 0.37, -1.2)
            @test air_gap_jacobian_matches(gap, [0.4, -1.1, 730.0, -120.0], angle_rad)
        end
    end

    @testset "3. 토크·자속 = 공동 에너지의 미분" begin
        for gap in (RotatingAirGap(), RotatingAirGap(; ElectricalAirGapFixtures.OTHER..., tooth_number=4))
            geometry = gap.geometry
            tooth = gap.tooth_number
            for (angle_rad, mmf_A) in ((0.1, 800.0), (-0.7, -300.0), (2.0, 0.0))
                flux_Wb, torque_N_m, _ = NuriNetwork.air_gap_tooth(geometry, angle_rad, mmf_A, tooth)
                step_rad = 1e-6
                step_A = 1e-3
                coenergy(angle, mmf) = NuriNetwork.air_gap_coenergy(geometry, angle, mmf, tooth)
                torque_difference = (coenergy(angle_rad + step_rad, mmf_A) - coenergy(angle_rad - step_rad, mmf_A)) /
                                    (2step_rad)
                flux_difference = (coenergy(angle_rad, mmf_A + step_A) - coenergy(angle_rad, mmf_A - step_A)) / (2step_A)
                @test torque_difference ≈ torque_N_m atol = 1e-7
                @test flux_difference ≈ flux_Wb atol = 1e-12
            end
        end
    end

    @testset "4. 자유 회전자의 에너지 보존 (토크 부호)" begin
        gap = RotatingAirGap(; instrumented=true)
        inertia_kg_m2 = 1e-3
        mmf_A = 500.0
        values = air_gap_free_rotor(gap, mmf_A, inertia_kg_m2, 5.0, 0.5)
        # 출력: (F, φ, T, θ [deg]), 감지기 (ω, θ).
        speeds_rad_s = values[5, :]
        angles_rad = deg2rad.(values[4, :])
        @test angles_rad ≈ values[6, :] atol = 1e-9
        energies_J = 0.5 .* inertia_kg_m2 .* speeds_rad_s .^ 2 .-
                     [NuriNetwork.air_gap_coenergy(gap.geometry, angle, mmf_A, 1) for angle in angles_rad]
        # 속도가 실제로 크게 바뀌는지 (토크가 축에 걸리는지) 본다.
        @test maximum(speeds_rad_s) - minimum(speeds_rad_s) > 1
        @test maximum(abs, energies_J .- energies_J[1]) <= 1e-6
    end

    @testset "5. Simscape 기록: $name" for name in ("mg_gap1000", "mg_slot3", "mg_other")
        errors = ElectricalAirGapFixtures.air_gap_errors(name, solver)[1]
        @test errors["flux_Wb"] <= 1e-14
        @test errors["torque_Nm"] <= 1e-10
        @test errors["angle_deg"] <= 1e-9
        @test errors["mmf_A"] <= 1e-9
    end
end

@testset "313b Rotating Air Gap case file keys" begin
    gap = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "gap", "type" => "rotating_air_gap",
        "nodes" => ["r", "c", "n", "s"], "rotor_pole_pairs" => 4, "stator_teeth" => 6, "tooth_number" => 3,
        "instrumented" => true), "rotating_air_gap")
    @test gap isa RotatingAirGap
    @test gap.geometry.rotor_pole_pairs == 4
    @test gap.tooth_number == 3
    @test gap.instrumented
end

@testset "313b Magnetic Rotor" begin
    solver = BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-11)

    @testset "1. 매개변수" begin
        rotor = MagneticRotor()
        @test rotor.geometry.magnet_flux_Wb ≈ RotatingAirGap().geometry.magnet_flux_Wb
        @test length(NuriNetwork.port_domains(rotor)) == 2 + 2 * 9
        @test length(NuriNetwork.port_domains(MagneticRotor(; stator_teeth=6, rotor_pole_pairs=4))) == 2 + 2 * 6
        @test NuriNetwork.component_outputs(rotor) == 0
        @test NuriNetwork.component_outputs(MagneticRotor(; instrumented=true)) == 3 * 9 + 1
        @test_throws ArgumentError MagneticRotor(; stator_teeth=0)
        @test_throws ArgumentError MagneticRotor(; magnet_thickness_m=-1)
    end

    @testset "2. 야코비안 (차분 비교)" begin
        rotor = MagneticRotor(; stator_teeth=6, rotor_pole_pairs=4)
        z = [0.3, -0.8, 100.0, -40.0, 250.0, 7.0, -300.0, 55.0, 3.0, -2.0, 10.0, 0.0, -9.0, 4.0]
        @test air_gap_jacobian_matches(rotor, z, 0.21)
    end

    @testset "3. 치마다 Rotating Air Gap을 단 것과 같다" begin
        rotor = MagneticRotor()
        node_count = 2 + 2 * 9
        z = [0.1 * n * (-1)^n for n in 1:node_count] .* 37
        angle_rad = 0.44
        rotor_residual, rotor_jacobian = air_gap_residual(rotor, z, angle_rad)
        sum_residual = zeros(node_count)
        sum_jacobian = zeros(node_count, node_count)
        for n in 1:9
            view = NuriNetwork.LocalView([1, 2, 2 + n, 11 + n], 1:0, 1:1, 1:0, 1:0, 1:0)
            NuriNetwork.evaluate!(sum_residual, sum_jacobian, RotatingAirGap(; tooth_number=n), view,
                NuriNetwork.NetworkPoint(z, [angle_rad], Float64[], 0.0), 0)
        end
        @test rotor_residual ≈ sum_residual rtol = 1e-14
        @test rotor_jacobian ≈ sum_jacobian rtol = 1e-14
        # 기자력이 0이면 코깅 토크 K_c sin 2α_n의 합은 N_s = 9개 치에서 0이다.
        zero_residual, _ = air_gap_residual(rotor, zeros(node_count), angle_rad)
        @test abs(zero_residual[2]) <= 1e-12
    end

    @testset "4. Simscape 기록: mg_rotor" begin
        errors, values, _ = ElectricalAirGapFixtures.air_gap_errors("mg_rotor", solver)
        for column in keys(errors)
            if startswith(column, "flux")
                @test errors[column] <= 1e-14
            elseif startswith(column, "torque")
                @test errors[column] <= 1e-10
            else
                @test errors[column] <= 1e-9
            end
        end
        # 치마다 같은 자기 저항이면 토크의 합은 0이다 (PC 측정 7절).
        total_torque_N_m = vec(sum(values[3:3:27, :]; dims=1))
        @test maximum(abs, total_torque_N_m) <= 1e-10
    end
end

@testset "313b Magnetic Rotor case file keys" begin
    rotor = NuriNetwork.lane_component_from_params(Dict{String, Any}("name" => "rotor", "type" => "magnetic_rotor",
        "nodes" => vcat(["r", "c"], ["n$n" for n in 1:6], ["s$n" for n in 1:6]), "stator_teeth" => 6,
        "rotor_pole_pairs" => 4, "initial_angle_rad" => 0.2), "magnetic_rotor")
    @test rotor isa MagneticRotor
    @test rotor.geometry.stator_teeth == 6
    @test rotor.initial_angle_rad == 0.2
end
