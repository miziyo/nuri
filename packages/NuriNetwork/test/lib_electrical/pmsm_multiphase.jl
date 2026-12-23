# 작업 310o: 다상·선형·dq0·단상 PMSM의 매개변수, 포트, 변환, 등록, 3상 PMSM과의 일치, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "pmsm_multiphase_fixtures.jl"))

# 3상 시험 회로망: 불평형 3상 원천 (상 a 1 Ω), 기계, 감쇠 부하. translational이면 병진 부하와 센서를 쓴다.
function pmsm_three_phase_network(machine, translational)
    network = PhysicalNetwork()
    add_component!(network, "supply", ThreePhaseVoltageSource(; line_voltage_rms_V=60, frequency_Hz=50,
        impedance=:none), "sa", "b", "c", "ground")
    add_component!(network, "current_a", CurrentSensor(), "sa", "xa")
    add_component!(network, "line_a", Resistor(; resistance_Ohm=1.0), "xa", "a")
    add_component!(network, "machine", machine, "a", "b", "c", "r", "ground", "ground")
    if translational
        add_component!(network, "load", TranslationalDamper(; damping_N_s_m=1e-3), "r", "ground")
        add_component!(network, "speed", TranslationalMotionSensor(), "r", "ground")
    else
        add_component!(network, "load", RotationalDamper(; damping_N_m_s_rad=1e-3), "r", "ground")
        add_component!(network, "speed", RotationalMotionSensor(), "r", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

@testset "310o Electrical 다상·선형·dq0·단상 PMSM" begin
    @testset "1. 매개변수와 포트" begin
        # 5상: L_d,q = L_s + M_s ± 2.5 L_m, L_0 = L_s − 4 M_s. 6상: L_d,q = L_s + 4 M_s ± 3 L_m, L_0 = L_s − 2 M_s.
        @test all(multiphase_dq_inductances(5, :self_mutual, 0, 0, 0, 2e-4, -2e-5, 2e-5) .≈ (1.7e-4, 2.7e-4, 1.2e-4))
        @test all(multiphase_dq_inductances(4, :self_mutual, 0, 0, 0, 2e-4, -2e-5, 2e-5) .≈ (1.8e-4, 2.6e-4, 1.4e-4))
        @test all(multiphase_dq_inductances(6, :self_mutual, 0, 0, 0, 2e-4, -2e-5, 2e-5) .≈ (2.2e-4, 3.4e-4, 1.6e-4))
        @test all(multiphase_dq_inductances(3, :self_mutual, 0, 0, 0, 2e-4, -2e-5, 2e-5) .≈ (1.9e-4, 2.5e-4, 1.6e-4))
        @test_throws ArgumentError multiphase_dq_inductances(5, :table, 0, 0, 0, 0, 0, 0)
        five = PMSMFivePhase()
        @test length(port_domains(five)) == 8
        @test component_states(five) == 7
        @test length(port_domains(PMSMFivePhase(; zero_sequence=:exclude))) == 7
        @test component_states(PMSMFivePhase(; zero_sequence=:exclude)) == 6
        @test component_states(PMSMFivePhase(; winding=:pentagon, zero_sequence=:exclude)) == 7
        @test length(port_domains(PMSMFivePhase(; winding=:open_end))) == 12
        @test PMSMFivePhase(; winding=:pentacle).partners == [4, 5, 1, 2, 3]
        @test PMSMFivePhase(; flux_spec=:torque_constant, torque_constant_N_m_A=0.18).flux_linkage_Wb ≈ 0.03
        @test PMSMFourPhase(; rotor_angle=:q_axis).angle_offset_rad ≈ -pi / 2
        @test length(port_domains(PMSMFourPhase(; winding=:square))) == 6
        six = PMSMSixPhase()
        @test length(port_domains(six)) == 10
        @test length(port_domains(PMSMSixPhase(; zero_sequence=:exclude))) == 8
        linear = PMLSM()
        @test port_domains(linear)[4] == MechanicalTranslational
        @test linear.pole_pairs ≈ pi / 0.03
        @test PMLSM(; flux_spec=:torque_constant).flux_linkage_Wb ≈ 3.1416 / (pi / 0.03)
        dq0 = PMSMDQ0()
        @test length(port_domains(dq0)) == 5
        @test component_states(PMSMDQ0(; zero_sequence=:exclude)) == 3
        single = PMSMSinglePhase(; flux_spec=:back_emf)
        @test single.flux_linkage_Wb ≈ 0.2
        # 312h: θ_s는 기계각이라 전기각 오프셋은 p θ_s (p = 2).
        @test single.standstill_angle_rad ≈ 2 * pi / 4
        @test PMSMSinglePhase(; flux_spec=:back_emf, mechanical_standstill_angle=false).standstill_angle_rad ≈ pi / 4
        @test_throws ArgumentError PMSMFivePhase(; winding=:delta)
        @test_throws ArgumentError PMSMFourPhase(; winding=:star)
        @test_throws ArgumentError PMSMFivePhase(; initial_currents_A=zeros(4))
        @test_throws ArgumentError PMSMSixPhase(; pole_pairs=0)
        @test_throws ArgumentError PMLSM(; pole_pitch_m=0)
        @test_throws ArgumentError PMSMSinglePhase(; standstill_angle_deg=400)
        @test_throws ArgumentError PMSMDQ0(; flux_spec=:table)
    end

    @testset "2. 변환" begin
        # 6상 z·영상 행: z 행은 dq 행과 두 묶음 합에 직교하고, P Q = I다.
        six = PMSMSixPhase()
        for row in 1:2
            @test abs(sum(six.static_columns[1:3, row])) < 1e-12
            @test abs(sum(six.static_columns[4:6, row])) < 1e-12
            @test abs(sum(six.static_columns[:, row] .* cos.(six.phase_angles_rad))) < 1e-12
        end
        @test six.static_rows * six.static_columns ≈ Matrix(1.0I, 4, 4)
        # 5상: j_d만 있으면 상 전류는 cos(θ_e − α_k) j_d, 영상만 있으면 j_0/√2다.
        five = PMSMFivePhase()
        currents = multiphase_phase_currents(five, [2.0, 0, 0, 0, 0], 0.4)
        @test currents ≈ 2 .* cos.(0.4 .- five.phase_angles_rad)
        @test multiphase_phase_currents(five, [0, 0, 0, 0, 1.0], 0.4) ≈ fill(1 / sqrt(2), 5)
    end

    @testset "3. 케이스 파일 등록" begin
        five = Dict{String, Any}("name" => "m", "type" => "pmsm_five_phase",
            "nodes" => ["a", "b", "c", "d", "e", "r", "g"], "winding" => "pentagon", "N" => 4)
        @test NuriNetwork.network_component_from_params(five).pole_pairs == 4
        four = Dict{String, Any}("name" => "m", "type" => "pmsm_four_phase",
            "nodes" => ["a", "b", "c", "d", "r", "g"], "winding" => "square", "Rs" => 0.2)
        @test NuriNetwork.network_component_from_params(four).resistance_Ohm == 0.2
        six = Dict{String, Any}("name" => "m", "type" => "pmsm_six_phase",
            "nodes" => ["a", "b", "c", "x", "y", "z", "r", "g"], "zero_sequence" => "exclude")
        @test NuriNetwork.network_component_from_params(six).neutral_ports == 0
        linear = Dict{String, Any}("name" => "m", "type" => "pmlsm", "nodes" => ["a", "b", "c", "r", "g", "n"],
            "tau" => 0.05, "M" => 3)
        @test NuriNetwork.network_component_from_params(linear).inertia_kg_m2 == 3
        dq0 = Dict{String, Any}("name" => "m", "type" => "pmsm_dq0", "nodes" => ["d", "q", "z", "r", "g"],
            "Ld" => 3e-4)
        @test NuriNetwork.network_component_from_params(dq0).d_inductance_H == 3e-4
        single = Dict{String, Any}("name" => "m", "type" => "pmsm_single_phase", "nodes" => ["p", "n", "r", "g"],
            "theta_s" => 30)
        @test NuriNetwork.network_component_from_params(single).standstill_angle_rad ≈ 2 * pi / 6
    end

    @testset "4. PMLSM (N_p = N, 질량 = J)과 3상 PMSM 일치" begin
        common = (; flux_linkage_Wb=0.1, d_inductance_H=2e-3, q_inductance_H=3e-3, zero_inductance_H=1e-3,
            resistance_Ohm=0.5)
        rotary = PMSM(; pole_pairs=2, inertia_kg_m2=0.01, damping_N_m_s_rad=1e-3, initial_speed_rad_s=50pi,
            initial_angle_rad=0.3, common...)
        linear = PMLSM(; pole_pitch_m=pi / 2, mass_kg=0.01, damping_N_s_m=1e-3, initial_velocity_m_s=50pi,
            initial_position_m=0.3, common...)
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12)
        rotary_result = simulate(pmsm_three_phase_network(rotary, false), method; t_end=0.05, n_steps=100)
        linear_result = simulate(pmsm_three_phase_network(linear, true), method; t_end=0.05, n_steps=100)
        @test linear_result.outputs["net"] ≈ rotary_result.outputs["net"] rtol = 1e-8
    end

    @testset "5. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalPMSMMultiphaseFixtures.PMSM_MULTIPHASE_CASE_NAMES
            case = ElectricalPMSMMultiphaseFixtures.PMSM_MULTIPHASE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalPMSMMultiphaseFixtures.pmsm_multiphase_reference_outputs(name, times_s)
            system = ElectricalPMSMMultiphaseFixtures.pmsm_multiphase_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][1:size(reference, 1), :]
            @test ElectricalPMSMMultiphaseFixtures.pmsm_multiphase_relative_error(outputs, reference) <= 1e-8
        end
    end
end
