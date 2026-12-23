# 작업 310w: Transmission Line (Three-Phase)의 매개변수, 부품 배치, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "transmission_line_three_phase_fixtures.jl"))

@testset "310w Electrical Transmission Line (Three-Phase)" begin
    @testset "1. 정상·영상 값 변환" begin
        values = transmission_line_sequence_to_physical(0.01, 0.04, 0.4, 0.7, 1.0, 0.1)
        # 문서 기본 정상·영상 값의 물리 값.
        @test values[1] ≈ 0.02
        @test values[2] ≈ 0.01
        @test values[3] ≈ 0.5
        @test values[4] ≈ 0.1
        @test values[5] ≈ 0.3
        @test values[6] ≈ 0.1
    end

    @testset "2. 매개변수와 부품 배치" begin
        line = TransmissionLineThreePhase(; length_km=10, segments=2)
        # 구간 5 km: L = 0.5 mH/km × 5, 대지 C = 0.1 µF/km × 5, 누설 G = 1e-6/2.
        inductance = inv(reshape(line.series.inverse_inductance_1_H, 3, 3))
        @test inductance[1, 1] ≈ 2.5e-3
        @test inductance[1, 2] ≈ 0.5e-3
        @test line.series.resistance_Ohm[1] ≈ 0.1
        @test line.line_ground_F ≈ 0.5e-6
        @test line.line_line_F ≈ 1.5e-6
        @test line.capacitor_resistance_Ohm ≈ 0.5e-6
        # 312h 기본: 마디마다 용량 행렬 하나와 공유 기생 저항 (끝 R_p/N, 가운데 2R_p/N).
        shared = NuriNetwork.composite_parts(line)
        @test length(shared) == 2 + 3
        shunt_names = [part[1] for part in shared]
        end_shunt = shared[findfirst(==("shunt_0"), shunt_names)][2]
        @test inv(end_shunt.inverse_capacitance)[1, 1] ≈ 0.5 * (0.5e-6 + 2 * 1.5e-6)
        @test inv(end_shunt.inverse_capacitance)[1, 2] ≈ -0.5 * 1.5e-6
        @test end_shunt.conductance_S ≈ 1 / 0.5e-6
        @test shared[findfirst(==("shunt_1"), shunt_names)][2].conductance_S ≈ 1 / 1e-6
        # 예전 방식: 직렬 2 + 마디 3개 × (대지 3 + 선간 3).
        parts = NuriNetwork.composite_parts(TransmissionLineThreePhase(; length_km=10, segments=2,
            shared_parasitic_resistance=false))
        @test length(parts) == 2 + 3 * 6
        names = [part[1] for part in parts]
        ground = parts[findfirst(==("ground_capacitor_0_1"), names)]
        @test ground[2].capacitance_F ≈ 0.25e-6
        @test ground[3] == (1, 7)
        middle = parts[findfirst(==("ground_capacitor_1_2"), names)]
        @test middle[2].capacitance_F ≈ 0.5e-6
        @test middle[3] == ("node_1_2", 7)
        far = parts[findfirst(==("line_capacitor_2_31"), names)]
        @test far[2].capacitance_F ≈ 0.75e-6
        @test far[3] == (6, 4)
        @test parts[findfirst(==("ground_capacitor_2_3"), names)][3] == (6, 8)
        @test_throws ArgumentError TransmissionLineThreePhase(; parameterization=:bad)
        @test_throws ArgumentError TransmissionLineThreePhase(; mutual_inductance_mH_km=0.6)
        @test_throws ArgumentError TransmissionLineThreePhase(; parameterization=:sequence, zero_inductance_mH_km=0.3)
        @test_throws ArgumentError TransmissionLineThreePhase(; segments=0)
    end

    @testset "3. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "line", "type" => "transmission_line_three_phase",
            "nodes" => ["a1", "b1", "c1", "a2", "b2", "c2", "g1", "g2"], "parameterization" => "sequence",
            "segments" => 2)
        line = NuriNetwork.network_component_from_params(params)
        @test line.segments == 2
        # 정상·영상 기본값의 물리 L 0.5 mH/km, 구간 0.5 km.
        @test inv(reshape(line.series.inverse_inductance_1_H, 3, 3))[1, 1] ≈ 0.25e-3
    end

    @testset "4. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalTransmissionLineThreePhaseFixtures.LINE_CASE_NAMES
            case = ElectricalTransmissionLineThreePhaseFixtures.LINE_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalTransmissionLineThreePhaseFixtures.line_reference_outputs(name, times_s)
            system = ElectricalTransmissionLineThreePhaseFixtures.line_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            # 312h: 마디 용량 행렬 (공유 기생 저항)은 적분 오차가 1.2e-9까지 난다 (벤치마크와 같은 이유).
            @test ElectricalTransmissionLineThreePhaseFixtures.line_relative_error(result.outputs["net"], reference) <=
                3e-9
        end
    end

    @testset "5. 기본 기생 값 (BDF)" begin
        # 기본 용량 직렬 R 1e-6 Ω은 시간 상수가 매우 짧아 BDF로 푼다. 원천 직렬 L이 있으면 시작이 매끄럽다.
        network = PhysicalNetwork()
        add_component!(network, "source", ThreePhaseVoltageSource(; line_voltage_rms_V=11e3, frequency_Hz=50,
            impedance=:series_rl, resistance_Ohm=0.5, inductance_H=0.01), "a1", "b1", "c1", "ground")
        add_component!(network, "line", TransmissionLineThreePhase(; length_km=20, segments=2), "a1", "b1", "c1",
            "a2", "b2", "c2", "ground", "ground")
        for phase in ("a", "b", "c")
            add_component!(network, "load_$phase", Resistor(; resistance_Ohm=100), "$(phase)2", "ground")
        end
        add_component!(network, "voltage", VoltageSensor(), "a2", "ground")
        system = BlockSystem()
        add_block!(system, "net", NetworkBlock(network))
        result = simulate(system, BDF(; relative_tolerance=1e-8, absolute_tolerance=1e-10); t_end=0.02, n_steps=20)
        @test all(isfinite, result.outputs["net"])
        # 선로 강하가 작아 끝 2 a상 첨두는 원천 첨두 (8981 V)에 가깝다.
        @test 0.9 * sqrt(2 / 3) * 11e3 < maximum(abs, result.outputs["net"]) < 1.05 * sqrt(2 / 3) * 11e3
    end
end
