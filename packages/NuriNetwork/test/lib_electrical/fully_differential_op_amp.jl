# 작업 312d: Fully Differential Op-Amp의 매개변수 변환, 등록, Simscape 비교를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "fully_differential_op_amp_fixtures.jl"))
using .ElectricalFullyDifferentialFixtures: FD_CSV_NAMES, fd_case_system, fd_case_times, fd_errors, fd_simscape_record

@testset "312d Electrical Fully Differential Op-Amp" begin
    @testset "1. 매개변수" begin
        amplifier = FullyDifferentialOpAmp()
        # 입력 저항: R_diff/2 = 0.65 MΩ, 중간점 R_com − R_diff/2 = 0.35 MΩ (두 입력 함께 구동하면 입력마다 1.35 MΩ).
        @test amplifier.half_differential_resistance_Ohm ≈ 0.65e6
        @test amplifier.middle_resistance_Ohm ≈ 0.35e6
        # 한 입력에서 본 용량 = 2 C_diff와 중간점 용량의 직렬 = C_com.
        series_F = 1 / (1 / amplifier.input_capacitance_F + 1 / amplifier.middle_capacitance_F)
        @test series_F ≈ 2.3e-12
        @test amplifier.common_port_voltage_V == 0
        @test FullyDifferentialOpAmp(; negative_supply_V=-3).common_port_voltage_V == 1
        @test amplifier.stage.half_slew_rate_V_s ≈ 2.5e9
        @test NuriNetwork.initial_states(FullyDifferentialOpAmp(; initial_differential_output_V=1).stage) == [0.5, -0.5]
        @test_throws ArgumentError FullyDifferentialOpAmp(; common_input_resistance_Ohm=0.5e6)
        @test_throws ArgumentError FullyDifferentialOpAmp(; common_input_capacitance_F=4e-12)
        registered = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "u",
            "type" => "fully_differential_op_amp", "nodes" => ["n", "cm", "p", "op", "on"], "gain" => 500))
        @test registered.stage.gain == 500
    end

    @testset "2. 출력 제한 모드" begin
        stage = FullyDifferentialOpAmp().stage
        # 모드 비트: 1 = 출력 + 위, 2 = 출력 + 아래, 4 = 출력 − 위, 8 = 출력 − 아래.
        @test NuriNetwork.component_guards(stage) == 6
        @test all(==(0), NuriNetwork.guard_directions(stage))
    end

    @testset "3. Simscape 비교 (G2, G6)" begin
        for name in ("G2", "G6")
            path = joinpath(REPO, "benchmarks", "data", "simscape_lib_electrical_311y_$(FD_CSV_NAMES[name]).csv")
            times_s = fd_case_times(name)
            method = name == "G6" ? DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-14) :
                BDF(; relative_tolerance=1e-9, absolute_tolerance=1e-13)
            result = simulate(fd_case_system(name), method; t_end=times_s[end], n_steps=length(times_s) - 1)
            voltage, current = fd_errors(name, result.outputs["net"], fd_simscape_record(path, name))
            @test voltage <= 3e-5
            @test current <= 1e-3
        end
    end
end
