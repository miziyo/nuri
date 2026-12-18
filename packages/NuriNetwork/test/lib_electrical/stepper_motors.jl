# 작업 310d: Stepper Motor, Unipolar Stepper Motor의 매개변수, 포트, 검사, 등록, 기준해를 검증한다.

include(joinpath(REPO, "benchmarks", "lib_electrical", "stepper_motors_fixtures.jl"))

@testset "310d Electrical Stepper Motor" begin
    @testset "1. 매개변수와 포트" begin
        motor = StepperMotor()
        # N_r = (π/2)/(1.8°) = 50, R_m = ∞이면 철손 컨덕턴스 0.
        @test motor.teeth ≈ 50
        @test motor.magnetizing_conductance_S == 0
        @test StepperMotor(; magnetizing_resistance_Ohm=200).magnetizing_conductance_S ≈ 0.005
        @test length(port_domains(motor)) == 6
        @test component_states(motor) == 4
        unipolar = UnipolarStepperMotor(; initial_angle_rad=0.1)
        @test length(port_domains(unipolar)) == 8
        @test initial_states(unipolar) == [0, 0, 0, 0, 0, 0.1]
        @test_throws ArgumentError UnipolarStepperMotor(; coupling=0.5)
        @test_throws ArgumentError StepperMotor(; step_angle_deg=0)
        @test_throws ArgumentError StepperMotor(; detent_torque_N_m=-1)
    end

    @testset "2. 케이스 파일 등록" begin
        params = Dict{String, Any}("name" => "m", "type" => "stepper_motor", "nodes" => ["a", "b", "c", "d", "g", "r"],
            "step_angle" => 0.9, "Td" => 0.1)
        component = NuriNetwork.network_component_from_params(params)
        @test component.teeth ≈ 100
        @test component.detent_torque_N_m == 0.1
        unipolar = Dict{String, Any}("name" => "u", "type" => "unipolar_stepper_motor",
            "nodes" => [string(k) for k in 1:8], "R" => 1.2)
        @test NuriNetwork.network_component_from_params(unipolar).resistance_Ohm == 1.2
    end

    @testset "3. 기준해 비교 (DOPRI5)" begin
        for name in ElectricalStepperMotorsFixtures.STEPPER_CASE_NAMES
            case = ElectricalStepperMotorsFixtures.STEPPER_CASES[name]
            times_s = collect(range(0.0, case.stop_s; length=case.steps + 1))
            reference = ElectricalStepperMotorsFixtures.stepper_reference_outputs(name, times_s)
            system = ElectricalStepperMotorsFixtures.stepper_case_system(name)
            result = simulate(system, DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-12);
                t_end=case.stop_s, n_steps=case.steps)
            outputs = result.outputs["net"][ElectricalStepperMotorsFixtures.stepper_output_rows(name), :]
            @test ElectricalStepperMotorsFixtures.stepper_relative_error(outputs, reference) <= 1e-8
        end
    end
end
