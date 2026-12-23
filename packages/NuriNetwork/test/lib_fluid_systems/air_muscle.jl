# 작업 502i: Air Muscle Actuator (G)의 부피·힘 식, 정지 장치, 매개변수 검사, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "air_muscle_fixtures.jl"))
using .AirMuscleFixtures

@testset "502i. Air Muscle Actuator (G)" begin
    @testset "1. 부피와 힘 식 (PC가 Simscape에 강제로 준 점)" begin
        # L = 0.48 m, p = 0.4 MPa (환경 101325 Pa)에서 V = 3.321720007e-4 m³, F = 284.4159324 N.
        volume, slope = air_muscle_geometry(0.65, 4.7, 0.48)
        @test isapprox(volume, 3.321720007e-4; rtol=1e-9)
        step = 1e-6
        upper, _ = air_muscle_geometry(0.65, 4.7, 0.48 + step)
        lower, _ = air_muscle_geometry(0.65, 4.7, 0.48 - step)
        @test isapprox(slope, (upper - lower) / (2 * step); rtol=1e-8)
        factor = air_muscle_force_factor(0.65, 4.7, 7.5e-4, 0.48)
        @test isapprox((4e5 - 101325) * factor, 284.4159324; rtol=1e-9)
        # 가장 짧은 길이 l*/√3 아래에서는 힘이 0이다.
        @test air_muscle_force_factor(0.65, 4.7, 7.5e-4, 0.65 / sqrt(3) - 1e-6) == 0.0
        @test air_muscle_force_factor(0.65, 4.7, 7.5e-4, 0.65 / sqrt(3) + 1e-6) > 0.0
    end
    @testset "2. 정지 장치" begin
        muscle = AirMuscleActuatorG()
        @test NuriNetwork.air_muscle_stop_force(muscle, 0.5, 1.0) == (0.0, 0.0)
        longest = 0.65 * cosd(20)
        force, slope = NuriNetwork.air_muscle_stop_force(muscle, longest + 1e-3, 0.1)
        @test isapprox(force, 1e6 * 1e-3 + 1e4 * 0.1; rtol=1e-12)
        @test slope == 1e4
        shortest = 0.65 / sqrt(3)
        force, _ = NuriNetwork.air_muscle_stop_force(muscle, shortest - 1e-3, 0.0)
        @test isapprox(force, -1e3; rtol=1e-9)
        @test_throws NuriNetwork.NuriCore.ConvergenceError NuriNetwork.check_air_muscle_state(muscle, -1.0, 293.15, 0.5)
        @test_throws NuriNetwork.NuriCore.ConvergenceError NuriNetwork.check_air_muscle_state(muscle, 1e5, 293.15, 0.65)
    end
    @testset "3. 매개변수 검사" begin
        @test_throws ArgumentError AirMuscleActuatorG(; braid_length_m=0)
        @test_throws ArgumentError AirMuscleActuatorG(; turn_count=0)
        @test_throws ArgumentError AirMuscleActuatorG(; thickness_m=0)
        @test_throws ArgumentError AirMuscleActuatorG(; initial_length_m=0.3)
        @test_throws ArgumentError AirMuscleActuatorG(; initial_length_m=0.65)
        @test_throws ArgumentError AirMuscleActuatorG(; area_A_m2=0)
        @test_throws ArgumentError AirMuscleActuatorG(; initial_pressure_Pa=0)
        muscle = AirMuscleActuatorG(; environment_spec=:specified, environment_pressure_Pa=2e5)
        @test muscle.used_environment_pressure_Pa == 2e5
        @test AirMuscleActuatorG().used_environment_pressure_Pa == 101325
        @test NuriNetwork.initial_states(AirMuscleActuatorG(; initial_pressure_Pa=3e5)) == [3e5, 293.15, 0.575]
    end
    @testset "4. 기준해 대조 (닫힌 근육, 정지 장치 접촉)" begin
        method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in AIR_MUSCLE_MODELS
            result = simulate(build_air_muscle_system(name), method; t_end=AIR_MUSCLE_END_S, n_steps=AIR_MUSCLE_STEPS)
            reference = air_muscle_reference(name)
            @test air_muscle_relative_error(result.outputs["net"], reference.outputs) < 2e-8
        end
    end
end
