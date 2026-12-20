# 502r 설치 방향과 표시 기준은 독립이다. 두 압력실이 같은 행정을 나누는지 검사한다.
using NuriNetwork: initial_states, composite_parts, composite_port_domains

@testset "502r 유압과 기체 복동 작동기" begin
    @test_throws ArgumentError DoubleActingActuatorHG(; piston_measurement=:from_b)
    @test_throws ArgumentError DoubleActingActuatorHG(; initial_distance_m=-0.01, orientation=:negative)
    @test_throws ArgumentError DoubleActingActuatorHG(; initial_distance_m=0.11)
    @test_throws ArgumentError DoubleActingActuatorHG(; piston_area_a_m2=0)
    @test_throws ArgumentError DoubleActingActuatorHG(; piston_area_b_m2=0)
    @test_throws ArgumentError DoubleActingActuatorHG(; gas_port_area_m2=0)
    @test_throws ArgumentError DoubleActingActuatorHG(; dead_volume_b_m3=0)
    @test_throws ArgumentError DoubleActingActuatorHG(; initial_temperature_b_K=0)
    @test_throws ArgumentError DoubleActingActuatorHG(; environment_spec=:specified, environment_pressure_Pa=-1)
    vacuum = DoubleActingActuatorHG(; environment_spec=:specified, environment_pressure_Pa=0)
    @test vacuum.gas.used_environment_pressure_Pa == 0
    @test_throws ArgumentError DoubleActingActuatorHG(; stiffness_N_m=NaN)
    @test_throws ArgumentError DoubleActingActuatorHG(; stiffness_N_m=0)
    @test !DoubleActingActuatorHG().liquid.compressibility
    for (orientation, direction) in ((:positive, 1.0), (:negative, -1.0))
        for measurement in (:from_a, :from_zero), distance in (0.0, 0.037, 0.1)
            part = DoubleActingActuatorHG(; orientation, piston_measurement=measurement,
                initial_distance_m=distance, piston_area_a_m2=0.006, piston_area_b_m2=0.007,
                initial_pressure_a_Pa=2e6, initial_pressure_b_Pa=6e5, initial_temperature_b_K=300,
                compressibility=true, environment_spec=:specified, environment_pressure_Pa=1.5e5)
            @test length(composite_port_domains(part)) == 6
            pieces = composite_parts(part)
            @test length(pieces) == 4
            @test pieces[1][3] == (1, 4, 5)
            @test pieces[2][3] == (2, 3, 4, 5, 6)
            @test part.liquid.orientation == direction
            @test part.gas.gain == -direction * 0.007
            @test initial_states(part.liquid) ≈ [2e6, distance]
            @test initial_states(part.gas) ≈ [6e5, 300, direction * (distance - 0.1)]
            @test part.gas.used_environment_pressure_Pa == 1.5e5
            @test part.stop.initial_position ≈ direction * distance
            @test part.liquid.initial_displacement + abs(part.gas.initial_displacement) ≈ 0.1
            start = measurement === :from_a ? direction * distance : 0.0
            @test initial_states(pieces[4][2]) ≈ [start]
        end
    end
end
