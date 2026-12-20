# 502l 편조 기하의 미분, 탄성 평형, 물리 체적 한계와 기체의 단열 압축을 별도로 확인한다.
@testset "502l 공압 인공근육" begin
    @test_throws ArgumentError AirMuscleActuatorG(; initial_length_m=0)
    @test_throws ArgumentError AirMuscleActuatorG(; initial_length_m=0.65)
    @test_throws ArgumentError AirMuscleActuatorG(; turns=0)
    @test_throws ArgumentError AirMuscleActuatorG(; stretch=:other)
    @test_throws ArgumentError AirMuscleActuatorG(; braids=1.5)
    @test_throws ArgumentError AirMuscleActuatorG(; strands_per_braid=true)
    @test_throws ArgumentError AirMuscleActuatorG(; modulus_Pa=-1)
    @test_throws ArgumentError AirMuscleActuatorG(; strand_diameter_m=0)
    @test_throws ArgumentError AirMuscleActuatorG(; thickness_m=-1)
    @test_throws ArgumentError AirMuscleActuatorG(; port_area_m2=0)
    @test_throws ArgumentError AirMuscleActuatorG(; environment_spec=:other)
    @test_throws ArgumentError AirMuscleActuatorG(; stiffness_N_m=-1)
    @test_throws ArgumentError AirMuscleActuatorG(; damping_N_s_m=-1)
    # 네 형상의 기준 체적 위·아래를 R2026a와 같은 위치에서 확인한다.
    for (braid, turns) in ((0.65, 4.7), (0.40, 3.1), (0.65, 7.8), (0.23, 1.9))
        bad = braid * cosd(6.034971)
        good = braid * cosd(6.0350319)
        @test_throws DomainError AirMuscleActuatorG(; braid_length_m=braid, turns, initial_length_m=bad)
        @test AirMuscleActuatorG(; braid_length_m=braid, turns, initial_length_m=good) isa AirMuscleActuatorG
    end
    for stretch in (:elastic, :inelastic), length_m in (0.41, 0.52, 0.59)
        muscle = AirMuscleActuatorG(; initial_length_m=length_m, stretch, initial_pressure_Pa=4e5,
            initial_temperature_K=305)
        chamber = muscle.chamber
        @test muscle.stop.upper_bound ≈ 0.65 * cosd(20)
        @test muscle.stop.lower_bound ≈ 0.65 / sqrt(3)
        @test initial_states(chamber) == [4e5, 305.0, length_m]
        braid = chamber.braid
        for gauge in (0.0, 25000.0, 298675.0)
            geometry = NuriNetwork.muscle_geometry(chamber, length_m, 101325 + gauge)
            loaded = geometry.loaded
            @test loaded^2 ≈ length_m^2 + (π * braid.turns * geometry.diameter)^2
            @test geometry.volume ≈ π * geometry.diameter^2 * length_m / 4
            if stretch == :elastic && gauge > 0
                # 원래 신장식의 잔차. 닫힌식으로 계산한 지름을 식의 오른쪽에 다시 넣는다.
                factor = (π * braid.turns * braid.strand_diameter_m)^2 * braid.strands * braid.modulus_Pa /
                    (gauge * braid.length_m * length_m)
                base = (factor * braid.length_m + sqrt((factor * braid.length_m)^2 +
                    12 * length_m^2 * (factor + 1))) / (2 * (factor + 1))
                extension = 2 * braid.turns * gauge * geometry.diameter^2 / (braid.modulus_Pa * braid.strand_diameter_m)
                @test loaded ≈ base + extension rtol=1e-13
            else
                @test loaded == braid.length_m
            end
            # 현재 편조 길이를 고정한 원기둥 체적 미분이다.
            volume(x) = x * (loaded^2 - x^2) / (4π * braid.turns^2)
            step = 1e-6
            @test geometry.gain ≈ (volume(length_m + step) - volume(length_m - step)) / (2 * step) rtol=1e-8
            if stretch === :inelastic
                # 장력은 안쪽 반지름에서 구한 유효 체적의 가상 일과 같다.
                radius(x) = sqrt(loaded^2 - x^2) / (2π * braid.turns) - braid.thickness_m
                effective(x) = π * radius(x)^2 * x
                tension = -gauge * (effective(length_m + step) - effective(length_m - step)) / (2 * step)
                @test geometry.tension ≈ tension rtol=1e-8
            end
        end
        @test NuriNetwork.muscle_geometry(chamber, length_m, 90000).tension == 0
        geometry = NuriNetwork.muscle_geometry(chamber, length_m, 4e5)
        gas = chamber.converter.gas
        gamma = gas.model.specific_heat_J_kgK / gas.model.specific_heat_volume_J_kgK
        view = LocalView([1, 2, 3, 4, 5], 6:9, 1:3, 1:0, 1:0, 1:0)
        for speed in (-0.04, 0.0, 0.04)
            values = [4e5, 305.0, speed, 0.0, 305.0, 0.0, 0.0, 305.0, 0.0]
            point = NetworkPoint(values, initial_states(chamber), Float64[], 0.0)
            rates = zeros(3)
            state_derivatives!(rates, chamber, view, point, nothing)
            ratio = geometry.gain * speed / geometry.volume
            @test rates[1] ≈ -gamma * 4e5 * ratio
            @test rates[2] ≈ -(gamma - 1) * 305 * ratio
            @test rates[3] == speed
        end
    end
    net = PhysicalNetwork()
    add_component!(net, "actuator", AirMuscleActuatorG(), "a", "rod", "ground", "h")
    @test length(net.components) == 2
    @test net.connections[1][3:4] == net.connections[2]
    @test net.connections[1][end] == net.nodes["h"]
end
