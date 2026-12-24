# 압축성을 끈 열액체 관과 기계 변환기의 열용량, 정상 상태, 질량 보존, 야코비안을 검증한다.
# thermal_liquid_pipe.jl의 pipe_jacobian_mismatch_count를 쓴다.

import NuriNetwork: fixed_density_rates, IncompressiblePipeTL, IncompressibleMechanicalConverterTL
import NuriNetwork: tl_density, tl_internal_energy

@testset "압축성을 끈 열액체 관과 변환기" begin
    fluid = DEFAULT_THERMAL_LIQUID
    accurate = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-12)

    @testset "1. 열용량 = 명목 질량 × 정적 비열" begin
        for (pressure_Pa, temperature_K) in ((101325.0, 300.0), (5e6, 330.0))
            density = tl_density(fluid, temperature_K, pressure_Pa).value
            bulk_modulus = tl_bulk_modulus(fluid, temperature_K, pressure_Pa).value
            expansion = tl_expansion(fluid, temperature_K, pressure_Pa).value
            specific_heat = tl_specific_heat(fluid, temperature_K, pressure_Pa).value
            pressure_rate, temperature_rate = fixed_density_rates(fluid, 0.02, 998.0, pressure_Pa, temperature_K, 1e4)
            # c_v = c_p − T α² β/ρ.
            constant_volume_heat = specific_heat - temperature_K * expansion^2 * bulk_modulus / density
            @test temperature_rate ≈ 1e4 / (998.0 * 0.02 * constant_volume_heat) rtol = 1e-12
            @test pressure_rate ≈ expansion * bulk_modulus * temperature_rate rtol = 1e-12
        end
    end

    @testset "2. 관의 정상 상태는 압축성을 켠 관과 같다" begin
        function steady_pipe(compressible)
            network = PhysicalNetwork()
            add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
                reservoir_temperature_K=340), "a")
            add_component!(network, "pipe", PipeTL(; length_m=2, area_m2=1e-4, hydraulic_diameter_m=0.0113,
                dynamic_compressibility=compressible, initial_temperature_K=300), "a", "b", "h")
            add_component!(network, "outlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=1.5e5,
                reservoir_temperature_K=300), "b")
            add_component!(network, "wall", TemperatureSource(; temperature_K=310), "h")
            add_component!(network, "temperature", PressureTemperatureSensorTL(; temperature=true), "b")
            block = NetworkBlock(network)
            system = BlockSystem()
            add_block!(system, "net", block)
            return simulate(system, accurate; t_end=60.0, n_steps=2).outputs["net"][:, end]
        end
        @test steady_pipe(false) ≈ steady_pipe(true) rtol = 1e-6
    end

    @testset "3. 변환기의 질량 유량과 힘" begin
        network = PhysicalNetwork()
        add_component!(network, "tank", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=4e5,
            reservoir_temperature_K=300), "a")
        add_component!(network, "flow", FlowRateSensorTL(), "a", "b")
        add_component!(network, "converter", TranslationalMechanicalConverterTL(; interface_area_m2=1e-3,
            dead_volume_m3=2e-5, dynamic_compressibility=false, nominal_pressure_Pa=2e5, nominal_temperature_K=310,
            initial_temperature_K=300), "b", "m", "ground", "h")
        add_component!(network, "drive", ControlledVelocitySource(), "m", "ground")
        system = BlockSystem()
        add_block!(system, "speed", Constant(0.02))
        add_block!(system, "net", NetworkBlock(network))
        connect!(system, ("speed", 1), ("net", 1))
        result = simulate(system, accurate; t_end=1.0, n_steps=4)
        mass_flow_kg_s = result.outputs["net"][1, :]
        @test all(isapprox.(mass_flow_kg_s, tl_density(fluid, 310, 2e5).value * 1e-3 * 0.02; rtol=1e-9))
    end

    @testset "4. 해석 야코비안" begin
        network = PhysicalNetwork()
        add_component!(network, "inlet", ReservoirTL(; pressure_spec=:specified, reservoir_pressure_Pa=3e5,
            reservoir_temperature_K=340), "a")
        add_component!(network, "pipe", PipeTL(; length_m=2, area_m2=1e-4, hydraulic_diameter_m=0.0113,
            dynamic_compressibility=false), "a", "b", "h")
        add_component!(network, "wall", TemperatureSource(; temperature_K=310), "h")
        add_component!(network, "converter", TranslationalMechanicalConverterTL(; interface_area_m2=1e-3,
            dead_volume_m3=2e-5, dynamic_compressibility=false), "b", "m", "ground", "hc")
        add_component!(network, "damper", TranslationalDamper(; damping_N_s_m=300), "m", "ground")
        @test pipe_jacobian_mismatch_count(network, Float64[], 1e-3) == 0
    end

    @testset "5. 매개변수" begin
        @test PipeTL(; dynamic_compressibility=false) isa IncompressiblePipeTL
        @test RotationalMechanicalConverterTL(; dynamic_compressibility=false) isa IncompressibleMechanicalConverterTL
        @test_throws ArgumentError PipeTL(; dynamic_compressibility=false, fluid_inertia=true)
        @test_throws ArgumentError PipeTL(; dynamic_compressibility=false, nominal_pressure_Pa=0)
        # 명목 압력이 표의 최소 압력보다 낮으면 망을 만들 때 거부한다.
        network = PhysicalNetwork()
        add_component!(network, "pipe", PipeTL(; dynamic_compressibility=false, nominal_pressure_Pa=100), "a", "b", "h")
        @test_throws ArgumentError NetworkBlock(network)
    end
end
