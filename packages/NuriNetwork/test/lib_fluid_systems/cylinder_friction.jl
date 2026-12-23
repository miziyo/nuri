# 작업 502e: 실린더 마찰 (IL, TL, IL-PB)의 매개변수, 식, 위치 기반 포트 부호, 기준해 대조.
include(joinpath(REPO, "benchmarks", "lib_fluid_systems", "cylinder_friction_fixtures.jl"))
using .CylinderFrictionFixtures
using .CylinderFrictionFixtures: FluidActuatorsFixtures

# IL 유체 저장조 n0 하나에 A, B를 잇고 질량을 시작 속도 1 m/s로 미끄러뜨린다. pb이면 위치 기반 부품을 쓴다.
function sliding_mass_system(pb, friction)
    network = PhysicalNetwork()
    add_component!(network, "properties", IsothermalLiquidPropertiesIL(), "n0")
    add_component!(network, "atmosphere", ReservoirIL(; pressure_spec=:specified, reservoir_pressure_Pa=2e6), "n0")
    if pb
        add_component!(network, "mass", MassPB(; initial_velocity_m_s=1.0), "n1")
        add_component!(network, "friction", friction, "n0", "n0", "ground", "n1")
        add_component!(network, "sensor", TranslationalMotionSensorPB(; reference=:absolute), "n1")
    else
        add_component!(network, "mass", Mass(; mass_kg=1.0, initial_velocity_m_s=1.0), "n1")
        add_component!(network, "friction", friction, "n0", "n0", "ground", "n1")
        add_component!(network, "sensor", TranslationalMotionSensor(), "n1", "ground")
    end
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    return system
end

@testset "502e. 실린더 마찰 (IL, TL, IL-PB)" begin
    @testset "1. 매개변수" begin
        friction = CylinderFrictionIL(; preload_N=5, environment_spec=:specified, environment_pressure_Pa=2e5)
        @test friction.parameters.preload_N == 5
        @test friction.parameters.environment_spec === :specified
        @test_throws ArgumentError CylinderFrictionTL(; breakaway_ratio=0.9)
        @test_throws ArgumentError CylinderFrictionILPB(; viscous_N_s_m=-1)
        @test_throws ArgumentError CylinderFrictionIL(; environment_spec=:gauge)
        # 지정 환경 압력은 포트 유체와 상관없이 쓴다.
        fluid = NuriNetwork.DEFAULT_ISOTHERMAL_LIQUID
        bound = NuriNetwork.with_domain_parameters(friction, (fluid, fluid, nothing, nothing))
        # 게이지 압력은 포트마다 0에서 자른다 (대기압보다 낮은 방은 쿨롱 힘을 줄이지 않는다).
        @test bound.environment_A_Pa == 2e5
        default = NuriNetwork.with_domain_parameters(CylinderFrictionIL(), (fluid, fluid, nothing, nothing))
        @test default.environment_B_Pa == fluid.atmospheric_pressure_Pa
    end

    @testset "2. 마찰 식과 기울기" begin
        force, velocity_slope, per_coulomb = NuriNetwork.cylinder_friction_force(0.03, 50.0, 1.2, 0.1, 100.0)
        v_s = sqrt(2) * 0.1
        expected = 100 * 0.03 + sqrt(2 * exp(1)) * 0.2 * 50 * (0.03 / v_s) * exp(-(0.03 / v_s)^2) + 50 * tanh(0.03 / 0.01)
        @test force ≈ expected
        step = 1e-7
        force_plus, _, _ = NuriNetwork.cylinder_friction_force(0.03 + step, 50.0, 1.2, 0.1, 100.0)
        force_minus, _, _ = NuriNetwork.cylinder_friction_force(0.03 - step, 50.0, 1.2, 0.1, 100.0)
        @test (force_plus - force_minus) / (2 * step) ≈ velocity_slope rtol = 1e-6
        force_coulomb, _, _ = NuriNetwork.cylinder_friction_force(0.03, 51.0, 1.2, 0.1, 100.0)
        @test force_coulomb - force ≈ per_coulomb
        # 홀함수: 반대 속도는 반대 힘.
        @test NuriNetwork.cylinder_friction_force(-0.03, 50.0, 1.2, 0.1, 100.0)[1] ≈ -force
    end

    @testset "3. 위치 기반 포트의 부호 (IL-PB = IL)" begin
        keywords = (preload_N=2.0, coulomb_coefficient_N_Pa=1e-6, viscous_N_s_m=0.5)
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        translational = simulate(sliding_mass_system(false, CylinderFrictionIL(; keywords...)), method; t_end=0.2,
            n_steps=20).outputs["net"]
        position_based = simulate(sliding_mass_system(true, CylinderFrictionILPB(; keywords...)), method; t_end=0.2,
            n_steps=20).outputs["net"]
        # 마찰이 미끄럼을 늦춘다: 쿨롱 힘 2 + 1e-6 × 2 × (2e6 − p_atm) ≈ 5.8 N.
        @test 0 < translational[1, end] < 1
        @test maximum(abs, translational[1, :] .- position_based[1, :]) < 1e-9
    end

    @testset "4. 기준해 대조" begin
        method = BDF(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        for name in CYLINDER_FRICTION_MODELS
            reference = cylinder_friction_reference(name)
            result = simulate(build_cylinder_friction_system(name), method; t_end=CYLINDER_FRICTION_END_S,
                n_steps=CYLINDER_FRICTION_STEPS)
            outputs = cylinder_friction_outputs(name, result.outputs["net"])
            @test cylinder_friction_relative_error(outputs, reference.outputs) < 1e-8
        end
        # 마찰 (TL)이 실제로 작용한다: 마찰 없는 502b T2와 피스톤 속도가 다르다.
        friction_free = simulate(FluidActuatorsFixtures.build_fluid_actuators_system("T2"), method;
            t_end=CYLINDER_FRICTION_END_S, n_steps=CYLINDER_FRICTION_STEPS).outputs["net"]
        with_friction = simulate(build_cylinder_friction_system("F2"), method; t_end=CYLINDER_FRICTION_END_S,
            n_steps=CYLINDER_FRICTION_STEPS).outputs["net"]
        @test maximum(abs, with_friction[1, :] .- friction_free[1, :]) > 1e-3
    end
end
