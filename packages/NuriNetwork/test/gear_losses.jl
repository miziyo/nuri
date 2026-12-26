# 작업 051의 손실 식, 합성 부품, 회로망 풀이와 CLI를 검증한다.
include(joinpath(REPO, "benchmarks", "gear_fixtures.jl"))
using .GearFixtures

function gear_static_outputs(gear, transfer_port, speeds)
    network = PhysicalNetwork()
    domains = port_domains(gear)
    nodes = ["port_$i" for i in eachindex(domains)]
    speed_index = 0
    for i in eachindex(domains)
        if i == transfer_port
            continue
        end
        speed_index += 1
        translational = domains[i] === MechanicalTranslational
        source = translational ? ControlledVelocitySource() : ControlledAngularVelocitySource()
        sensor = translational ? ForceSensor() : TorqueSensor()
        driven_node = "driven_$i"
        add_component!(network, "v_$i", source, driven_node, "ground")
        add_component!(network, "s_$i", sensor, driven_node, nodes[i])
    end
    translational = domains[transfer_port] === MechanicalTranslational
    source = translational ? ControlledForceSource() : ControlledTorqueSource()
    sensor = translational ? TranslationalMotionSensor() : RotationalMotionSensor()
    free_node = nodes[transfer_port]
    add_component!(network, "flow", source, free_node, "ground")
    add_component!(network, "speed", sensor, free_node, "ground")
    add_component!(network, "gear", gear, nodes...)

    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (i, value) in enumerate((speeds..., 1.0))
        name = "input_$i"
        add_block!(system, name, Constant(value))
        connect!(system, (name, 1), ("net", i))
    end
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(system, method; t_end=0.1, n_steps=2)
    outputs = result.outputs["net"]
    return outputs[1:speed_index, end], outputs[speed_index + 1, end]
end

function gear_test_view(gear)
    count = length(port_domains(gear))
    return LocalView(collect(1:count), (count + 1):(count + component_internals(gear)),
        1:0, 1:0, 1:0, 1:component_guards(gear))
end

function gear_test_point(gear, view, speeds, T)
    positions = collect(speeds)
    if component_guards(gear) > 0
        push!(positions, T)
    end
    push!(positions, 0.75)
    if length(view.internals) == 2
        push!(positions, -1.1)
    end
    return NetworkPoint(positions, Float64[], Float64[], 0.0)
end

function gear_difference_jacobian(gear, view, point, mode)
    step = 1e-6
    count = length(point.z)
    difference = zeros(count, count)
    jacobian = similar(difference)
    forward = zeros(count)
    backward = zeros(count)
    for i in eachindex(point.z)
        positions = copy(point.z)
        shifted = NetworkPoint(positions, point.x, point.u, point.t)
        positions[i] = point.z[i] + step
        fill!(jacobian, 0)
        fill!(forward, 0)
        evaluate!(forward, jacobian, gear, view, shifted, mode)
        positions[i] = point.z[i] - step
        fill!(jacobian, 0)
        fill!(backward, 0)
        evaluate!(backward, jacobian, gear, view, shifted, mode)
        difference[:, i] = (forward .- backward) ./ (2 * step)
    end
    return difference
end

function gear_evaluation_bytes(gear, view, point, mode)
    count = length(point.z)
    residual = zeros(count)
    jacobian = zeros(count, count)
    evaluate!(residual, jacobian, gear, view, point, mode)
    return @allocated evaluate!(residual, jacobian, gear, view, point, mode)
end

function gear_test_viscous_cases()
    return (
        (SimpleGear, (; base_viscous_N_m_s_rad=0.1, follower_viscous_N_m_s_rad=0.2),
            (;), w -> (w, -0.5)),
        (RackAndPinion, (; pinion_viscous_N_m_s_rad=0.1, rack_viscous_N_s_m=0.2),
            (;), w -> (w, -0.5)),
        (WormGear, (; worm_viscous_N_m_s_rad=0.1, gear_viscous_N_m_s_rad=0.2),
            (; efficiency_gw_table=[0.95, 0.9, 0.85], efficiency_wg_table=[0.6, 0.5, 0.4]), w -> (-0.5, w)),
        (Leadscrew, (; screw_viscous_N_m_s_rad=0.1),
            (; efficiency_ns_table=[0.95, 0.9, 0.85], efficiency_sn_table=[0.6, 0.5, 0.4]), w -> (-0.5, w)),
        (CycloidalDrive, (;),
            (; efficiency_fb_table=[0.95, 0.9, 0.85], efficiency_bf_table=[0.6, 0.5, 0.4]), w -> (w, -0.5)),
        (CycloidalDrive, (; ring_rotation=true),
            (; efficiency_fb_table=[0.95, 0.9, 0.85], efficiency_bf_table=[0.6, 0.5, 0.4]), w -> (w, 0.3, -0.5)),
        (SunPlanetBevel, (; viscous_N_m_s_rad=0.1), (;), w -> (0.3, -0.5, 0.3 + w)),
        (SunPlanetWormGear, (; worm_carrier_viscous_N_m_s_rad=0.1, sun_carrier_viscous_N_m_s_rad=0.2),
            (; efficiency_gw_table=[0.95, 0.9, 0.85], efficiency_wg_table=[0.6, 0.5, 0.4]),
            w -> (0.3, -0.5, 0.3 + w)),
    )
end

function hand_add_gear!(network, name, assembly::ThermalGear, nodes...)
    parts = composite_parts(assembly)
    add_component!(network, "$name/gear", parts[1][2], nodes...)
    add_component!(network, "$name/thermal_mass", parts[2][2], last(nodes))
    return nothing
end

function hand_add_gear!(network, name, assembly::HarmonicDrive, nodes...)
    parts = composite_parts(assembly)
    heat_nodes = assembly.has_thermal_port ? (last(nodes),) : ()
    if assembly.ring_rotation
        add_component!(network, "$name/sun_planet", parts[1][2], nodes[3], "$name/P", nodes[1], heat_nodes...)
        add_component!(network, "$name/ring_planet", parts[2][2], nodes[3], "$name/P", nodes[2], heat_nodes...)
    else
        add_component!(network, "$name/simple_gear", parts[1][2], nodes[1], nodes[2], heat_nodes...)
    end
    for (i, suffix) in enumerate(("inertia_B", "inertia_F", "inertia_C"))
        index = findfirst(part -> part[1] == suffix, parts)
        if index !== nothing
            add_component!(network, "$name/$suffix", parts[index][2], nodes[i])
        end
    end
    if assembly.has_thermal_port
        add_component!(network, "$name/thermal_mass", last(parts)[2], last(nodes))
    end
    return nothing
end

function hand_add_gear!(network, name, assembly::Differential, nodes...)
    parts = composite_parts(assembly)
    heat_nodes = assembly.has_thermal_port ? (last(nodes),) : ()
    carrier = "$name/C"
    planet = "$name/P"
    add_component!(network, "$name/left_bevel", parts[1][2], carrier, planet, nodes[2], heat_nodes...)
    add_component!(network, "$name/right_bevel", parts[2][2], carrier, planet, nodes[3])
    add_component!(network, "$name/carrier_gear", parts[3][2], nodes[1], carrier, heat_nodes...)
    if length(parts) >= 7
        add_component!(network, "$name/inertia_C", parts[4][2], carrier)
        add_component!(network, "$name/inertia_P", parts[5][2], planet)
        add_component!(network, "$name/inertia_S1", parts[6][2], nodes[2])
        add_component!(network, "$name/inertia_S2", parts[7][2], nodes[3])
    end
    if assembly.has_thermal_port
        add_component!(network, "$name/thermal_mass", last(parts)[2], last(nodes))
    end
    return nothing
end

function gear_case_text(name, kind, fields)
    return sprint() do io
        print(io, """
            [case]
            name = "gear_case"
            solver = "system"
            [simulation]
            t_end = 4.0
            n_steps = 200
            method = "dopri5"
            relative_tolerance = 1e-8
            absolute_tolerance = 1e-11
            """)
        loads = GearFixtures.gear_loads(name)
        drives = filter(load -> load.bias != 0 || load.amplitude != 0, loads)
        for load in drives
            print(io, """
                [[block]]
                name = "sig_$(load.node)"
                type = "sine_wave"
                amplitude = $(load.amplitude)
                bias = $(load.bias)
                frequency_angular = $(load.frequency_rad_s)
                """)
        end
        println(io, "[[block]]\nname = \"net\"\ntype = \"physical_network\"")
        for load in loads
            node = load.node
            translational = GearFixtures.gear_is_translational(name, node)
            sensor = translational ? "translational_motion_sensor" : "rotational_motion_sensor"
            write_planetary_case_component(io, "w_$node", sensor, (node, "ground"))
        end
        nodes = map(load -> load.node, loads)
        if GearFixtures.gear_is_thermal(name)
            nodes = (nodes..., "H")
        end
        write_planetary_case_component(io, "gear", kind, nodes; fields...)
        for load in loads
            node = load.node
            translational = GearFixtures.gear_is_translational(name, node)
            if translational
                write_planetary_case_component(io, "j_$node", "mass", (node,); mass=load.inertia_or_mass)
            else
                write_planetary_case_component(io, "j_$node", "inertia", (node,); inertia=load.inertia_or_mass)
            end
            if load.damping > 0
                damper = translational ? "translational_damper" : "rotational_damper"
                write_planetary_case_component(io, "b_$node", damper, (node, "ground"); D=load.damping)
            end
            if load.bias != 0 || load.amplitude != 0
                source = translational ? "controlled_force_source" : "controlled_torque_source"
                write_planetary_case_component(io, "tau_$node", source, (node, "ground"))
            end
        end
        if GearFixtures.gear_is_thermal(name)
            write_planetary_case_component(io, "rth", "thermal_resistance", ("H", "amb"); resistance=2)
            write_planetary_case_component(io, "tamb", "temperature_source", ("amb",); temperature=295)
            write_planetary_case_component(io, "t_H", "temperature_sensor", ("H", "ground"))
        end
        for (i, load) in enumerate(drives)
            print(io, """
                [[connection]]
                from = "sig_$(load.node):1"
                to = "net:$i"
                """)
        end
    end
end

function test_gear_cases(method)
    temperatures_K = [280, 300, 320, 340]
    efficiencies = [0.95, 0.9, 0.85, 0.8]
    cases = (
        ("RP1", "rack_and_pinion", (; radius=0.05, friction_model="thermal", pwr_thr=0.5,
            mu_visc_P=0.01, mu_visc_R=0.5, thermal_mass=2, temperature=299,
            temperature_TLU=temperatures_K, efficiency_TLU=efficiencies)),
        ("LS1", "leadscrew", (; Lead=0.01, helix_type="right", friction_model="thermal", pwr_thr=0.5,
            mu_visc=0.001, temperature_TLU=temperatures_K, efficiency_sn_TLU=[0.8, 0.75, 0.7, 0.65],
            efficiency_ns_TLU=[0.5, 0.45, 0.4, 0.35], thermal_mass=2, temperature=299)),
        ("CD2", "cycloidal_drive", (; model_ring_rotation=true, n_cycloid=20, n_ring=24, friction_model="thermal",
            pwr_thr=0.5, temperature_TLU=temperatures_K, efficiency_BF_TLU=efficiencies,
            efficiency_FB_TLU=[0.4, 0.35, 0.3, 0.25], thermal_mass=1, temperature=299)),
        ("HD4", "harmonic_drive", (; model_circular_spline_rotation=true, n_ellipse=100, n_circle=102,
            friction_model="off", friction_model_cs_rotate="constant", efficiency_wffr=[0.95, 0.97], pwr_thr_wrfr=[0.5, 0.5],
            model_inertia=true, wave_generator_inertia=0.002, flexspline_inertia=0.03, ring_inertia=0.05)),
        ("DF2", "differential", (; driveshaft_location="left", cd_ratio=4, friction_model="thermal",
            pwr_thr=[0.5, 0.5], mu_visc=[0.01, 0.02], temperature_TLU=temperatures_K,
            efficiency_ss_TLU=efficiencies, efficiency_cd_TLU=[0.97, 0.94, 0.9, 0.85], thermal_mass=4, T_init=299)),
    )
    for (name, kind, fields) in cases
        _, api = gear_records(name, method)
        @test run_planetary_case_text(gear_case_text(name, kind, fields)) == api
    end
    invalid = (
        ("WG1", "worm_gear", (; friction_model="viscous"),
            "block net component gear: unknown gear friction model viscous; available: none, constant, thermal"),
        ("SG1", "simple_gear", (; friction_model="viscous"),
            "block net component gear: unknown gear efficiency model viscous; available: off, constant, loadDependent, temperature, temperatureLoad"),
        ("CD2", "cycloidal_drive", (; model_ring_rotation=1), "block net component gear: model_ring_rotation must be a boolean"),
    )
    for (name, kind, fields, message) in invalid
        @test_throws ArgumentError(message) run_planetary_case_text(gear_case_text(name, kind, fields))
    end
end

@testset "051. 기어 손실" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    cli_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)

    @testset "1. 합성 부품 펼침" begin
        layouts = (
            ("df", Differential, (; inertia=true), ("D", "S1", "S2"), ("C", "P"),
                ["left_bevel", "right_bevel", "carrier_gear", "inertia_C", "inertia_P", "inertia_S1", "inertia_S2"]),
            ("hd", HarmonicDrive, (; inertia=true), ("B", "F"), (), ["simple_gear", "inertia_B", "inertia_F"]),
            ("hd", HarmonicDrive, (; inertia=true, ring_rotation=true), ("B", "F", "C"), ("P",),
                ["sun_planet", "ring_planet", "inertia_B", "inertia_F", "inertia_C"]),
        )
        for (name, constructor, options, nodes, inner, suffixes) in layouts, friction_model in (:none, :constant, :temperature)
            network = PhysicalNetwork()
            gear = constructor(; options..., friction_model)
            domains = map(_ -> MechanicalRotational, nodes)
            names = "$name/" .* suffixes
            if friction_model === :temperature
                domains = (domains..., Thermal)
                nodes = (nodes..., "H")
                push!(names, "$name/thermal_mass")
            end
            @test composite_port_domains(gear) == domains
            add_component!(network, name, gear, nodes...)
            @test network.names == names
            @test Set(keys(network.nodes)) == Set((nodes..., ("$name/$node" for node in inner)...))
        end
        network = PhysicalNetwork()
        gear = ThermalGear(WormGear(; friction_model=:temperature))
        @test composite_port_domains(gear) == (MechanicalRotational, MechanicalRotational, Thermal)
        add_component!(network, "wg", gear, "W", "G", "H")
        @test network.names == ["wg/gear", "wg/thermal_mass"]
        @test Set(keys(network.nodes)) == Set(("W", "G", "H"))
    end

    @testset "2. 펼침 원자성" begin
        gear = Differential(; inertia=true, friction_model=:temperature)
        network = PhysicalNetwork()
        add_component!(network, "df/right_bevel", Inertia(), "existing")
        before = (length(network.components), copy(network.nodes), copy(network.names), copy(network.name_set))
        for (name, nodes) in (("bad_count", ("D", "S1", "S2")),
                ("bad_domain", ("D", "S1", "S2", "existing")), ("df", ("D", "S1", "S2", "H")))
            @test_throws ArgumentError add_component!(network, name, gear, nodes...)
            @test (length(network.components), network.nodes, network.names, network.name_set) == before
        end
    end

    @testset "3. 입력 검사" begin
        for options in ((; ratio=0.5), (; efficiency_wg=0), (; efficiency_wg=0.7, efficiency_gw=1),
                (; lead_angle_deg=90, parameterization=:efficiencies), (; friction_coefficient=0),
                (; pressure_angle_deg=0), (; thread_direction=:other), (; parameterization=:other),
                (; pressure_angle_deg=60, lead_angle_deg=45, friction_coefficient=0.5))
            @test_throws ArgumentError WormGear(; options...)
        end
        for options in ((; efficiency=0), (; efficiency=1.2), (; power_threshold_W=0), (; friction_model=:viscous),
                (; temperature_table_K=[280, 300, 300]), (; temperature_table_K=[0, 300, 320]),
                (; temperature_table_K=[300], efficiency_table=[0.9]), (; efficiency_table=[0.9, 0.8]),
                (; efficiency_table=[0.95, 0, 0.85]), (; efficiency_table=[0.95, 1.1, 0.85]),
                (; efficiency_table=[0.95, NaN, 0.85]), (; base_viscous_N_m_s_rad=-0.1))
            @test_throws ArgumentError SimpleGear(; options...)
        end
        @test_throws ArgumentError Leadscrew(; lead_m=-0.01)
        @test_throws ArgumentError Leadscrew(; efficiency_sn=0.7, efficiency_ns=0.8)
        @test_throws ArgumentError CycloidalDrive(; ring_teeth=20)
        @test_throws ArgumentError CycloidalDrive(; cycloid_teeth=0)
        @test_throws ArgumentError CycloidalDrive(; efficiency_fb=0)
        @test_throws ArgumentError SunPlanetBevel(; ratio=0)
        @test_throws ArgumentError SunPlanetBevel(; orientation=:other)
        @test_throws ArgumentError SunPlanetWormGear(; ratio=0.5)
        @test_throws ArgumentError SunPlanetWormGear(; efficiency_gw_table=[0.5, 0.4])
        @test_throws ArgumentError HarmonicDrive(; circular_spline_teeth=100)
        @test_throws ArgumentError HarmonicDrive(; ring_rotation=true, circular_spline_teeth=210)
        @test_throws ArgumentError HarmonicDrive(; ring_rotation_efficiency=[0.9])
        @test_throws ArgumentError HarmonicDrive(; ring_rotation_power_threshold_W=[0.001])
        @test_throws ArgumentError HarmonicDrive(; inertia=true, wave_generator_inertia_kg_m2=0)
        @test_throws ArgumentError Differential(; carrier_ratio=0)
        @test_throws ArgumentError Differential(; driveshaft_location=:other)
        @test_throws ArgumentError Differential(; efficiency=[0.9])
        @test_throws ArgumentError Differential(; viscous_N_m_s_rad=[0])
        @test_throws ArgumentError Differential(; inertia=true, sun_radius_m=0)
        @test_throws ArgumentError Differential(; inertia=true, planet_mass_kg=0)
        @test_throws ArgumentError Differential(; inertia=true, planet_inertia_kg_m2=0)
        @test_throws ArgumentError Differential(; initial_temperature_K=0)
        @test_throws ArgumentError HarmonicDrive(; thermal_mass_J_K=0)
        @test_throws ArgumentError ThermalGear(WormGear())
        @test_throws ArgumentError ThermalGear(WormGear(; friction_model=:temperature); thermal_mass_J_K=Inf)
        @test WormGear(; parameterization=:efficiencies, efficiency_wg=0.7, efficiency_gw=-1.5) isa WormGear
        @test SimpleGear(; efficiency=1) isa SimpleGear
    end

    @testset "4. 정적 흐름과 자유 포트 속도" begin
        simple = SimpleGear(; friction_model=:constant, efficiency=0.9, power_threshold_W=0.5,
            base_viscous_N_m_s_rad=0.1, follower_viscous_N_m_s_rad=0.2)
        rack = RackAndPinion(; radius_m=0.05, rack_direction=:negative, friction_model=:constant,
            efficiency=0.85, power_threshold_W=0.3, pinion_viscous_N_m_s_rad=0.01, rack_viscous_N_s_m=0.5)
        worm = GearFixtures.fixture_gear("WG1")
        self_locking = GearFixtures.fixture_gear("WG2")
        screw = Leadscrew(; lead_m=0.01, friction_model=:constant, power_threshold_W=0.5, screw_viscous_N_m_s_rad=0.001)
        cycloid = GearFixtures.fixture_gear("CD1")
        ring = CycloidalDrive(; ring_rotation=true, friction_model=:constant, efficiency_fb=0.3, power_threshold_W=0.5)
        bevel = GearFixtures.fixture_gear("BV1")
        carrier_worm = GearFixtures.fixture_gear("SW1")
        # 기대값은 명세의 BigFloat Newton 직접 풀이에서 얻었다.
        cases = (
            (simple, 2, (2.0,), (0.866666666581704,), -1.0),
            (simple, 2, (-2.0,), (0.16000067915787178,), 1.0),
            (rack, 2, (3.0,), (0.093080449507208,), -0.15),
            (worm, 1, (0.5,), (14.086178950005026,), -5.0),
            (worm, 1, (-0.5,), (7.459942735247695,), 5.0),
            (self_locking, 1, (0.5,), (-5.6,), 4.0),
            (self_locking, 1, (0.01,), (-7.580625516753174,), 0.08),
            (screw, 1, (0.02,), (-463.6900165759036,), 12.566370614359172),
            (cycloid, 2, (3.0,), (0.6666666666666439,), -0.6),
            (cycloid, 2, (0.3,), (0.5738268289667475,), -0.06),
            (ring, 3, (3.0, 0.4), (0.6666666666666439, -1.6666666666666439), -0.12),
            (bevel, 2, (0.3, 2.0), (-0.7577407404319209, 0.7577407404319209), -1.1333333333333333),
            (carrier_worm, 2, (0.3, 1.2), (7.2755, -7.2755), 9.0),
        )
        for (gear, port, speeds, expected_flows, expected_speed) in cases
            flows, free_speed = gear_static_outputs(gear, port, speeds)
            @test all(abs.(flows .- expected_flows) .<= 1e-12 .* max.(1, abs.(expected_flows)))
            @test abs(free_speed - expected_speed) <= 1e-12
        end
    end

    @testset "5. 무손실 동력 보존" begin
        cases = (
            (SimpleGear(), 2, (2.0,)), (RackAndPinion(), 2, (3.0,)),
            (WormGear(), 1, (0.5,)), (Leadscrew(), 1, (0.02,)),
            (CycloidalDrive(), 2, (3.0,)), (CycloidalDrive(; ring_rotation=true), 3, (3.0, 0.4)),
            (SunPlanetBevel(), 2, (0.3, 2.0)), (SunPlanetWormGear(), 2, (0.3, 1.2)),
        )
        for (gear, port, speeds) in cases
            flows, free_speed = gear_static_outputs(gear, port, speeds)
            powers_W = (map(*, Tuple(flows), speeds)..., free_speed)
            @test abs(sum(powers_W)) <= 1e-12 * max(1, maximum(abs, powers_W))
        end
    end

    @testset "6. 해석 Jacobian" begin
        for (constructor, options, tables, speeds) in gear_test_viscous_cases(), friction_model in (:none, :constant, :temperature)
            gear = constructor(; options..., tables..., friction_model, power_threshold_W=0.5)
            view = gear_test_view(gear)
            modes = friction_model === :temperature ? (1, 2) : (0,)
            # 마지막 점은 x = 4 · 0.75 · 0.05 / 0.5 = 0.3이다.
            for mode in modes, w in (1.2, -0.8, 0.05)
                point = gear_test_point(gear, view, speeds(w), mode == 1 ? 290.0 : 310.0)
                residual = zeros(length(point.z))
                jacobian = zeros(length(point.z), length(point.z))
                evaluate!(residual, jacobian, gear, view, point, mode)
                difference = gear_difference_jacobian(gear, view, point, mode)
                @test all(abs.(jacobian .- difference) .<= 1e-6 .* max.(1, abs.(jacobian)))
            end
        end
    end

    @testset "7. 효율표 구간 모드" begin
        gear = WormGear(; friction_model=:temperature, temperature_table_K=[280, 300, 320],
            efficiency_gw_table=[0.95, 0.9, 0.85], efficiency_wg_table=[0.6, 0.5, 0.4])
        view = gear_test_view(gear)
        cases = ((3, 279, 0), (0, 280, 0), (1, 280, 1), (0, 290, 1), (0, 300, 2),
            (1, 300 + 1e-8, 1), (1, 301, 2), (0, 330, 3))
        @test initial_mode(gear) == 0
        @test guard_directions(gear) == (0, 0, 0)
        for (mode, T, expected) in cases
            point = gear_test_point(gear, view, (0.0, 0.0), T)
            @test settled_mode(gear, view, point, mode) == expected
            guards = zeros(3)
            guards!(guards, gear, view, point, expected)
            @test guards == [T - 280, T - 300, T - 320]
        end
        expected_modes = ((1, 0, 0), (0, 2, 1), (2, 1, 3), (3, 3, 2))
        for mode in 0:3, guard in 1:3
            @test next_mode(gear, mode, guard) == expected_modes[mode + 1][guard]
        end
        drive, reverse, drive_slope, reverse_slope = NuriNetwork.gear_efficiencies(gear.loss, 310.0, 1)
        @test drive ≈ 0.875
        @test reverse ≈ 0.45
        @test drive_slope ≈ -0.0025
        @test reverse_slope ≈ -0.005
    end

    @testset "8. 기하 효율" begin
        # 스스로 잠기는 웜 기어는 역구동 토크를 전하지 않고, 이송 나사는 음수 효율을 쓴다. 손실의 첫째가 역구동이다.
        self_locking = (; friction_model=:constant, lead_angle_deg=3, friction_coefficient=0.2)
        @test NuriNetwork.gear_efficiencies(WormGear(; self_locking...).loss, 300.0, 1)[1] == 0.0
        @test NuriNetwork.gear_efficiencies(Leadscrew(; self_locking...).loss, 300.0, 1)[1] < -1
        cases = ((20, 0.08, 0.7878887089734415, 0.746736816118555),
            (5, 0.1, 0.4506882661650323, -0.19667013224229601), (87, 0.08, -0.5979416015458224, 0.3828406214877196))
        for (lead_angle_deg, friction_coefficient, forward, backdrive) in cases
            gear = WormGear(; friction_model=:constant, parameterization=:geometry, lead_angle_deg, friction_coefficient)
            @test abs(gear.loss.efficiency_reverse - forward) <= 1e-15
            @test abs(gear.loss.efficiency_drive - backdrive) <= 1e-15
        end
        screw = Leadscrew(; friction_model=:constant, parameterization=:geometry)
        @test abs(screw.loss.efficiency_reverse - 0.7473774034446625) <= 1e-15
        @test abs(screw.loss.efficiency_drive - 0.6766316581697848) <= 1e-15
        direct = WormGear(; friction_model=:constant, parameterization=:efficiencies, efficiency_gw=-0.3)
        @test direct.loss.efficiency_drive == -0.3
    end

    @testset "9. 손 조립과 합성 부품 일치" begin
        ndf = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        for name in ("RP1", "LS1", "CD2", "HD1", "HD2", "HD3", "HD4", "DF1", "DF2"), method in (cli_method, ndf)
            system = build_gear_system(name; add_gear! = hand_add_gear!)
            hand = simulate(system, method; t_end=GEAR_END_S, n_steps=GEAR_STEPS)
            _, composite = gear_records(name, method)
            @test hand.t == composite.t
            @test hand.outputs == composite.outputs
            @test hand.events == composite.events
        end
    end

    @testset "10. 기준해와 사건 수" begin
        for name in GEAR_MODELS
            limits = getproperty(GEAR_REFERENCE_LIMITS, Symbol(name))
            records, result = gear_records(name, accurate_method)
            @test gear_relative_error(gear_reference(name), records) <= limits[1][3]
            @test length(result.events) == getproperty(GEAR_EVENT_COUNTS, Symbol(name))
        end
    end

    @testset "11. 희소·조밀 회로망" begin
        for name in GEAR_MODELS
            _, sparse = gear_records(name, accurate_method; linear_solver=:sparse)
            _, dense = gear_records(name, accurate_method; linear_solver=:dense)
            @test sparse.t == dense.t
            for block_name in dense.names
                expected = dense.outputs[block_name]
                actual = sparse.outputs[block_name]
                @test maximum(abs, actual - expected) <= 1e-10 * max(1, maximum(abs, expected))
            end
            @test length(sparse.events) == length(dense.events)
        end
    end

    @testset "12. 잔차·Jacobian 조립 할당" begin
        for (constructor, options, tables, speeds) in gear_test_viscous_cases(), friction_model in (:none, :constant, :temperature)
            gear = constructor(; options..., tables..., friction_model, power_threshold_W=0.5)
            view = gear_test_view(gear)
            point = gear_test_point(gear, view, speeds(0.05), 290.0)
            mode = friction_model === :temperature ? 1 : 0
            @test gear_evaluation_bytes(gear, view, point, mode) == 0
        end
    end

    @testset "13. CLI 키와 API 일치" begin
        example_path = joinpath(REPO, "examples", "system", "worm_gear.toml")
        _, example_api = gear_records("WG1", cli_method)
        @test run_case(load_case(example_path)) == example_api
        test_gear_cases(cli_method)
    end
end
