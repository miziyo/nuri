# 유성 맞물림의 식과 모드, 합성 부품의 조립, CLI 경로를 검증한다.
include(joinpath(REPO, "benchmarks", "planetary_fixtures.jl"))
using .PlanetaryFixtures
using NuriODE: NDF

function planetary_static_outputs(mesh, loss_speed_rad_s, carrier_speed_rad_s)
    network = PhysicalNetwork()
    nodes = mesh.kind === :ring_planet ? ("C", "L", "F") : ("C", "F", "L")
    add_component!(network, "vL", ControlledAngularVelocitySource(), "nL", "ground")
    add_component!(network, "sL", TorqueSensor(), "nL", "L")
    add_component!(network, "vC", ControlledAngularVelocitySource(), "nC", "ground")
    add_component!(network, "sC", TorqueSensor(), "nC", "C")
    add_component!(network, "tF", ControlledTorqueSource(), "F", "ground")
    add_component!(network, "mesh", mesh, nodes...)
    add_component!(network, "wF", RotationalMotionSensor(), "F", "ground")
    system = BlockSystem()
    add_block!(system, "net", NetworkBlock(network))
    for (i, value) in enumerate((loss_speed_rad_s, carrier_speed_rad_s, 1.0))
        name = "input_$i"
        add_block!(system, name, Constant(value))
        connect!(system, (name, 1), ("net", i))
    end
    method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    result = simulate(system, method; t_end=0.1, n_steps=2)
    return result.outputs["net"][1:3, end]
end

function planetary_local_view(mesh)
    port_count = length(port_domains(mesh))
    return LocalView(collect(1:port_count), (port_count + 1):(port_count + 2), 1:0, 1:0, 1:0,
        1:component_guards(mesh))
end

function planetary_local_evaluation(mesh, mode, z)
    view = planetary_local_view(mesh)
    point = NetworkPoint(z, Float64[], Float64[], 0.0)
    residual = zeros(length(z))
    jacobian = zeros(length(z), length(z))
    evaluate!(residual, jacobian, mesh, view, point, mode)
    return residual, jacobian
end

function planetary_difference_jacobian(mesh, mode, z)
    step = 1e-6
    difference = zeros(length(z), length(z))
    for i in eachindex(z)
        forward = copy(z)
        backward = copy(z)
        forward[i] += step
        backward[i] -= step
        forward_residual, _ = planetary_local_evaluation(mesh, mode, forward)
        backward_residual, _ = planetary_local_evaluation(mesh, mode, backward)
        difference[:, i] = (forward_residual .- backward_residual) ./ (2 * step)
    end
    return difference
end

function write_planetary_case_component(io, name, kind, nodes; fields...)
    println(io, "[[block.component]]")
    println(io, "name = ", repr(name))
    println(io, "type = ", repr(kind))
    println(io, "nodes = ", repr(collect(nodes)))
    for (key, value) in pairs(fields)
        println(io, key, " = ", repr(value))
    end
    return nothing
end

function planetary_case_text(name, gear_text)
    return sprint() do io
        print(io, """
            [case]
            name = "planetary_case"
            solver = "system"
            [simulation]
            t_end = 4.0
            n_steps = 200
            method = "dopri5"
            relative_tolerance = 1e-8
            absolute_tolerance = 1e-11
            [[block]]
            name = "net"
            type = "physical_network"
            """)
        loads = PlanetaryFixtures.planetary_loads(name)
        for load in loads
            write_planetary_case_component(io, "w_$(load.node)", "rotational_motion_sensor", (load.node, "ground"))
        end
        print(io, gear_text)
        drives = PlanetaryFixtures.PlanetaryLoad[]
        for load in loads
            node = load.node
            write_planetary_case_component(io, "j_$node", "inertia", (node,); inertia=load.inertia_kg_m2)
            if load.damping_N_m_s_rad > 0
                write_planetary_case_component(io, "b_$node", "rotational_damper", (node, "ground");
                    D=load.damping_N_m_s_rad)
            end
            if load.bias_N_m != 0 || load.amplitude_N_m != 0
                write_planetary_case_component(io, "tau_$node", "controlled_torque_source", (node, "ground"))
                push!(drives, load)
            end
        end
        if PlanetaryFixtures.planetary_is_thermal(name)
            write_planetary_case_component(io, "rth", "thermal_resistance", ("H", "amb"); resistance=2)
            write_planetary_case_component(io, "tamb", "temperature_source", ("amb",); temperature=295)
            write_planetary_case_component(io, "t_H", "temperature_sensor", ("H", "ground"))
        end
        for (i, load) in enumerate(drives)
            print(io, """
                [[block]]
                name = "sig_$(load.node)"
                type = "sine_wave"
                amplitude = $(load.amplitude_N_m)
                bias = $(load.bias_N_m)
                frequency_angular = $(load.angular_frequency_rad_s)
                [[connection]]
                from = "sig_$(load.node):1"
                to = "net:$i"
                """)
        end
    end
end

function run_planetary_case_text(text)
    return mktempdir() do directory
        path = joinpath(directory, "planetary.toml")
        write(path, text)
        return run_case(load_case(path))
    end
end

@testset "050. 유성 기어" begin
    accurate_method = DormandPrince(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
    example_method = DormandPrince(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
    kinds = (:sun_planet, :ring_planet, :planet_planet)

    @testset "1. 합성 부품 펼침" begin
        paired_names = ["sun_planet", "ring_planet", "inertia_S", "inertia_R", "inertia_C", "inertia_P"]
        layouts = (
            (SunPlanet, (;), ("C", "P", "S"), ["sun_planet"], String[]),
            (RingPlanet, (;), ("C", "P", "R"), ["ring_planet"], String[]),
            (PlanetPlanet, (;), ("C", "Po", "Pi"), ["planet_planet"], String[]),
            (PlanetaryGear, (; inertia=true), ("C", "R", "S"), paired_names, ["P"]),
            (CompoundPlanetaryGear, (; inertia=true), ("C", "R", "S"), paired_names, ["P"]),
            (DoublePinionPlanetaryGear, (; inertia=true), ("C", "S", "R"),
                ["sun_planet", "ring_planet", "planet_planet", "inertia_S", "inertia_R",
                    "inertia_C", "inertia_Pi", "inertia_Po"], ["Pi", "Po"]),
            (RavigneauxGear, (; inertia=true), ("SL", "C", "SS", "R"),
                ["large_sun_planet", "small_sun_planet", "ring_planet", "planet_planet", "inertia_SS",
                    "inertia_SL", "inertia_R", "inertia_C", "inertia_Pi", "inertia_Po"], ["Pi", "Po"]),
        )
        for (constructor, options, nodes, names, internal_nodes) in layouts
            for friction_model in (:none, :constant, :temperature)
                network = PhysicalNetwork()
                gear = constructor(; options..., friction_model)
                @test gear isa CompositeComponent
                if friction_model === :temperature
                    @test composite_port_domains(gear) == (map(_ -> MechanicalRotational, nodes)..., Thermal)
                    add_component!(network, "pg", gear, nodes..., "H")
                    @test network.names == ["pg/" .* names; "pg/thermal_mass"]
                    @test Set(keys(network.nodes)) == Set([nodes...; "pg/" .* internal_nodes; "H"])
                else
                    @test composite_port_domains(gear) == map(_ -> MechanicalRotational, nodes)
                    add_component!(network, "pg", gear, nodes...)
                    @test network.names == "pg/" .* names
                    @test Set(keys(network.nodes)) == Set([nodes...; "pg/" .* internal_nodes])
                end
            end
        end
    end

    @testset "2. 펼침 원자성" begin
        gear = PlanetaryGear(; friction_model=:temperature, inertia=true)
        network = PhysicalNetwork()
        add_component!(network, "existing", Inertia(), "wrong_domain")
        add_component!(network, "duplicate/ring_planet", Inertia(), "rotor")
        nodes_before = copy(network.nodes)
        names_before = copy(network.names)
        name_set_before = copy(network.name_set)
        count_before = length(network.components)
        cases = (("pg", ("C", "R", "S")), ("pg", ("C", "R", "S", "wrong_domain")),
            ("duplicate", ("C", "R", "S", "H")))
        for (name, nodes) in cases
            @test_throws ArgumentError add_component!(network, name, gear, nodes...)
            @test length(network.components) == count_before
            @test length(network.nodes) == length(nodes_before)
            @test network.nodes == nodes_before
            @test network.names == names_before
            @test network.name_set == name_set_before
        end
    end

    @testset "3. 입력 검사" begin
        @test_throws ArgumentError PlanetaryMesh(; kind=:worm, ratio=2)
        @test_throws ArgumentError PlanetaryMesh(; kind=:ring_planet, ratio=1)
        invalid = ((; friction_model=:viscous), (; ratio=0), (; efficiency=0), (; efficiency=1.1),
            (; power_threshold_W=0), (; viscous_N_m_s_rad=-1),
            (; temperature_table_K=[300], efficiency_table=[0.9]), (; efficiency_table=[0.9, 0.8]),
            (; temperature_table_K=[300, 300, 320]), (; efficiency_table=[0.95, 0, 0.85]),
            (; efficiency_table=[0.95, NaN, 0.85]), (; temperature_table_K=[0, 300, 320]))
        for options in invalid
            @test_throws ArgumentError PlanetaryMesh(; kind=:sun_planet, (; ratio=2, options...)...)
        end
        @test_throws ArgumentError PlanetaryGear(; ring_sun_ratio=1)
        @test_throws ArgumentError DoublePinionPlanetaryGear(; ring_sun_ratio=1)
        @test_throws ArgumentError DoublePinionPlanetaryGear(; outer_inner_planet_ratio=0)
        @test_throws ArgumentError RavigneauxGear(; ring_large_sun_ratio=2, ring_small_sun_ratio=2)
        @test_throws ArgumentError PlanetaryGear(; efficiency=[0.9])
        @test_throws ArgumentError PlanetaryGear(; power_threshold_W=[0.001])
        @test_throws ArgumentError PlanetaryGear(; viscous_N_m_s_rad=[0])
        @test_throws ArgumentError PlanetaryGear(; thermal_mass_J_K=0)
        @test_throws ArgumentError SunPlanet(; initial_temperature_K=0)
        @test_throws ArgumentError PlanetaryGear(; inertia=true, sun_inertia_kg_m2=0)
        @test_throws ArgumentError RavigneauxGear(; inertia=true, outer_carrier_radius_m=0.01)
        @test PlanetaryMesh(; kind=:sun_planet, ratio=2, friction_model=:constant, efficiency=1).efficiency == 1
    end

    @testset "4. 정적 토크" begin
        # 기준값은 작업 050의 BigFloat Newton 직접 풀이(static.jl), 절대 오차 한계는 1e-12 N·m다.
        cases = (
            (:sun_planet, 2, 0.9, 0.5, 0.1, 2, 0.3, 0.7255555198838248, -1.7255555198838248),
            (:sun_planet, 2, 0.9, 0.5, 0.1, -2, 0.3, 0.22000000549603366, -1.2200000054960336),
            (:ring_planet, 3, 0.8, 0.2, 0.05, 1.5, -0.4, -0.17166666681822149, -0.8283333331817785),
            (:ring_planet, 3, 0.8, 0.2, 0.05, -1.5, -0.4, -0.4716666641089889, -0.5283333358910111),
            (:planet_planet, 1.5, 0.85, 0.3, 0.02, 0.7, 0.1, 0.7963126565577074, -1.7963126565577074),
            (:sun_planet, 2, 0.9, 0.5, 0, 0.31, 0.3, 0.49933028319213213, -1.4993302831921322),
        )
        for (kind, ratio, efficiency, power_threshold_W, viscous_N_m_s_rad, loss_speed_rad_s,
                carrier_speed_rad_s, expected_loss_N_m, expected_carrier_N_m) in cases
            mesh = PlanetaryMesh(; kind, ratio, friction_model=:constant, efficiency, power_threshold_W,
                viscous_N_m_s_rad)
            loss_N_m, carrier_N_m, _ = planetary_static_outputs(mesh, loss_speed_rad_s, carrier_speed_rad_s)
            @test abs(loss_N_m - expected_loss_N_m) <= 1e-12
            @test abs(carrier_N_m - expected_carrier_N_m) <= 1e-12
        end
    end

    @testset "5. 무손실 동력 보존" begin
        for (kind, ratio) in zip(kinds, (2, 3, 1.5))
            mesh = PlanetaryMesh(; kind, ratio, friction_model=:none, viscous_N_m_s_rad=0)
            loss_speed_rad_s = 1.5
            carrier_speed_rad_s = -0.4
            loss_N_m, carrier_N_m, free_speed_rad_s =
                planetary_static_outputs(mesh, loss_speed_rad_s, carrier_speed_rad_s)
            powers_W = (loss_N_m * loss_speed_rad_s, carrier_N_m * carrier_speed_rad_s, 1 * free_speed_rad_s)
            @test abs(sum(powers_W)) <= 1e-12 * max(1, maximum(abs, powers_W))
        end
    end

    @testset "6. 해석 Jacobian" begin
        for kind in kinds, friction_model in (:none, :constant, :temperature)
            mesh = PlanetaryMesh(; kind, ratio=2, friction_model, efficiency=0.9,
                power_threshold_W=0.5, viscous_N_m_s_rad=0.01)
            has_heat = friction_model === :temperature
            @test component_internals(mesh) == 2
            @test component_states(mesh) == component_inputs(mesh) == component_outputs(mesh) == 0
            @test component_guards(mesh) == (has_heat ? 3 : 0)
            @test is_linear(mesh) == (friction_model === :none)
            @test guard_directions(mesh) == (has_heat ? (0, 0, 0) : ())
            modes = has_heat ? (1, 2) : (0,)
            # 마지막 점은 4 t_L w/p_th = 4 · 0.75 · 0.05/0.5 = 0.3이다.
            for mode in modes, w in (1.2, -0.8, 0.05)
                speeds = kind === :ring_planet ? (0.3, 0.3 + w, -0.5) : (0.3, -0.5, 0.3 + w)
                torques = kind === :ring_planet ? (0.75, -1.1) : (-1.1, 0.75)
                T = mode == 1 ? 290.0 : 310.0
                z = has_heat ? [speeds..., T, torques...] : [speeds..., torques...]
                _, analytic = planetary_local_evaluation(mesh, mode, z)
                difference = planetary_difference_jacobian(mesh, mode, z)
                @test all(abs.(analytic .- difference) .<= 1e-6 .* max.(1.0, abs.(analytic)))
            end
        end
    end

    @testset "7. 효율표 구간 모드" begin
        mesh = PlanetaryMesh(; kind=:sun_planet, ratio=2, friction_model=:temperature)
        view = planetary_local_view(mesh)
        cases = ((3, 279, 0), (0, 280, 0), (1, 280, 1), (0, 290, 1), (0, 300, 2),
            (1, 300 + 1e-8, 1), (1, 301, 2), (0, 330, 3))
        @test initial_mode(mesh) == 0
        for (mode, T, expected) in cases
            point = NetworkPoint([0.0, 0.0, 0.0, T, 0.0, 0.0], Float64[], Float64[], 0.0)
            @test settled_mode(mesh, view, point, mode) == expected
            g = zeros(3)
            guards!(g, mesh, view, point, expected)
            @test g == [T - 280, T - 300, T - 320]
        end
        expected_modes = ((1, 0, 0), (0, 2, 1), (2, 1, 3), (3, 3, 2))
        for mode in 0:3, guard in 1:3
            @test next_mode(mesh, mode, guard) == expected_modes[mode + 1][guard]
        end
        efficiency, _ = NuriNetwork.planetary_efficiency(mesh, 310.0, 1)
        @test efficiency ≈ 0.875
    end

    @testset "8. 손 조립과 합성 부품 일치" begin
        ndf = NDF(; relative_tolerance=1e-8, absolute_tolerance=1e-11)
        for name in PLANETARY_MODELS, method in (example_method, ndf)
            _, composite = planetary_records(name, method)
            _, hand = planetary_records(name, method; assembly=:hand)
            @test composite.t == hand.t
            @test composite.outputs == hand.outputs
            @test composite.events == hand.events
        end
    end

    @testset "9. 기준해와 사건 수" begin
        for name in PLANETARY_MODELS
            reference = planetary_reference(name)
            actual, result = planetary_records(name, accurate_method)
            @test planetary_relative_error(reference, actual) <= PLANETARY_REFERENCE_LIMITS[Symbol(name)][1][3]
            @test length(result.events) == PLANETARY_EVENT_COUNTS[Symbol(name)]
        end
    end

    @testset "10. 희소·조밀 회로망" begin
        for name in PLANETARY_MODELS
            _, sparse = planetary_records(name, accurate_method; linear_solver=:sparse)
            _, dense = planetary_records(name, accurate_method; linear_solver=:dense)
            @test sparse.t == dense.t
            for block_name in dense.names
                expected = dense.outputs[block_name]
                actual = sparse.outputs[block_name]
                @test maximum(abs, actual - expected) <= 1e-10 * max(1, maximum(abs, expected))
            end
            @test length(sparse.events) == length(dense.events)
        end
    end

    @testset "11. CLI 키와 API 일치" begin
        pg3_path = joinpath(REPO, "examples", "system", "planetary_gear.toml")
        _, pg3_api = planetary_records("PG3", example_method)
        @test run_case(load_case(pg3_path)) == pg3_api
        dp1_gear = """
            [[block.component]]
            name = "pg"
            type = "double_pinion_planetary_gear"
            nodes = ["C", "S", "R"]
            rs_ratio = 3
            popi_ratio = 1.2
            friction_model = "constant"
            efficiency = [0.95, 0.93, 0.97]
            pwr_thr = [0.5, 0.5, 0.5]
            mu_visc = [0.01, 0.02, 0.005]
            model_inertia = true
            sun_inertia = 0.002
            sun_radius = 0.03
            ring_inertia = 0.01
            carrier_inertia = 0.005
            inner_planet_inertia = 1e-4
            inner_planet_mass = 0.1
            inner_planet_radius = 0.015
            outer_planet_inertia = 2e-4
            outer_planet_mass = 0.15
            outer_planet_radius = 0.02
            """
        st1_gear = """
            [[block.component]]
            name = "sp"
            type = "sun_planet"
            nodes = ["C", "Pi", "S", "H"]
            ratio = 0.6
            friction_model = "thermal"
            temperature_TLU = [280, 300, 320, 340]
            efficiency_TLU = [0.95, 0.9, 0.85, 0.8]
            pwr_thr = 0.5
            mu_visc = 0.01
            thermal_mass = 1
            temperature = 299
            [[block.component]]
            name = "pp"
            type = "planet_planet"
            nodes = ["C", "Po", "Pi", "H"]
            ratio = 1.3
            friction_model = "thermal"
            temperature_TLU = [280, 300, 320, 340]
            efficiency_TLU = [0.98, 0.95, 0.92, 0.9]
            pwr_thr = 0.5
            mu_visc = 0.02
            thermal_mass = 1.5
            temperature = 299
            [[block.component]]
            name = "rp"
            type = "ring_planet"
            nodes = ["C", "Po", "R", "H"]
            ratio = 4
            friction_model = "thermal"
            temperature_TLU = [280, 300, 320, 340]
            efficiency_TLU = [0.97, 0.94, 0.9, 0.85]
            pwr_thr = 0.5
            mu_visc = 0.005
            thermal_mass = 2
            temperature = 299
            [[block.component]]
            name = "gj_Pi"
            type = "inertia"
            nodes = ["Pi"]
            inertia = 1e-4
            [[block.component]]
            name = "gj_Po"
            type = "inertia"
            nodes = ["Po"]
            inertia = 2e-4
            """
        for (name, gear_text) in (("DP1", dp1_gear), ("ST1", st1_gear))
            _, api = planetary_records(name, example_method)
            @test run_planetary_case_text(planetary_case_text(name, gear_text)) == api
        end
        invalid_gear = replace(dp1_gear, "friction_model = \"constant\"" => "friction_model = \"viscous\"")
        @test_throws "unknown gear friction model viscous; available: none, constant, thermal" run_planetary_case_text(
            planetary_case_text("DP1", invalid_gear))
    end
end
