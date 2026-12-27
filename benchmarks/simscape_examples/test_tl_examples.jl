# 합성 회로로 열액체 부품의 케이스 키, 단자 순서, 지원하지 않는 초기 조건을 검사한다.
module ThermalLiquidExampleTests

using Test
using TOML
include("SimscapeExamples.jl")
const Examples = SimscapeExamples

choice(value) = "option.$value = $value (option) [1]"

function component(folder, name, library, settings, ports)
    model = basename(folder)
    path = "$model/$name"
    open(joinpath(folder, model * ".netlist.txt"), "w") do io
        println(io, "## 블록")
        println(io, "### $path")
        println(io, "library: SimscapeFluids_lib/$library")
        for (key, value) in settings
            println(io, "  $key: $value")
        end
        for (index, port) in enumerate(ports)
            println(io, "  $port: n$index")
        end
    end
    netlist = Examples.read_netlist(folder)
    block = netlist.blocks[path]
    @test first.(block.ports) == ports
    return netlist, block
end

function converted(netlist, block)
    type = Examples.component_name(Examples.title(block))
    warnings = String[]
    params = Examples.component_parameters(netlist, block, type, warnings)
    @test isempty(warnings)
    data = TOML.parse(sprint(TOML.print, params))
    @test data == params
    return Examples.fit_component(data)
end

function reject(netlist, block, key, value)
    other = deepcopy(block)
    other.parameters[key] = value
    @test_throws Examples.UnsupportedBlock converted(netlist, other)
end

@testset "열액체 회로의 설정과 단자" begin
    mktempdir() do root
        folder = mkdir(joinpath(root, "Thermal"))
        @testset "축압기는 부피 또는 압력을 초기 조건으로 쓴다" begin
            data = Dict("capacity" => "0.014 [m^3]", "dead_volume" => "0.0004 [m^3]",
                "p_precharge_gauge" => "0.03 [MPa]", "k_sh" => "1.2 [1]", "area" => "0.018 [m^2]",
                "stiff_coeff" => "2000 [MPa/m^3]", "damping_coeff" => "1500 [s*MPa/m^6]",
                "liquid_volume" => "0.0035 [m^3] (specify off, High)",
                "p_I" => "0.21 [MPa] (specify off, None)",
                "liquid_mass" => "3.5 [kg] (specify off, None)", "T_I" => "291 [K] (specify off, High)")
            netlist, block = component(folder, "accumulator",
                "Thermal Liquid/Tanks & Accumulators/Gas-Charged Accumulator (TL)", data, ["R1", "R2"])
            params, shape = converted(netlist, block)
            @test params["type"] == "gas_charged_accumulator_tl"
            @test length(shape.ports) == 2
            @test params["initial_liquid_volume_m3"] ≈ 0.0035
            @test !haskey(params, "initial_pressure_Pa")
            @test params["initial_temperature_K"] == 291
            @test params["precharge_gauge_Pa"] ≈ 3e4
            @test params["stiffness_Pa_m3"] ≈ 2e9
            @test params["damping_Pa_s_m6"] ≈ 1.5e9
            reject(netlist, block, "liquid_mass", "1 [kg] (specify on, High)")
            reject(netlist, block, "p_I", "2 [bar] (specify on, High)")
            reject(netlist, block, "liquid_volume", "0.001 [m^3] (specify off, None)")
            reject(netlist, block, "T_I", "290 [K] (specify on, Low)")
            block.parameters["liquid_volume"] = "0.004 [m^3] (specify off, None)"
            block.parameters["p_I"] = "0.24 [MPa] (specify on, High)"
            params, _ = converted(netlist, block)
            @test params["initial_pressure_Pa"] ≈ 240000
            @test !haskey(params, "initial_liquid_volume_m3")
        end

        @testset "관마다 다른 길이와 초기 상태를 옮긴다" begin
            data = Dict("num_segments" => "1 [1]", "dynamic_compressibility" => "1 [1]", "inertia" => "0 [1]",
                "cross_section_geometry" => choice("Custom"), "elevation_spec" => choice("constant"),
                "elevation_gain" => "0 [m]", "gravity_spec" => choice("constant"), "pressure_loss_spec" => "1 [1]",
                "local_pressure_loss_spec" => choice("AggregateLength"), "roughness_spec" => choice("Custom"),
                "wall_spec" => "1 [1]", "thermal_expansion" => "false = 0 [1]", "heat_transfer_spec" => "1 [1]",
                "pipe_length" => "16 [m]", "area" => "0.012 [m^2]", "Dh" => "0.14 [m]",
                "length_add" => "0.9 [m]", "roughness" => "0.02 [mm]", "Re_lam" => "2100 [1]",
                "Re_tur" => "4700 [1]", "shape_factor" => "66 [1]", "Nu_lam" => "3.8 [1]",
                "p0_vec" => "0.15 [MPa]", "T0_vec" => "289 [K]", "mdot0" => "0.09 [kg/s]",
                "p_nominal" => "1 [bar]", "T_nominal" => "292 [K]")
            netlist, block = component(folder, "long", "Thermal Liquid/Pipes & Fittings/Pipe (TL)", data, ["L1", "L2", "R1"])
            params, shape = converted(netlist, block)
            @test params["length"] == 16
            @test params["roughness"] ≈ 2e-5
            @test params["p0"] ≈ 1.5e5
            @test params["T0"] == 289
            @test params["dynamic_compressibility"]
            @test !params["inertia"]
            @test Examples.port_roles("pipe_tl", shape, 3, block, params) == [(:node, 1), (:node, 3), (:node, 2)]
            block.parameters["pipe_length"] = "2.5 [m]"
            shorter, _ = converted(netlist, block)
            @test shorter["length"] == 2.5
            @test params["length"] == 16
            reject(netlist, block, "wall_spec", "2 [1]")
            reject(netlist, block, "num_segments", "2 [1]")
            reject(netlist, block, "p0_vec", "[1 2] [bar]")
            reject(netlist, block, "T0_vec", "true = 1 [1]")
            reject(netlist, block, "elevation_gain", "1 [m]")
            reject(netlist, block, "roughness_spec", choice("Commercial"))
            delete!(block.parameters, "pipe_length")
            @test_throws Examples.UnsupportedBlock converted(netlist, block)
        end

        @testset "펌프의 회전수와 점도는 SI 값으로 옮긴다" begin
            data = Dict("loss_spec" => "1 [1]", "supplied_range_check" => "0 [1]",
                "pump_mode_check" => choice("none"), "pressure_check" => choice("none"),
                "displacement" => "1.9e-5 [m^3/rad]", "area" => "0.012 [m^2]", "omega_nominal" => "1200 [rpm]",
                "p_nominal" => "2.5 [bar]", "mu_nominal" => "1.1 [cP]", "vol_eff_nominal" => "0.94 [1]",
                "mech_eff_nominal" => "0.91 [1]", "no_load_torque" => "0.055 [N*m]",
                "pressure_threshold" => "0.002 [MPa]", "omega_threshold" => "8 [rad/s]")
            netlist, block = component(folder, "pump", "Thermal Liquid/Pumps & Motors/Fixed-Displacement Pump (TL)",
                data, ["L1", "L2", "R1", "R2"])
            params, shape = converted(netlist, block)
            @test params["nominal_viscosity_Pa_s"] ≈ 1.1e-3
            @test params["nominal_speed_rad_s"] ≈ 40π
            @test params["nominal_pressure_Pa"] == 250000
            @test params["pressure_threshold_Pa"] == 2000
            @test length(shape.ports) == 4
            reject(netlist, block, "loss_spec", "2 [1]")
            reject(netlist, block, "pressure_check", choice("error"))
        end

        @testset "열교환기 Q와 H2를 같은 마디로 쓰지 않는다" begin
            data = Dict("hex_type" => "1 [1]", "wall_thermal_mass" => "false = 0 [1]",
                "pressure_loss_spec_1" => "1 [1]", "heat_transfer_spec_1" => "1 [1]",
                "dynamic_compressibility_1" => "1 [1]", "heat_transfer_area_1" => "0.8 [m^2]",
                "heat_transfer_area_2" => "0.75 [m^2]", "fouling_factor_1" => "0.00012 [m^2*K/W]",
                "fouling_factor_2" => "0.00005 [m^2*K/W]", "R_wall" => "0.00032 [K/W]",
                "min_heat_coeff_1" => "3 [W/(m^2*K)]", "min_heat_coeff_2" => "0.03 [W/(m^2*K)]",
                "liquid_volume_1" => "0.012 [m^3]", "p0_1" => "0.14 [MPa]", "T0_1" => "294 [K]",
                "min_flow_area_1" => "0.013 [m^2]", "Dh_press_1" => "0.08 [m]", "Re_lam_1" => "2300 [1]",
                "Re_tur_1" => "4000 [1]", "pressure_loss_coeff_1" => "0.11 [1]", "heat_coeff_1" => "610 [W/(m^2*K)]")
            netlist, block = component(folder, "heater", "Heat Exchangers/Thermal Liquid/Heat Exchanger (TL)",
                data, ["L1", "L2", "L3", "R1", "R2", "R3"])
            params, shape = converted(netlist, block)
            @test params["area_1_m2"] == params["side_1_heat_transfer_area_m2"] == 0.8
            @test params["area_2_m2"] == 0.75
            @test params["side_1_initial_pressure_Pa"] ≈ 140000
            @test params["side_1_heat_coefficient_W_m2K"] == 610
            roles = Examples.port_roles("heat_exchanger_tl", shape, 6, block, params)
            builder = Examples.CaseBuilder(netlist)
            placed = only(Examples.place_component(builder, block, Set{String}()))
            @test placed.nodes == ["n1", "n2", "n4"]
            @test placed.inputs == [1 => "n5", 2 => "n6"]
            @test placed.outputs == ["L3" => (1:1)]
            @test builder.drivers["n3"] == (block.path, "L3")
            @test roles == [(:node, 1), (:node, 2), (:output, 1:1), (:node, 3), (:input, 1), (:input, 2)]
            reject(netlist, block, "wall_thermal_mass", "true = 1 [1]")
            reject(netlist, block, "dynamic_compressibility_1", "0 [1]")
            reject(netlist, block, "heat_transfer_spec_1", "2 [1]")
        end
    end
end

end
