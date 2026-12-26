# 작업 214: lib_driveline 부품의 케이스 파일 (CLI) 등록을 확인한다.

const DRIVELINE_CASE_TYPES = ("nonlinear_rotational_spring", "nonlinear_translational_spring",
    "nonlinear_rotational_damper", "nonlinear_translational_damper", "variable_rotational_spring",
    "variable_translational_spring", "variable_rotational_damper", "variable_translational_damper",
    "torsional_spring_damper", "shock_absorber", "air_spring", "sinusoidal_torque_source", "sinusoidal_force_source",
    "sinusoidal_rotational_velocity_source", "sinusoidal_translational_velocity_source", "rotational_power_sensor",
    "translational_power_sensor", "transmission", "variable_ratio_transmission", "universal_joint",
    "torque_converter", "flexible_shaft", "limited_slip_differential", "chain_drive", "belt_drive", "belt_pulley",
    "cable", "rope_drum", "rod", "variable_inertia", "variable_mass", "unbalanced_load", "rolling_resistance",
    "road_profile", "longitudinal_vehicle", "vehicle_body", "three_axle_vehicle_body", "generic_engine",
    "motor_drive", "battery_system_level", "crankshaft", "piston", "piston_engine", "air_intake",
    "exhaust_manifold_thermal", "ignition_trigger", "bearing", "wind_turbine", "aerodynamic_propeller",
    "marine_propeller", "tire_magic_formula", "tire_simple")

@testset "214 Driveline 케이스 파일 등록" begin
    # 모든 type이 등록되어 있고 기본값으로 만들어진다.
    for kind in DRIVELINE_CASE_TYPES
        @test haskey(NuriNetwork.LANE_COMPONENT_TYPES, kind)
        params = Dict{String, Any}("name" => "part", "type" => kind, "nodes" => String[])
        component = NuriNetwork.network_component_from_params(params)
        # 여러 부품을 묶은 블록 (유연 축, 막대, 차동 등)은 CompositeComponent다. 둘 다 add_component!로 넣는다.
        @test component isa NuriNetwork.Component || component isa NuriNetwork.CompositeComponent
    end
    # Simscape 이름의 키가 키워드로 간다.
    params = Dict{String, Any}("name" => "t", "type" => "transmission", "nodes" => ["b", "f"],
        "gear_ratios" => [3.0, 1.5, 1.0], "reverse_ratio" => -2.5, "t_friction" => 500.0, "t_locked" => 800.0)
    transmission = NuriNetwork.network_component_from_params(params)
    @test transmission.gear_ratios == [3.0, 1.5, 1.0]
    @test transmission.slip_torque_N_m == 500.0
    pulley = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "p", "type" => "belt_pulley",
        "nodes" => ["s", "a", "b", "c"], "r_pulley" => 0.2, "belt_direction" => "same", "friction_model" => "continuous"))
    @test pulley isa BeltPulley
    @test pulley.radius_m == 0.2
    crank = NuriNetwork.network_component_from_params(Dict{String, Any}("name" => "c", "type" => "crankshaft",
        "nodes" => ["f"], "numCyls" => 4))
    @test crank.cylinders == 4
    # 케이스 파일 회로망 경로: 토크 원천 → 기어 변속기 → 관성. 기어 입력은 회로망 입력 1이다.
    network_params = Dict{String, Any}("name" => "net", "type" => "physical_network", "component" => [
        Dict{String, Any}("name" => "source", "type" => "sinusoidal_rotational_velocity_source",
            "nodes" => ["b", "ground"], "offset" => 100.0, "amplitude" => 0.0),
        Dict{String, Any}("name" => "gearbox", "type" => "transmission", "nodes" => ["b", "f"]),
        Dict{String, Any}("name" => "load", "type" => "inertia", "nodes" => ["f"], "inertia" => 1.0),
        Dict{String, Any}("name" => "sensor", "type" => "rotational_motion_sensor", "nodes" => ["f", "ground"])])
    block = NuriNetwork.physical_network_from_params(network_params)
    @test NuriSystem.n_inputs(block) == 1
    # 모르는 키는 오류다.
    unknown = Dict{String, Any}("name" => "c", "type" => "cable", "nodes" => ["a", "b"], "spring" => 1.0)
    @test_throws ArgumentError NuriNetwork.network_component_from_params(unknown)
end
