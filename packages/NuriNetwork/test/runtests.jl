# 분야 공통 조립, 전기 부품, 사건, CLI와 회로망 작업 공간을 검증한다.
module NuriNetworkTests

using Test
using LinearAlgebra
using NuriCore: load_case, run_case, result_summary
using NuriNetwork
using NuriODE: DormandPrince
using NuriSystem

const REPO = normpath(joinpath(@__DIR__, "..", "..", ".."))
include(joinpath(REPO, "benchmarks", "electrical_network_fixtures.jl"))
using .ElectricalNetworkFixtures

include("assembly.jl")
include("circuits.jl")
include("electrical_twoports.jl")
include("electrical_variable.jl")
include("interface.jl")
include("dependent_states.jl")
include("dependent_state_scaling.jl")
include("mechanical.jl")
include("multibody_interfaces.jl")
include("ab_rotational.jl")
include("pb_translational.jl")
include("ab_pb_friction_stop.jl")
include("ab_pb_actuator.jl")
include("wheel_axle_ab_pb.jl")
include("cam_follower_ab_pb.jl")
include("isothermal_liquid_basic.jl")
include("thermal_liquid_basic.jl")
include("thermal_liquid_pipe.jl")
include("gas_basic.jl")
include("gas_pipe.jl")
include("moist_air_basic.jl")
include("moist_air_sensors.jl")
include("moist_air_sources.jl")
include("moist_air_moisture_sources.jl")
include("moist_air_pipe_converters.jl")
include("two_phase_basic.jl")
include("two_phase_sensors.jl")
include("two_phase_sources.jl")
include("two_phase_pipe_converters.jl")
include("pipe_il.jl")
include("il_converters.jl")
include("hydraulic.jl")
include("hydraulic_converters.jl")
include("mechanisms.jl")
include("slider_crank.jl")
include("sparse_network.jl")
include("thermal.jl")
include("magnetic.jl")
include("reluctance_actuator.jl")
include("friction_stop.jl")
include("hard_stop_impact.jl")
include("friction_clutches.jl")
include("drum_brakes.jl")
include("disc_brake.jl")
include("detents.jl")
include("cone_clutch.jl")
include("clutch_threshold_guard.jl")
include("dog_clutch.jl")
include("backlash_dog_clutch.jl")
include("modal_dog_clutch.jl")
include("friction_dog_clutch.jl")
include("friction_clutch_settling.jl")
include("network_robustness.jl")
include("cone_band.jl")
include("synchronizer.jl")
include("planetary_gears.jl")
include("gear_losses.jl")
include("gear_load_efficiency.jl")
include("gear_backlash.jl")
include("recording.jl")
include("dependent_state_drift.jl")
include("lane_registry.jl")

# 라이브러리 작업 폴더의 시험 (docs/lanes/README.md).
include("lib_driveline/index.jl")
include("lib_electrical/index.jl")
include("lib_fluid_valves/index.jl")
include("lib_fluid_systems/index.jl")

end
