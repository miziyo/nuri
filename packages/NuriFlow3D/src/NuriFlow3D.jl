# NuriFlow3D의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriFlow3D

import NuriCore
using NuriCore: ConstantSignal, SineSignal, TableSignal, AdjustableFactor, is_steady_signal, signal_period, factor_range, signal_from_table
using NuriGeometry
import NuriGeometry: add3, sub3, scale3, norm3, dot3, cross3
import NuriGrid3D
using NuriGrid3D: Octree, OctreeKey, leaf_keys, face_neighbors, refine!, balance!
using LinearAlgebra
using SparseArrays
using Printf

export StaggeredGrid, array_size, scalar_field, vector_field, interior_cells, unit_offset
export cell_center, face_center, domain_upper
export BoundaryCondition, VelocityBC, SlipBC, OutflowBC, PeriodicBC, DomainBoundaries, closed_box_boundaries
export apply_velocity_bc!, boundary_net_outflow
export BodyCoefficients, empty_body, measure_body, apply_bdim!, smoothing_kernel_zero, smoothing_kernel_first
export ConvectionScheme, QuickScheme, CentralScheme, BoundedQuickScheme, momentum_rhs!
export MultigridPoisson, solve_poisson!, apply_operator!
export BoxHeat, SideHeat, HeatPatch, side_heat_flow, buoyant_speed
export ZoneMaterial, ZoneSide, ZoneFlow, zone_mean_temperature, zone_heat_flow, run_flow3d_zones
export ViscosityModel, CrossViscosity, CarreauViscosity, PowerLawViscosity, HerschelBulkleyViscosity, PorousZone, TiltedPorousZone, add_porosity!, porous_force, PolymerModel
export FlowSimulation, stable_time_step, step!, max_divergence, run_until_steady!
export velocity_at, pressure_at, control_volume_force, surface_force, surface_moment, body_torque, surface_pressure, write_flow_vtk
export RigidMotion, MovingShape, body_displacement, body_translation_velocity, body_acceleration, body_point_velocity
export body_frame_point, swept_bounding_box, update_moving_body!, FixedBody, move_body!, update_coefficients!
export TransientForceRecorder, record_force!, run_transient!, oscillation_statistics, oscillation_diagnostics, box_momentum
export run_flow3d_octree, OctreeForceRecorder, OctreeFlowMesh, cell_count, face_count, locate_cell, refine_near_body, refine_box!
export assemble_octree_laplacian, OctreePoisson, solve_octree_poisson!, OctreeFlowSimulation
export LiquidInflowBC, OpenBC, WaveBC, AbsorbingBC, StokesWave, wave_length
export measure_curvature!, capillary_time_step
export TankMotion, SmoothCurve, liquid_center
export FloatingBody, BodyContactError, solid_properties, rotation_vector_deg, outer_liquid_volume
export plane_volume, plane_offset, slab_volume, interface_normal, FluidPair, FreeSurfaceSimulation, liquid_below_level
export liquid_volume, liquid_height, liquid_front, liquid_energy, body_pressure_force
export FreeSurfaceRecorder, record!, recorded_column, run_free_surface!, run_flow3d_free_surface
export SteadyFactor, SineFactor, ParabolicChannelProfile, FlowCaseResult, run_flow3d, run_flow3d_case, flow3d_summary
export FlowPort, SlidingWall, RotatingZone, zone_wall, FluidRegion, WallRefinement, InternalFlowSimulation, flow_levels, hydraulic_diameter, wall_distance, port_flow_rate, port_pressure, run_flow3d_internal
export InternalOctreeGrid, InternalOctreeSimulation, internal_octree, cells_to_refine, solve_refined_octree
export FluidVolume, fluid_volume, fluid_pressure, fluid_speed, fastest_point, fastest_moment, largest_reynolds, coarser_flow_change, wall_pressures
export IdealGas, GasInflow, GasOutflow, CompressibleSimulation, stable_gas_time_step, gas_state_at, gas_totals, gas_body_force, run_flow3d_compressible
export PortState, port_states, adjustable_port, set_port!
export ConstantSignal, SineSignal, TableSignal, AdjustableFactor, WallForceSampler, wall_force, InternalFlowRecorder, run_internal_transient!, port_histories, pressure_drops, start_from!, enclosed_force
export GasRadiation, add_radiation!
export HeatStorage, FlowPattern, flow_pattern, with_flow, heat_cell_volumes
export InternalHeatSolver, WallTemperatureField, wall_patches
export BodyInBox, cut_body_region, cut_body_octree, BodyForceBox, BodyForceRecorder, body_force, flows_around_body
export FixedWallTemperature, WallHeatFlux, WallConvection, HeatBoundary, HeatSolution, solve_internal_heat, temperature_at, thermal_layer_cells

include("grid.jl")
include("boundary.jl")
include("waves.jl")
include("motion.jl")
include("body.jl")
include("body_torque.jl")
include("box_viscosity.jl")
include("convection_diffusion.jl")
include("poisson.jl")
include("box_heat.jl")
include("box_porosity.jl")
include("solid_conduction.jl")
include("zone_heat.jl")
include("box_viscoelastic.jl")
include("simulation.jl")
include("forces.jl")
include("transient.jl")
include("vof_geometry.jl")
include("vof_transport.jl")
include("floating_body.jl")
include("surface_tension.jl")
include("tank_motion.jl")
include("free_surface.jl")
include("free_surface_results.jl")
include("output.jl")
include("octree_mesh.jl")
include("octree_poisson.jl")
include("octree_flow.jl")
include("octree_forces.jl")
include("turbulence_model.jl")
include("rotating_zone.jl")
include("refined_levels.jl")
include("internal_inflow_profile.jl")
include("internal_flow.jl")
include("steady_acceleration.jl")
include("internal_slanted_port.jl")
include("internal_wall_force.jl")
include("shear_stress_transport.jl")
include("internal_turbulence.jl")
include("implicit_sweeps.jl")
include("implicit_march.jl")
include("internal_octree_grid.jl")
include("internal_octree_levels.jl")
include("internal_octree_flow.jl")
include("internal_octree_refinement.jl")
include("refined_patches.jl")
include("refined_momentum.jl")
include("refined_exchange.jl")
include("refined_flow.jl")
include("internal_start.jl")
include("internal_transient.jl")
include("compressible.jl")
include("krylov.jl")
include("turbulent_heat.jl")
include("internal_heat.jl")
include("refined_heat.jl")
include("internal_heat_transient.jl")
include("internal_buoyancy.jl")
include("refined_buoyancy.jl")
include("internal_radiation.jl")
include("implicit_heat.jl")
include("internal_porosity.jl")
include("port_state.jl")
include("box_heat_case.jl")
include("box_material_case.jl")
include("case_solver.jl")
include("octree_resolution.jl")
include("octree_case.jl")
include("cut_body.jl")
include("free_surface_case.jl")
include("compressible_case.jl")
include("zone_heat_case.jl")
include("internal_flow_case.jl")
include("internal_heat_case.jl")
include("internal_sampling.jl")
include("precompile_workload.jl")

end
