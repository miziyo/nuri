# NuriFlow3D의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriFlow3D

import NuriCore
using NuriGeometry
using Printf

export StaggeredGrid, array_size, scalar_field, vector_field, interior_cells, unit_offset
export cell_center, face_center, domain_upper
export BoundaryCondition, VelocityBC, SlipBC, OutflowBC, DomainBoundaries, closed_box_boundaries
export apply_velocity_bc!, boundary_net_outflow
export BodyCoefficients, empty_body, measure_body, apply_bdim!, smoothing_kernel_zero, smoothing_kernel_first
export ConvectionScheme, QuickScheme, CentralScheme, momentum_rhs!
export MultigridPoisson, solve_poisson!, apply_operator!
export FlowSimulation, stable_time_step, step!, max_divergence, run_until_steady!
export velocity_at, pressure_at, control_volume_force, surface_force, surface_moment, surface_pressure, write_flow_vtk
export RigidMotion, MovingShape, body_displacement, body_translation_velocity, body_acceleration, body_point_velocity
export body_frame_point, swept_bounding_box, update_moving_body!, move_body!, update_coefficients!
export TransientForceRecorder, record_force!, run_transient!, oscillation_statistics, box_momentum
export SteadyFactor, SineFactor, ParabolicChannelProfile, FlowCaseResult, run_flow3d, run_flow3d_case, flow3d_summary

include("grid.jl")
include("boundary.jl")
include("motion.jl")
include("body.jl")
include("convection_diffusion.jl")
include("poisson.jl")
include("simulation.jl")
include("forces.jl")
include("transient.jl")
include("output.jl")
include("case_solver.jl")

end
