# NuriHeat3D의 공개 API와 주제별 구현 파일을 연결한다.
# 잘린 칸 (옥트리) 위 3D 열전도: 정상·비정상, 목표 기준 세분화, defeaturing 영향 추정.
module NuriHeat3D

using LinearAlgebra
using SparseArrays
import NuriCore
# l2_error는 NuriCore의 함수에 Q1 공간 메서드를 더한다 (두 패키지를 함께 써도 이름이 겹치지 않게).
import NuriCore: l2_error
using NuriGeometry
import NuriGeometry: Point3, point3, add3, sub3, scale3, dot3, norm3, cross3, surface_tolerance_m
using NuriGrid3D
import NuriGrid3D
# 잘린 칸의 적분은 NuriGrid3D에 있다 (구조 해석과 함께 쓴다).
import NuriGrid3D: ImplicitRegion, ElementQuadrature, element_quadrature, volume_measure, surface_measure, cube_vertex_offset
import NuriGrid3D: localize_region, accelerate_shape, touching_region

export IncompleteCholesky, incomplete_cholesky, solve_spd, LinearSolveStats
export ImplicitRegion
export volume_measure, surface_measure
export q1_shape_values, q1_shape_gradients, Q1Space, free_count, node_count, element_count
export locate_element, evaluate_field, expand_solution
export BoundarySelector, AllBoundary, RegionSelector, PredicateSelector
export ThermalBoundaryCondition, TemperatureBC, HeatFluxBC, ConvectionBC, RadiationBC, CavityRadiationBC, STEFAN_BOLTZMANN
export HeatProblem3D, with_shape, boundary_condition_at, reference_temperature, boundary_partitions
export TimedValue, load_in_time
export HeatAssembly, AssemblySpace, link_heat
export HeatOperator, assemble_operator, assemble_load, DEFAULT_NITSCHE_PENALTY
export heat_octree, uniform_heat_octree
export HeatSolution, solve_steady, TransientHeatResult, solve_transient, TimeStepChange, change_share
export SurfaceExchange, solve_exchange, exchange_temperatures, boundary_heat, write_heat_vtk
export l2_error, h1_seminorm_error, observed_orders
export RegionAverageTemperature, goal_weights, GoalEvaluation, goal_rise, evaluate_goal
export recovered_gradients, gradient_recovery_errors, goal_indicators, dorfler_marking
export AdaptiveStep, AdaptiveResult, solve_goal_adaptive, conservative_goal_error
export FeatureImpactEstimate, buffa_estimator, evaluate_field_near, feature_impact
export DefeaturingPlan, plan_defeaturing_by_impact!
export Heat3DCaseResult, Heat3DMeshSettings, decide_heat3d_mesh!, boundary_condition_from_table
export heat3d_problem_from_case, run_heat3d_case, heat3d_summary
export temperature_extremes, surface_temperature, surface_temperatures, TemperatureChange, coarser_temperature_change

include("linear_solver.jl")
include("q1_space.jl")
include("heat_problem.jl")
include("assembly.jl")
include("heat_mesh.jl")
include("time_values.jl")
include("cavity_radiation.jl")
include("radiation.jl")
include("solvers.jl")
include("surface_exchange.jl")
include("errors.jl")
include("goals.jl")
include("goal_refinement.jl")
include("defeaturing_impact.jl")
include("defeaturing_plan.jl")
include("time_stepping.jl")
include("heat_assembly.jl")
include("case_solver.jl")
include("heat_assembly_case.jl")
include("temperature_field.jl")
include("temperature_check.jl")
include("precompile_workload.jl")

end
