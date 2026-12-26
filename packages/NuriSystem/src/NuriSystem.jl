# NuriSystem의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriSystem

export Block, n_inputs, n_outputs, n_states, initial_state, has_direct_feedthrough,
       derivatives!, outputs!, Constant, Step, Gain, Sum, Product, Integrator, BlockSystem,
       add_block!, connect!, ODEMethod, Euler, Heun, RK4, simulate, SimulationResult,
       signal, evaluation_groups, register_block_type!, ThermalComponent, ThermalResistor,
       ThermalCapacitor, ThermalRadiation, heat_flow, heat_flow_derivatives,
       HeatSource, ControlledHeatSource, FixedTemperature,
       ControlledTemperature, ThermalNetwork, add_component!, add_temperature_output!,
       add_heat_flow_output!, ThermalNetworkBlock, CoSimulationBlock,
       initial_cosimulation_state, cosimulation_step!, cosimulation_outputs!,
       derivative_dependencies, output_dependencies, simulation_workspace,
       save_recording_state!, restore_recording_state!
export state_constraint_rows
export SystemStepper, advance_system!, system_outputs, collect_outputs
export Abs, Switch, Toggle, HitCrossing, LimitedSecondOrderIntegrator, RopePendulum,
       n_events, event_directions, event_terminal, event_values!, apply_event!,
       refresh_mode!, jump_mode!, start_mode!, simulation_derivatives!, SimulationEvent, event_times, event_signal
export checks_edges, after_events!, initializes_from_inputs, initialize_state!
export Ramp, SineWave, Bias, Divide, MathFunction, SignalSpecification, Terminator,
       LimitedIntegrator, TransferFunction, StateSpace, Sign, Max, Min, Saturation,
       DeadZone, ThresholdSwitch, RoundingFunction
export LookupTable
export ScatteredLookupTable
export ConstantDelay, VariableDelay, ConstantOffsetEstimator, RMSEstimator,
       HarmonicAmplitudePhaseEstimator, HarmonicRealImaginaryEstimator
export Counter, RandomNumber, UniformRandomNumber, AsynchronousSampleHold, RepeatingSequence
export DiscreteStateSpace, HysteresisRelay
export Concatenate, DotProduct, SumOfElements, Selector, ThreeElementDemux, VectorNorm, MeasurementSelectorMA
export SignalHistory, store_history!, lookup_history, prune_history!,
       records_history, record_history!, block_maximum_step_s, history_lookback_s

include("block_interface.jl")
include("cosimulation.jl")
include("signal_blocks.jl")
include("block_dependencies.jl")
include("block_events.jl")
include("signal_sources.jl")
include("signal_functions.jl")
include("signal_vectors.jl")
include("signal_edges.jl")
include("signal_linear.jl")
include("signal_discrete.jl")
include("signal_sampled.jl")
include("signal_sequence.jl")
include("signal_nonlinear.jl")
include("signal_lookup_tables.jl")
include("delaunay.jl")
include("signal_scattered_lookup_tables.jl")
include("signal_history.jl")
include("signal_delays.jl")
include("signal_estimators.jl")
include("event_signal_blocks.jl")
include("limited_second_order.jl")
include("rope_pendulum.jl")
include("thermal_components.jl")
include("thermal_network.jl")
include("thermal_network_block.jl")
include("thermal_nonlinear.jl")
include("thermal_dependencies.jl")
include("block_system.jl")
include("execution_order.jl")
include("algebraic_loop.jl")
include("simulation_events.jl")
include("ode_methods.jl")
include("simulate.jl")
include("steady_start.jl")
include("block_kernels.jl")
include("system_jacobian_pattern.jl")
include("system_state_constraints.jl")
include("simulate_bdf.jl")
include("simulate_dopri5.jl")
include("simulate_fixed_events.jl")
include("simulate_events.jl")
include("system_stepper.jl")
include("thermal_case.jl")
include("event_case.jl")
include("signal_case.jl")
include("case_solver.jl")
include("precompile_workload.jl")

end
