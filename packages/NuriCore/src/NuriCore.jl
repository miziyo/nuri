# NuriCore의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriCore

export Case, l2_error, linf_error, observed_order, load_case,
       register_solver!, run_case, available_solvers, result_summary, solve_dense,
       NonlinearSolver, NewtonSolver, NonlinearSolution, ConvergenceError, solve_nonlinear,
       finite_difference_jacobian, finite_difference_jacobian!,
       LUFactorization, lu_factorize, lu_solve,
       BandedLUFactorization, banded_lu_factorize, banded_lu_solve,
       reverse_cuthill_mckee, matrix_bandwidths, column_coloring, null_space
export maximum_matching, block_triangular_form, BlockTriangularLU,
       factorize_block_triangular!, block_triangular_solve!
export SettingDecision, DecisionLog, is_auto_value, decide_setting!, decision_report
export ConstantSignal, SineSignal, TableSignal, AdjustableFactor, is_steady_signal, signal_period, factor_range, shortest_change, signal_from_table

include("errors.jl")
include("case.jl")
include("registry.jl")
include("fields.jl")
include("dense_solve.jl")
include("lu_factorization.jl")
include("qr_column_pivoted.jl")
include("matching_scaling.jl")
include("sparsity_pattern.jl")
include("banded_lu.jl")
include("block_triangular.jl")
include("nonlinear_solve.jl")
include("finite_difference.jl")
include("auto_settings.jl")
include("time_signals.jl")

end
