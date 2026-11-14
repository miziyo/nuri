# NuriHeat의 공개 API와 주제별 구현 파일을 연결한다.
# 구현은 아래 include 순서대로 정의된다.
module NuriHeat

export UniformGrid1D, cell_centers, SteadyHeat1D, solve, solve_tridiagonal
export assemble, TransientHeat1D, TimeIntegrator, ExplicitEuler, ImplicitEuler, CrankNicolson, theta
export advance_heat, HeatRodBlock

include("grid.jl")
include("tridiagonal.jl")
include("steady.jl")
include("time_integrators.jl")
include("transient.jl")
include("case_solvers.jl")
include("rod_block.jl")

end
