# 작업 폴더 lib_fluid_systems (Simscape Fluids, Fluids (Hydraulics)의 관·작동기·펌프·탱크·열교환기·인터페이스)의 시험 파일을 연결한다.
# 이 작업 폴더의 스레드만 이 파일을 고친다. include만 쓴다.

include("il_fittings.jl")
include("tl_fittings.jl")
include("gas_moist_air_fittings.jl")
include("pipe_bends.jl")
include("il_pipes.jl")
include("il_machines.jl")
include("tl_pipes.jl")
include("il_variable_machines.jl")
include("tl_machines.jl")
include("tl_variable_machines.jl")
include("il_accumulators.jl")
include("tl_accumulators.jl")
include("gas_liquid_tanks.jl")
include("il_actuators.jl")
include("rotating_actuators.jl")
include("cylinder_friction.jl")
