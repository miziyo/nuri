# 작업 폴더 lib_electrical (Simscape Electrical, Simscape Battery)의 시험 파일을 연결한다.
# 이 작업 폴더의 스레드만 이 파일을 고친다. include만 쓴다.

include("passives.jl")
include("sources.jl")
include("polynomial_sources.jl")
include("switches.jl")
include("measurement_sensors.jl")
include("switching_devices.jl")
include("electrothermal_transducers.jl")
include("optoelectronics.jl")
include("rotary_sensors.jl")
include("signal_sensors.jl")
include("drivers_limiters.jl")
include("diodes.jl")
include("transistors.jl")
include("coupled_thermal.jl")
include("energy_sources.jl")
include("mos_capacitors.jl")
