# 작업 폴더 lib_electrical (Simscape Electrical, Simscape Battery)의 블록 파일을 연결한다.
# 이 작업 폴더의 스레드만 이 파일을 고친다. include와 export만 쓴다.

include("parameter_checks.jl")

# 작업 300: 수동 소자 기본.
include("variable_passives.jl")
include("nonlinear_loads.jl")
include("incandescent_lamp.jl")
include("case_registry_300.jl")

export VariableCapacitor, VariableInductor, Potentiometer, potentiometer_resistances
export ConstantCurrentLoad, ConstantPowerLoad, Varistor, load_current
export IncandescentLamp, lamp_resistance_Ohm
