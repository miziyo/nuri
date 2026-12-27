# Simscape 공식 예제의 넷리스트를 Nuri 케이스로 옮겨 풀고 Simscape 결과와 견준다.
module SimscapeExamples

using DelimitedFiles
using LinearAlgebra
using Statistics: median

using NuriCore
using NuriDiagram
using NuriNetwork
using NuriSystem
using TOML

include("expressions.jl")
include("netlist.jl")
include("bipolar_equation.jl")
include("component_blocks.jl")
include("electrical_blocks.jl")
include("fem_machine_examples.jl")
include("constant_motor_examples.jl")
include("motor_meter.jl")
include("receiver_examples.jl")
include("unipolar_examples.jl")
include("junction_examples.jl")
include("fixed_mosfet.jl")
include("push_pull_example.jl")
include("battery_blocks.jl")
include("driveline_blocks.jl")
include("ssc_syntax.jl")
using .SscSyntax
include("ssc_component.jl")
include("custom_blocks.jl")
include("convert.jl")
include("initial_positions.jl")
include("bus_signals.jl")
include("drive_limits.jl")
include("simulink_blocks.jl")
include("compare.jl")

end
