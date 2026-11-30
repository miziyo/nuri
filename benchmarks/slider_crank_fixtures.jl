# Slider-Crank 시험 모델 SC1, SC2와 기준 출력이다.
module SliderCrankFixtures

using NuriNetwork
using NuriSystem

include("dependent_state_fixtures.jl")
using .DependentStateFixtures: TracedNetwork, dependent_count

export slider_crank_block, slider_crank_system, traced_slider_crank, dependent_count,
    slider_crank_outputs, slider_crank_reference, slider_crank_simscape, slider_crank_relative_error
export SLIDER_CRANK_STOP_S, SLIDER_CRANK_STEPS

const SLIDER_CRANK_STOP_S = 2.0
const SLIDER_CRANK_STEPS = 100

"""
    slider_crank_block(name; linear_solver=:auto)

SC1 또는 SC2의 회로망을 시제품 build의 부품 순서로 만든다.
SC2에서는 크랭크와 추가 관성의 각속도가 ω_C = ω = ω_J로 묶인다.
"""
function slider_crank_block(name; linear_solver=:auto)
    if name ∉ ("SC1", "SC2")
        throw(ArgumentError("unknown Slider-Crank model $name; expected SC1 or SC2"))
    end
    network = PhysicalNetwork()
    add_component!(network, "sensR", RotationalMotionSensor(), "c", "ground")
    add_component!(network, "sensT", TranslationalMotionSensor(), "s", "ground")
    crank = SliderCrank(; crank_radius_m=0.1, rod_length_m=0.25, crank_inertia_kg_m2=0.01,
        slider_stiffness_N_m=1e4, slider_damping_N_s_m=100, initial_angle_rad=π / 2)
    add_component!(network, "sc", crank, "c", "s")
    add_component!(network, "tau", ControlledTorqueSource(), "c", "ground")
    add_component!(network, "dr", RotationalDamper(; damping_N_m_s_rad=0.01), "c", "ground")
    if name == "SC1"
        add_component!(network, "m", Mass(; mass_kg=0.5), "s")
        add_component!(network, "dt", TranslationalDamper(; damping_N_s_m=2.0), "s", "ground")
    else
        add_component!(network, "J", Inertia(; inertia_kg_m2=0.02), "c")
        add_component!(network, "m", Mass(; mass_kg=0.3), "s")
        add_component!(network, "k", TranslationalSpring(; stiffness_N_m=200.0), "s", "ground")
        add_component!(network, "freeR", RotationalFreeEnd(), "c")
        add_component!(network, "freeT", TranslationalFreeEnd(), "s")
    end
    return NetworkBlock(network; linear_solver)
end

"""
    slider_crank_system(name, block)

회로망에 τ(t) = 0.05 + 0.1 sin(2πt + φ) [N·m]를 입력한다.
SC1은 φ = −π/6, SC2는 φ = 0이다.
"""
function slider_crank_system(name, block)
    # SC1은 Simscape에서 의도한 초기 상태가 유지되도록 토크 0에서 시작한다.
    phase_rad = name == "SC1" ? -π / 6 : 0.0
    system = BlockSystem()
    add_block!(system, "tau", SineWave(; amplitude=0.1, bias=0.05, frequency_Hz=1.0, phase_rad))
    add_block!(system, "net", block)
    connect!(system, ("tau", 1), ("net", 1))
    return system
end

"""
    traced_slider_crank(name)

회로망의 x(t)와 작업 공간을 기록하는 SC1 또는 SC2 시스템과 추적 블록을 반환한다.
"""
function traced_slider_crank(name)
    trace = TracedNetwork(slider_crank_block(name), Ref{NuriNetwork.NetworkWorkspace}())
    return slider_crank_system(name, trace), trace
end

"""
    slider_crank_outputs(result)

센서 출력 [ω, θ_센서, v, x_센서]를 행으로, 기록 시각을 열로 갖는 행렬을 반환한다.
"""
function slider_crank_outputs(result)
    outputs = result.outputs["net"]
    return view(outputs, (size(outputs, 1) - 3):size(outputs, 1), :)
end

function read_slider_crank_outputs(file)
    lines = readlines(joinpath(@__DIR__, "data", file))
    # 첫 열은 기록 시각 [s]이다. 출력 네 열만 읽는다.
    outputs = Matrix{Float64}(undef, 4, length(lines) - 1)
    for (i, line) in enumerate(view(lines, 2:length(lines)))
        columns = split(line, ',')
        for row in axes(outputs, 1)
            outputs[row, i] = parse(Float64, columns[row + 1])
        end
    end
    return outputs
end

"""
    slider_crank_reference(name)

128비트 BigFloat RK4의 y_ref = (16 y_{h/2} − y_h)/15에서 센서 출력 네 개를 읽는다.
"""
slider_crank_reference(name) = read_slider_crank_outputs("slider_crank_reference_$name.csv")

"""
    slider_crank_simscape(name)

Simscape ode15s의 센서 출력 [ω, θ_센서, v, x_센서]를 읽는다.
"""
slider_crank_simscape(name) = read_slider_crank_outputs("simscape_slider_crank_$name.csv")

"""
    slider_crank_relative_error(outputs, reference)

출력별 max_t |y − y_ref| / max_t |y_ref| 중 최댓값을 반환한다.
"""
function slider_crank_relative_error(outputs, reference)
    relative_error = 0.0
    for row in axes(reference, 1)
        reference_row = view(reference, row, :)
        scale = maximum(abs, reference_row)
        error = maximum(abs, view(outputs, row, :) .- reference_row)
        relative_error = max(relative_error, error / scale)
    end
    return relative_error
end

end
