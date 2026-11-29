# 시제품의 부품 추가 순서와 입력 연결 순서로 K1~K4 회로를 만든다.
module MagneticFixtures

using NuriNetwork
using NuriSystem

export build_magnetic_system, magnetic_stop_s, magnetic_reference, magnetic_relative_error

const MAGNETIC_STOP_S = (K1=5e-4, K2=1.0, K3=1.0, K4=1.0)

"""
    magnetic_stop_s(name)

K1~K4의 적분 구간 0 ≤ t ≤ t_end에서 끝 시각 t_end [s]를 반환한다.
"""
magnetic_stop_s(name) = getproperty(MAGNETIC_STOP_S, Symbol(name))

function add_magnetic_ramp!(system, name, initial_value, slope)
    slope_name = name * "_slope"
    add_block!(system, slope_name, Constant(slope))
    add_block!(system, name, Integrator(initial_value))
    connect!(system, (slope_name, 1), (name, 1))
    return nothing
end

"""
    build_magnetic_system(name)

절점의 자속 보존식 Σφ = 0을 푸는 K1~K4 시스템을 만든다.
K1은 변환기의 dφ/dt = −Δv/Nw를 적분한다. 출력은 각 회로의 센서 세 개다.
"""
function build_magnetic_system(name)
    network = PhysicalNetwork()
    system = BlockSystem()
    input_name = nothing
    if name == "K1"
        # 기록 순서에 맞춰 전류, 자속, 기자력 센서를 먼저 추가한다.
        add_component!(network, "I", CurrentSensor(), "e2", "e3")
        add_component!(network, "Flux", FluxSensor(), "m1", "m2")
        add_component!(network, "MMF", MMFSensor(), "m2", "m3")
        add_component!(network, "V", DCVoltageSource(1.0), "e1", "ground")
        add_component!(network, "R", Resistor(10.0), "e1", "e2")
        add_component!(network, "Coil", ElectromagneticConverter(; turns=100), "e3", "ground", "m1", "ground")
        add_component!(network, "Gap", Reluctance(; gap_length_m=1e-3, area_m2=1e-4), "m2", "m3")
        add_component!(network, "Core", FundamentalReluctance(; reluctance_1_H=2e6), "m3", "ground")
    elseif name == "K2" || name == "K3"
        add_component!(network, "Flux", FluxSensor(), "m1", "m2")
        add_component!(network, "MMF1", MMFSensor(), "m1", "ground")
        add_component!(network, "MMF2", MMFSensor(), "m3", "ground")
        if name == "K2"
            add_component!(network, "PM", PermanentMagnet(), "m1", "ground")
            add_component!(network, "VarRel", VariableReluctance(; area_m2=1e-4), "m2", "m3")
            add_component!(network, "Core", FundamentalReluctance(; reluctance_1_H=1e6), "m3", "ground")
            input_name = "X_in"
            add_magnetic_ramp!(system, input_name, 1e-3, 2e-3)
        else
            magnet = PermanentMagnet(; parameterization=:br_and_hc, coercivity_A_m=9e5)
            add_component!(network, "PM", magnet, "m1", "ground")
            add_component!(network, "Src", ControlledMMFSource(), "m3", "m2")
            add_component!(network, "Core", FundamentalReluctance(; reluctance_1_H=2e6), "m3", "ground")
            input_name = "mmf_in"
            add_magnetic_ramp!(system, input_name, 100.0, 200.0)
        end
    elseif name == "K4"
        add_component!(network, "Flux", FluxSensor(), "m1", "m2")
        add_component!(network, "MMF1", MMFSensor(), "m1", "ground")
        add_component!(network, "Flux2", FluxSensor(), "m5", "m6")
        add_component!(network, "FS", FluxSource(; flux_Wb=5e-6), "m1", "ground")
        add_component!(network, "CFS", ControlledFluxSource(), "m1", "ground")
        magnet = PermanentMagnet(; parameterization=:mu_and_hc, relative_permeability=1.1, coercivity_A_m=8e5)
        add_component!(network, "PM", magnet, "m1", "ground")
        add_component!(network, "Core", FundamentalReluctance(; reluctance_1_H=1e6), "m2", "ground")
        add_component!(network, "MMFSrc", MMFSource(; mmf_A=50), "m5", "ground")
        add_component!(network, "Core2", FundamentalReluctance(; reluctance_1_H=1e6), "m6", "ground")
        input_name = "phi_in"
        add_magnetic_ramp!(system, input_name, 0.0, 5e-6)
    else
        throw(ArgumentError("unknown magnetic model $name"))
    end
    add_block!(system, "net", NetworkBlock(network))
    if input_name !== nothing
        connect!(system, (input_name, 1), ("net", 1))
    end
    return system
end

"""
    magnetic_reference(name; simscape=false)

기록 시각 t [s]와 센서 출력 y(t) 세 개를 기준 CSV에서 읽는다.
출력 행렬의 행은 센서, 열은 기록 시각 순이다.
"""
function magnetic_reference(name; simscape=false)
    prefix = simscape ? "simscape_magnetic" : "magnetic_reference"
    path = joinpath(@__DIR__, "data", "$(prefix)_$name.csv")
    rows = readlines(path)[2:end]
    records = Matrix{Float64}(undef, 4, length(rows))
    for (i, row) in enumerate(rows)
        records[:, i] = parse.(Float64, split(row, ','))
    end
    return (times_s=records[1, :], outputs=records[2:4, :])
end

"""
    magnetic_relative_error(outputs, reference)

세 출력의 상대 오차 중 가장 큰 값 maxⱼ(maxᵢ |yⱼᵢ − y_ref,ⱼᵢ| / maxᵢ |y_ref,ⱼᵢ|)를 반환한다.
"""
function magnetic_relative_error(outputs, reference)
    worst = 0.0
    for row in axes(reference, 1)
        reference_row = view(reference, row, :)
        scale = maximum(abs, reference_row)
        error = maximum(abs, view(outputs, row, :) .- reference_row)
        worst = max(worst, error / scale)
    end
    return worst
end

end
