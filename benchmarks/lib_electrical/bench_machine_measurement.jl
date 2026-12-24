# 작업 312k: 기계 측정 블록 3종 (Synchronous Machine Measurement, Simplified Synchronous Machine Measurement,
# Induction Machine Measurement)을 Simscape 기록에 비교한다.
#
# PC Simscape 측정 (lib_electrical_312k_probe.m의 measure_round_rotor, measure_simplified, measure_induction)은
# 기계 단자 값과 측정 블록 출력 o1, o2, ...을 함께 기록했다. 기록의 단자 값을 블록 입력으로 주고 모든 출력을 비교한다.
# 기준 (블록 정격): 동기기 둘은 555 MVA, 24 kV, 60 Hz, 극쌍 1. 유도기는 15 kVA, 220 V, 60 Hz, 극쌍 1.
# 판정: 출력마다 최대 크기 (아주 작은 출력은 1)로 나눈 오차 ≤ 1e-5.
module ElectricalMachineMeasurementBenchmark

using NuriNetwork
using Printf
using Test

const SIMSCAPE_LIMIT = 1e-5
const CASES = (
    (name="measure_round_rotor", machine=:synchronous, power=555e6, voltage=24e3),
    (name="measure_simplified", machine=:simplified_synchronous, power=555e6, voltage=24e3),
    (name="measure_induction", machine=:induction, power=15e3, voltage=220.0))

function read_record(name)
    lines = readlines(joinpath(@__DIR__, "..", "data", "simscape_lib_electrical_312k_$(name).csv"))
    header = split(lines[1], ',')
    rows = reduce(hcat, [parse.(Float64, split(line, ',')) for line in lines[2:end]])
    return Dict(String(header[k]) => rows[k, :] for k in eachindex(header))
end

# 블록 입력 (SI). 유도기 토크는 기계가 축을 돌리는 방향이므로 R로 들어가는 토크의 반대다.
function block_inputs(case, record, j)
    common = [record["v_a_V"][j], record["v_b_V"][j], record["v_c_V"][j], record["v_n_V"][j], record["i_a_A"][j],
        record["i_b_A"][j], record["i_c_A"][j], record["n_rad_s"][j]]
    if case.machine == :induction
        return vcat(common, -record["torque_R_Nm"][j])
    elseif case.machine == :synchronous
        return vcat(common, record["torque_R_Nm"][j], record["o19"][j], record["v_fd_V"][j], record["i_fd_A"][j])
    end
    # 단순 동기기의 기전력 E: 0.05 s에 20 kV → 25 kV.
    emf_V = record["t_s"][j] < 0.05 ? 20e3 : 25e3
    return vcat(common, record["torque_R_Nm"][j], record["o20"][j], emf_V)
end

@testset "312k Electrical 기계 측정 블록" begin
    for case in CASES
        @testset "$(case.name)" begin
            record = read_record(case.name)
            count = NuriNetwork.EE_MEASUREMENT_OUTPUTS[case.machine]
            block = MachineMeasurement(; machine=case.machine, rated_power_VA=case.power, rated_voltage_V=case.voltage)
            points = length(record["t_s"])
            values = zeros(count, points)
            for j in 1:points
                values[:, j] = NuriNetwork.ee_machine_measurements(block, block_inputs(case, record, j), record["t_s"][j])
            end
            worst = 0.0
            for k in 1:count
                recorded = record["o$k"]
                scale = max(1.0, maximum(abs, recorded))
                worst = max(worst, maximum(abs, values[k, :] .- recorded) / scale)
            end
            @printf("ELECTRICAL_MACHINE_MEASUREMENT %s simscape=%.3e\n", case.name, worst)
            @test worst <= SIMSCAPE_LIMIT
        end
    end
end

end
