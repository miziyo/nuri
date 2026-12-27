# 사용자가 직접 만든 보호 신호 CSV와 Nuri 회로의 결과를 시각마다 비교한다.
using Test
include("test_table_battery.jl")
const Probe = TableBatteryExampleTests

function compare_trace(folder, base, index, settings, expected_rows)
    interval, activation, recovery = settings
    path = joinpath(folder, "$(base)$index.csv")
    rows = [parse.(Float64, split(line, ',')) for line in readlines(path)]
    @test length(rows) == expected_rows
    @test all(row -> length(row) == 6 && all(isfinite, row), rows)
    steps = length(rows) - 1
    @test [row[1] for row in rows] == (0:steps) .* interval
    current = [row[2] for row in rows]
    temperature = [row[3] for row in rows]
    mktempdir() do scratch
        netlist = Probe.signal_model(scratch, steps * interval)
        electric, thermal = Probe.make_monitors(netlist, current, temperature, interval, activation, recovery)
        alarms = Probe.monitor_signals(netlist, electric, thermal, steps, interval)
        for channel in 1:3
            expected = [row[channel+3] for row in rows]
            @test alarms[channel] == expected
        end
    end
    return 3 * length(rows)
end

function compare_protection(folder)
    primary = ((1, 4, 2), (1, 1, 1), (0.5, 1.5, 1), (1, 2, 0))
    extra = ((1, 4, 2), (1, 3, 7), (0.5, 1.5, 1), (1, 2, 0), (0.25, 1.75, 1.25), (1, 8, 3))
    total = 0
    for (base, choices, rows) in (("bms_probe", primary, 61), ("bms_holdout", extra, 386))
        for (index, settings) in enumerate(choices)
            total += compare_trace(folder, base, index, settings, rows)
        end
    end
    @test total == 7680
    println("비교한 경보 값 ", total)
end

@testset "Simscape와 전지 경보의 표본별 대조" begin
    compare_protection(only(ARGS))
end
