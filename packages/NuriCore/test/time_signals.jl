# 시간의 함수 (`time_profile`): 표의 갑자기 바뀌는 자리, 가장 짧은 변화, 케이스의 표 읽기를 검증한다.

using Test
using NuriCore

@testset "시간의 함수" begin
    @test_throws ArgumentError TableSignal([0.0, 10.0, 10.0], [1.0, 1.0, 0.0]) # 갑자기 바뀌는 표는 jumps를 켤 때만 쓴다.
    switched = TableSignal([0.0, 10.0, 10.0, 20.0, 20.0], [1.0, 1.0, 0.0, 0.0, 2.0]; jumps=true)
    @test switched.([-1.0, 9.99, 10.0, 15.0, 20.0, 99.0]) == [1.0, 1.0, 0.0, 0.0, 2.0, 2.0]
    @test_throws ArgumentError TableSignal([0.0, 1.0, 1.0, 1.0], [0.0, 1.0, 2.0, 3.0]; jumps=true)
    @test_throws ArgumentError TableSignal([0.0, 2.0, 1.0], [0.0, 1.0, 2.0]; jumps=true)
    @test_throws ArgumentError TableSignal([0.0, NaN], [0.0, 1.0]; jumps=true)
    cycle = TableSignal([0.0, 5.0, 5.0, 20.0, 20.0], [1.0, 1.0, 0.0, 0.0, 1.0]; repeat=true, jumps=true)
    @test cycle.([4.0, 6.0, 24.0, 26.0]) == [1.0, 0.0, 1.0, 0.0]

    @test shortest_change(ConstantSignal()) == Inf && shortest_change(SineSignal(0.5, 1.0)) == 0.5
    @test shortest_change(cycle) == 5.0
    @test shortest_change(TableSignal([0.0, 0.001, 600.0], [0.0, 1.0, 1.0])) ≈ 599.999 # 0.001초 만에 켜는 것은 갑자기 바뀌는 자리다.
    @test shortest_change(TableSignal([0.0, 100.0, 101.0, 102.0, 200.0], [0.0, 0.0, 1.0, 0.0, 0.0])) == 1.0
    @test shortest_change(TableSignal([0.0, 100.0, 100.0, 101.0, 101.0, 200.0], [0.0, 0.0, 1.0, 1.0, 0.0, 0.0]; jumps=true)) == 1.0

    temperatures = signal_from_table(Dict("type" => "table", "times" => [0, 10], "values" => [300, 400]), "boundary 1"; values_key="values")
    @test temperatures(5.0) == 350.0
    @test signal_from_table(Dict("type" => "sine", "frequency_hz" => 1.0, "amplitude" => 0.5), "port")(0.25) ≈ 1.5
    @test_throws "needs mean" signal_from_table(Dict("type" => "sine", "frequency_hz" => 1.0, "amplitude" => 5.0), "boundary 1"; values_key="values")
    @test_throws "unknown keys factors" signal_from_table(Dict("type" => "table", "times" => [0, 1], "factors" => [0, 1]), "boundary 1"; values_key="values")
    @test_throws "type = " signal_from_table(Dict("type" => "ramp"), "boundary 1")
end
