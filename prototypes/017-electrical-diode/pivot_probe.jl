# 시제품 017: 종속 상태를 NuriCore의 LU 분해(정확한 0 피벗 검사)로도 찾는지 확인한다 (문제 기록 1.18, 1.23).
# 패키지 코드는 LinearAlgebra.lu(LAPACK)를 쓰지 않고 NuriCore.lu_factorize를 쓴다.
# 값은 일부러 둥글지 않게 둔다 (1.3e-6, 2.7e-6 등). 특이가 아닌 회로(C21, 정류기)가 특이로 잘못 판정되지 않는지도 본다.
# 사용 (저장소 최상위): julia --project=. prototypes/017-electrical-diode/pivot_probe.jl
using NuriCore
include(joinpath(@__DIR__, "network_core.jl"))
include(joinpath(@__DIR__, "network_components.jl"))

function check(label, network, x, modes=nothing)
    finalize!(network)
    work = Workspace(network)
    if modes !== nothing
        work.modes .= modes
    end
    work.z .= 0.37
    assemble!(work, network, NetworkPoint(work.z, x, Float64[], 1.234e-4))
    try
        NuriCore.lu_factorize(work.J)
        println("  $label: 분해됨 (특이 아님)")
    catch err
        println("  $label: ", sprint(showerror, err))
    end
end
nodes(network, n) = [add_node!(network, Electrical, "n$k") for k in 1:n]

println("종속 상태 (특이여야 함)")
network = Network(); n = nodes(network, 2)
add_component!(network, "V", VoltageSource(t -> 1.7), n[1], 0)
add_component!(network, "R", Resistor(3.3), n[1], n[2])
add_component!(network, "C1", Capacitor(1.3e-6, 0.21), n[2], 0)
add_component!(network, "C2", Capacitor(2.7e-6, 0.21), n[2], 0)
check("병렬 커패시터", network, [0.21, 0.21])
network = Network(); n = nodes(network, 1)
add_component!(network, "V", VoltageSource(t -> 1.7), n[1], 0)
add_component!(network, "C", Capacitor(1.3e-6, 0.4), n[1], 0)
check("커패시터-전압원", network, [0.4])
network = Network(); body = add_node!(network, Translational, "body")
add_component!(network, "m1", Mass(1.3, 0.2), body)
add_component!(network, "m2", Mass(2.7, 0.2), body)
add_component!(network, "k", TranslationalSpring(10.9, 0.1), body, 0)
check("한 절점의 두 질량", network, [0.2, 0.2, 0.1])
network = Network(); n = nodes(network, 3)
add_component!(network, "V", VoltageSource(t -> 1.7), n[1], 0)
add_component!(network, "L1", Inductor(1.3e-3, 0.05), n[1], n[2])
add_component!(network, "L2", Inductor(2.7e-3, 0.05), n[2], n[3])
add_component!(network, "R", Resistor(3.3), n[3], 0)
check("직렬 인덕터", network, [0.05, 0.05])
network = Network(); n = nodes(network, 2)
add_component!(network, "V", VoltageSource(t -> 1.7), n[1], 0)
add_component!(network, "R", Resistor(3.3), n[1], n[2])
add_component!(network, "D", IdealDiode(), n[2], 0)
add_component!(network, "C", Capacitor(1.3e-6, 0.0), n[2], 0)
check("켜진 이상 다이오드 + 커패시터", network, [0.0], [0, 0, 1, 0])

println("특이가 아닌 회로 (분해되어야 함)")
network = Network(); n = nodes(network, 4)
add_component!(network, "u0", VoltageSource(t -> 0.8), n[1], 0)
add_component!(network, "R1", Resistor(1e3), n[1], n[2])
add_component!(network, "L", Inductor(25.3e-6), n[2], n[3])
add_component!(network, "R2", Resistor(20.0), n[3], n[4])
add_component!(network, "C", Capacitor(100e-9), n[4], 0)
add_component!(network, "D", IdealDiode(), n[3], 0)
check("C21 이상 다이오드 켜짐", network, [1e-3, 0.02], [0, 0, 0, 0, 0, 1])
network = Network(); a = add_node!(network, Electrical, "a"); b = add_node!(network, Electrical, "b")
add_component!(network, "V", VoltageSource(t -> 5.0), a, 0)
add_component!(network, "D", ExponentialDiode(1e-12, 0.025692579; emission_coefficient=1.8), a, b)
add_component!(network, "R", Resistor(1e3), b, 0)
add_component!(network, "C", Capacitor(10e-6), b, 0)
check("정류기, 다이오드 전압 3.6 V (지수 큼)", network, [1.4])
