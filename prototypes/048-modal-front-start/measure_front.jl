# 048 벤치마크 한계 측정: 앞 멈춤 시작 시험 FA~FH (Simscape 기준 benchmarks/data/modal_probe_F*.csv)를 DOPRI5와 BDF로 비교한다.
# 실행: julia --project=<저장소> measure_front.jl
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "modal_dog_clutch_fixtures.jl"))
using .ModalDogClutchFixtures: modal_probe_system, modal_probe_differences, read_modal_dog_clutch_csv

# 이름 => (클러치, 힘 [N], 끝 시각 [s])
const FRONT_CASES = [
    "FA" => (ModalDogClutch(; initial_position_m=0.013), -50.0, 0.05),
    "FB" => (ModalDogClutch(; initial_position_m=0.013), -5.0, 0.05),
    "FC" => (ModalDogClutch(; initial_position_m=0.013), 50.0, 0.05),
    "FD" => (ModalDogClutch(; initial_position_m=0.013, force_tolerance_N=100.0), -50.0, 0.01),
    "FE" => (ModalDogClutch(; direction=:negative, initial_position_m=-0.013), 50.0, 0.01),
    "FF" => (ModalDogClutch(; initial_position_m=0.015, ring_hub_gap_m=0.005), -50.0, 0.01),
    "FG" => (ModalDogClutch(; initial_position_m=0.013, velocity_tolerance_m_s=0.0), -50.0, 0.01),
    "FH" => (ModalDogClutch(; initial_position_m=0.012999), -50.0, 0.05),
]

for (name, (clutch, force, t_end)) in FRONT_CASES
    table = read_modal_dog_clutch_csv(joinpath(@__DIR__, "..", "..", "benchmarks", "data", "modal_probe_$name.csv"))
    for (solver, method_type) in (("DOPRI5", DormandPrince), ("BDF", BDF))
        method = method_type(; relative_tolerance=1e-10, absolute_tolerance=1e-13)
        result = simulate(modal_probe_system(clutch; first_force_N=force), method; t_end, n_steps=1000)
        torque, position, velocity, skipped = modal_probe_differences(result, table)
        @printf("FRONT %s %s torque=%.3e x=%.3e w=%.3e skipped=%d events=%d x_end=%.9g\n", name, solver, torque, position,
            velocity, skipped, length(result.events), result.outputs["net"][2, end])
    end
end
