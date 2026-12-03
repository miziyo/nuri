# 048 시험 (front_probe.m, edge_probe.m)의 Nuri 단독 Modal Dog Clutch 모델 비교.
# 실행: julia --project=<저장소> front_nuri.jl
using NuriNetwork, NuriSystem, NuriODE, Printf
include(joinpath(@__DIR__, "..", "..", "benchmarks", "modal_dog_clutch_fixtures.jl"))
using .ModalDogClutchFixtures: modal_probe_system

# 이름 => (CSV, 클러치, 처음 ω_H [rad/s], 힘 [N], 끝 시각 [s])
const FRONT_CASES = [
    "F0" => ("fp_F0", ModalDogClutch(; initial_position_m=13 * 0.001), 0.0, 0.0, 0.05),
    "FN" => ("fp_FN", ModalDogClutch(; initial_position_m=13 * 0.001), 0.0, -50.0, 0.05),
    "FP" => ("fp_FP", ModalDogClutch(; initial_position_m=13 * 0.001), 0.0, 50.0, 0.05),
    "FN5" => ("fp_FN5", ModalDogClutch(; initial_position_m=13 * 0.001), 0.0, -5.0, 0.05),
    "FIN" => ("fp_FIN", ModalDogClutch(; initial_position_m=12.999 * 0.001), 0.0, -50.0, 0.05),
    "EM" => ("ep_EM", ModalDogClutch(; initial_position_m=0.013), 0.0, -50.0, 0.002),
    "E14" => ("ep_E14", ModalDogClutch(; initial_position_m=12.99999999999999 * 0.001), 0.0, -50.0, 0.002),
    "G5" => ("ep_G5", ModalDogClutch(; initial_position_m=15 * 0.001, ring_hub_gap_m=5 * 0.001), 0.0, -50.0, 0.002),
    "NEG" => ("ep_NEG", ModalDogClutch(; direction=:negative, initial_position_m=-13 * 0.001), 0.0, 50.0, 0.002),
    "FT" => ("ep_FT", ModalDogClutch(; initial_position_m=13 * 0.001, force_tolerance_N=100.0), 0.0, -50.0, 0.002),
    "VT0" => ("ep_VT0", ModalDogClutch(; initial_position_m=13 * 0.001, velocity_tolerance_m_s=0.0), 0.0, -50.0, 0.002),
]

for (name, (file, clutch, hub_velocity, force, t_end)) in FRONT_CASES
    system = modal_probe_system(clutch; hub_velocity_rad_s=hub_velocity, first_force_N=force)
    result = simulate(system, DormandPrince(; relative_tolerance=1e-12, absolute_tolerance=1e-15); t_end, n_steps=3000)
    table = reduce(vcat, (parse.(Float64, split(line, ","))' for line in eachline(joinpath(@__DIR__, "data", file * ".csv"))))
    x_nuri = result.outputs["net"][2, :]
    x_simscape = table[:, 3]
    difference = maximum(abs.(x_nuri .- x_simscape))
    @printf("%-4s X0 %.17g: 차이 X %.2e m | 끝 Nuri %.9g Simscape %.9g | X(1) Nuri %.12g Simscape %.12g | 사건 %d\n",
        name, clutch.initial_position_m, difference, x_nuri[end], x_simscape[end], x_nuri[2], x_simscape[2], length(result.events))
end
