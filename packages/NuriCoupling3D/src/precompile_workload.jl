# 작은 케이스를 굵은 격자로 풀어, 번역한 코드를 패키지 캐시에 넣는다. 다음에 케이스를 실행할 때 다시 번역하지 않는다.
# jl_generating_output은 패키지 캐시를 만드는 동안에만 1이다. 저장소의 예제 파일이 없으면 건너뛴다.
# julia --pkgimages=no로 켜면 번역한 코드를 저장하지 않으므로 이 실행도 건너뛴다.
# @eval이 없으면 건너뛸 때도 Julia가 아래 코드의 형을 추론하느라 시간을 쓴다.
if ccall(:jl_generating_output, Cint, ()) == 1 && Base.JLOptions().use_pkgimages == 1
    @eval let root = joinpath(@__DIR__, "..", "..", ".."), folder = joinpath(root, "examples", "coupling3d")
        if isfile(joinpath(folder, "cooling_plate.toml"))
            params = NuriCore.load_case(joinpath(folder, "cooling_plate.toml")).params
            params["flow"]["grid"] = Dict{String, Any}("cell_size" => 0.01 / 6)
            params["flow"]["time"] = Dict{String, Any}("steady_tolerance" => 0.1)
            conjugate_heat_summary(run_conjugate_heat_case(params; base_directory=root))
        end
        if isfile(joinpath(folder, "cooling_circuit.toml"))
            params = NuriCore.load_case(joinpath(folder, "cooling_circuit.toml")).params
            params["part"]["flow"]["grid"] = Dict{String, Any}("type" => "uniform", "cell_size" => 0.004 / 6)
            params["part"]["flow"]["time"] = Dict{String, Any}("steady_tolerance" => 2.0)
            params["coupling"] = Dict{String, Any}("tolerance" => 0.5)
            circuit_part_summary(run_circuit_part_case(params; base_directory=root))
        end
    end
end
