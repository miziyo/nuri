# Julia --startup-file=no run.jl [wallcht | shear | profile | tube | cylinder | round | straight | elbow | 사용자.toml]
# 사용자 프로젝트나 전역 Nuri 대신 이 폴더의 패키지 디렉터리와 표준 라이브러리만 쓴다.
module NuriIntegrated
const ROOT = @__DIR__
empty!(LOAD_PATH)
push!(LOAD_PATH,joinpath(ROOT,"packages"),"@stdlib")
using LinearAlgebra, Printf, TOML
BLAS.set_num_threads(1)
include(joinpath(ROOT,"solvers","fields","NuriFields.jl"))
const F = NuriFields
include("integrated/frame.jl")
include("integrated/input.jl")
include("integrated/report.jl")
include("integrated/section.jl")
include("integrated/cylinder.jl")
include("integrated/tubecad.jl")
include("integrated/round.jl")
include("integrated/profile.jl")
include("integrated/shear.jl")
include("integrated/wallcht.jl")

function input_path(name)
    name=="wallcht" && return joinpath(ROOT,"examples","wallcht3d","corner.toml")
    name=="shear" && return joinpath(ROOT,"examples","shear3d","corner.toml")
    name=="profile" && return joinpath(ROOT,"examples","profile3d","ellipse.toml")
    name=="tube" && return joinpath(ROOT,"examples","tubecad3d","demo.toml")
    name=="cylinder" && return joinpath(ROOT,"examples","cylinder3d","fixed.toml")
    name=="round" && return joinpath(ROOT,"examples","round3d","flux.toml")
    if name in ("straight","elbow")
        return joinpath(ROOT,"examples","integrated3d",name*".toml")
    end
    return abspath(name)
end

# 전달 파일은 이번 호출의 빈 임시 디렉터리에서만 만든다.
function execute(path,destination)
    if isfile(path) && endswith(lowercase(path),".toml") && 0<filesize(path)<=65536
        table = TOML.parsefile(path)
        if get(table,"model",nothing)=="wallcht_stl"
            return run_wallcht(path,table,destination)
        elseif get(table,"model",nothing)=="shear_stl"
            return run_shear(path,table,destination)
        elseif get(table,"model",nothing)=="profile_stl"
            return run_profile(path,table,destination)
        elseif get(table,"model",nothing)=="tube_stl"
            job=tube_input(path,table)
            return run_round(path,job.actual,destination;job)
        elseif get(table,"model",nothing)=="round_developed"
            return run_round(path,table,destination)
        end
    end
    return run_stl(path,destination)
end

function run_stl(path,destination)
    parsed = parse_input(path)
    return mktempdir() do temp
        config = local_input(parsed,temp)
        stages = build_stages(config,temp)
        # 구조 지지 및 예산까지 선검사한다. 여기서는 유동과 열을 풀지 않는다.
        F.prepare_auto3d(F.load_field_case(stages.load))
        results = Dict{String,Any}()
        for (key,file,caption) in (("flow",stages.flow,"관로 유동"),("heat",stages.heat,"복합 열전달"),
                                    ("load",stages.load,"열팽창과 압력 하중"))
            println("  ",caption," 계산 중")
            flush(stdout)
            solution = F.solve_auto3d(F.load_field_case(file);require_finest=key=="flow")
            results[key] = solution
            if solution.checks["state"]!="observables_stable"
                return finish(destination,config,results,key)
            end
            if key=="flow"
                F.write_duct_field(joinpath(temp,"mac.toml"),solution)
                stages.heat_data["transport"]["field"] = "mac.toml"
                save_table(stages.heat,stages.heat_data)
            elseif key=="heat"
                F.write_conjugate_field(joinpath(temp,"coupled.toml"),solution)
                stages.load_data["thermal"]["field"] = "coupled.toml"
                save_table(stages.load,stages.load_data)
            end
        end
        return finish(destination,config,results,nothing)
    end
end

function main(args; output=joinpath(pwd(),"results"))
    if args==["--help"]
        println("julia --startup-file=no run.jl [wallcht | shear | profile | tube | cylinder | round | straight | elbow | 입력.toml]\n생략하면 두 예제를 계산합니다. 결과는 현재 폴더의 results 아래에 저장됩니다.")
        return 0
    end
    status = 0
    for item in (isempty(args) ? ["straight","elbow"] : args)
        path = input_path(item)
        try
            println("\n입력 ",path)
            started = time()
            code = execute(path,output)
            println("경과 ",round(time()-started;digits=2)," s")
            if code==2 && status==0
                status = 2
            end
        catch err
            if err isa InterruptException
                rethrow()
            end
            println(stderr,"계산 실패 · ",item," · ",sprint(showerror,err))
            status = 1
        end
    end
    return status
end
end

if abspath(PROGRAM_FILE)==@__FILE__
    exit(NuriIntegrated.main(ARGS))
end
