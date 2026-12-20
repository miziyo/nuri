# 판정값은 솔버의 checks에서만 읽는다. 실패한 단계 이후의 수치는 출력하지 않는다.
num(x) = @sprintf("%.7g",x)
vecfmt(v) = "["*join(num.(v),", ")*"]"
function report(title,results,failed)
    io = IOBuffer()
    println(io,"Nuri 3D  |  ",title)
    println(io,isnothing(failed) ? "판정  관측량 격자 기준 통과 · 국부 최대값 미인증" : "판정  격자 수렴 미달 · 후속 단계 중단")
    flow = results["flow"].checks
    println(io,"\n1. 정상 관로 유동")
    println(io,"  유량 ",num(flow["inlet_m3_s"])," m³/s    압력차 ",num(flow["pressure_drop_Pa"])," Pa")
    println(io,"  질량 수지 잔차 ",num(flow["mass_balance_kg_s"])," kg/s    동력 상대 잔차 ",num(flow["energy_relative"]))
    println(io,"  최대 Re 상한 ",num(flow["Re_bound"]),"    유동 분할 ",join([r["n"] for r in flow["duct_levels"]]," → "))
    if haskey(results,"heat")
        heat = results["heat"].checks
        println(io,"\n2. 유체와 고체의 정상 열전달")
        println(io,"  공급 ",num(heat["supply_K"])," K    혼합 유출 ",num(heat["bulk_out_K"])," K")
        println(io,"  고체 관측 ",num(heat["solid_probe_K"])," K    계면 평균 ",num(heat["interface_mean_K"])," K")
        println(io,"  발열 ",num(heat["solid_generation_W"])," W    외부→고체 ",num(sum(heat["external_in_W"]))," W    고체→유체 ",num(heat["interface_to_fluid_W"])," W")
        println(io,"  수지 잔차 [W]    유체 ",num(heat["fluid_balance_W"]),"    고체 ",num(heat["solid_balance_W"]),
            "    계면 ",num(heat["interface_balance_W"]),"    전체 ",num(heat["total_balance_W"]))
        println(io,"  열 격자 분할 ",join([r["n"] for r in heat["conjugate_levels"]]," → "),"    계면 최대 |열유속| [W/m²]  ",
            join([num(r["interface_peak_abs_W_m2"]) for r in heat["conjugate_levels"]]," → "))
    end
    if haskey(results,"load")
        load = results["load"].checks
        println(io,"\n3. 단방향 열탄성 및 압력 하중")
        println(io,"  고정면 ",load["fixed_face"],"    노출면 ",load["loaded_face"],"    무응력 온도 ",num(load["thermal_reference_K"])," K")
        println(io,"  차압 범위 ",vecfmt(load["pressure_range_Pa"])," Pa    구조 분할 ",join([r["n"] for r in load["load_levels"]]," → "))
        println(io,"  내부 관측 중심 ",vecfmt(load["stress_center_m"])," m    평균 상자 한 변 ",num(load["stress_box_side_m"])," m")
        for (key,label) in (("pressure","압력 단독"),("thermal","열 단독"),("combined","동시 하중"))
            r = load[key]
            println(io,"  ",label,"    변위 (x,y,z) ",vecfmt(r["interior_displacement_m"])," m")
            println(io,"    내부 등가응력 ",num(r["interior_vm_Pa"])," Pa    변형 에너지 ",num(r["strain_energy_J"])," J")
        end
        r = load["combined"]
        println(io,"  계면 합력 ",vecfmt(load["source_force_N"])," N    지지 반력 ",vecfmt(r["reaction_N"])," N")
        println(io,"  순힘 ",vecfmt(r["net_force_N"])," N    순모멘트 ",vecfmt(r["net_moment_Nm"])," N·m")
        println(io,"  에너지 상대 잔차 ",num(r["energy_relative"]),"    중첩 상대오차 ",num(load["superposition_relative"]))
        println(io,"  표본 최대 등가응력 [Pa]  ",join([num(s["combined"]["sampled_peak_vm_Pa"]) for s in load["load_levels"]]," → "))
    end
    if !isnothing(failed)
        for reason in results[failed].checks["unmet"]
            println(io,"  미달  ",reason)
        end
    end
    println(io,"\n한계  축 정렬 평면과 저 Re 유동, 완전 접촉, 소변형을 가정합니다.")
    println(io,"계면 모서리 열유속 및 고정단 최대응력은 수렴을 보증하지 않습니다. 강도·안전율 판정에 쓰지 마세요.")
    println(io,"압력은 인접 셀 근사입니다. 끝판, 벽 전단, 구조 변형에 따른 유동 변화는 제외했습니다.")
    return String(take!(io))
end

function finish(parent,config,results,failed)
    mkpath(parent)
    folder = mktempdir(parent;prefix="nuri-",cleanup=false)
    summary = report(config.title,results,failed)
    info = Dict{String,Any}("name"=>config.title,"input"=>config.file,"units"=>"SI",
        "julia"=>string(VERSION),"state"=>isnothing(failed) ? "observables_stable" : "refinement_required",
        "peak_certified"=>false,"failed_stage"=>something(failed,""))
    for (key,s) in results
        info[key] = s.checks
        info[key*"_plan"] = s.plan
    end
    info["frame"] = config.metadata
    info["world"] = world_results(config.pose,results)
    summary *= world_report(info["world"],config.metadata)
    if haskey(results,"load")
        save_sections(folder,config.title,results,config.pose)
    end
    save_table(joinpath(folder,"checks.toml"),info)
    write(joinpath(folder,"report.txt"),summary)
    println(summary)
    println("결과 폴더 ",abspath(folder))
    return isnothing(failed) ? 0 : 2
end
