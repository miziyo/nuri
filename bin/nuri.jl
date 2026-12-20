# 명령행 인자를 케이스 로딩과 등록된 솔버에 연결한다.
# 버전, 솔버 목록, 실행 결과를 기존 형식으로 출력한다.

# --project 없이 시작한 하위 CLI도 이 파일과 같은 배포본의 패키지를 읽는다.
pushfirst!(LOAD_PATH, normpath(joinpath(@__DIR__, "..")))

using NuriCore
using NuriFlow3D
using NuriGrid3D
using NuriHeat
using NuriHeat3D
using NuriMultibody
using NuriNetwork
using NuriSolid3D
using NuriSystem
import TOML

# 3D 엔진을 공유하는 평면 해석과 이산 수지 보고를 명령행에 등록한다.
include(joinpath(@__DIR__,"..","solvers","fields","NuriFields.jl"))

include("octree_checkpoint.jl")

function main(args)
    coupled_path = nothing
    if length(args)==4 && args[1]=="run" && args[3]=="--coupled-field"
        get(get(TOML.parsefile(args[2]),"auto3d",Dict()),"conjugate",false)===true ||
            throw(ArgumentError("--coupled-field는 복합 열전달 전용입니다"))
        coupled_path = args[4]
        args = args[1:2]
    end
    energy_path = nothing
    if length(args)==4 && args[1]=="run" && args[3]=="--energy-field"
        get(get(TOML.parsefile(args[2]),"auto3d",Dict()),"duct_energy",false)===true ||
            throw(ArgumentError("--energy-field는 관로 열 수송 전용입니다"))
        energy_path = args[4]
        args = args[1:2]
    end
    flow_path = nothing
    if length(args)==4 && args[1]=="run" && args[3]=="--flow-field"
        if get(get(TOML.parsefile(args[2]),"auto3d",Dict()),"stl_duct",false)!==true
            throw(ArgumentError("--flow-field는 STL 3D 덕트 전용입니다"))
        end
        flow_path = args[4]
        args = args[1:2]
    end
    field_path = nothing
    if length(args)==4 && args[1]=="run" && args[3]=="--field"
        if get(get(TOML.parsefile(args[2]),"auto3d",Dict()),"mixed_stl",false)!==true
            throw(ArgumentError("--field는 STL 혼합 열전도 전용입니다"))
        end
        field_path = args[4]
        args = args[1:2]
    end
    vtk = nothing
    if length(args)==4 && args[1]=="run" && args[3]=="--vtk"
        vtk = args[4]
        if get(get(TOML.parsefile(args[2]),"auto3d",Dict()),"stl_elasticity",false)!==true
            throw(ArgumentError("--vtk는 STL 선형 탄성 전용입니다"))
        end
        args = args[1:2]
    end
    if args == ["version"]
        println("Nuri ", Base.pkgversion(NuriCore))
    elseif args == ["solvers"]
        for name in available_solvers()
            println(name)
        end
    elseif length(args)==2 && args[1] in ("plan","run","check") && haskey(TOML.parsefile(args[2]),"auto3d")
        model = NuriFields.load_field_case(args[2])
        if args[1]=="plan"
            TOML.print(stdout,NuriFields.prepare_auto3d(model).plan;sorted=true)
        else
            solved = NuriFields.solve_auto3d(model)
            if args[1]=="check"
                TOML.print(stdout,solved.checks;sorted=true)
            else
                println("Case: ",model.name," (",model.solver,")")
                println(solved.plan["method"]," / ",solved.plan["unit_detail"])
                if get(solved.plan,"indicator_met",true)==false
                    println("주의: 명시한 격자에서 해상도 지표 목표를 넘었습니다.")
                end
                if haskey(solved.checks,"conjugate_levels")
                    println(solved.plan["reason"])
                    for r in solved.checks["conjugate_levels"]
                        println("n=",r["n"]," 유출(K) ",r["bulk_out_K"]," 고체(K) ",r["solid_probe_K"],
                            " 계면 평균(K) ",r["interface_mean_K"]," 계면→유체(W) ",r["interface_to_fluid_W"])
                    end
                    for key in ("fluid_balance_W","solid_balance_W","interface_balance_W","total_balance_W",
                                "interface_max_jump_K","interface_max_residual_W","peak_certified")
                        println(key," = ",solved.checks[key])
                    end
                    println(solved.checks["scope"])
                    foreach(println,solved.checks["unmet"])
                    if !isnothing(coupled_path)
                        NuriFields.write_conjugate_field(coupled_path,solved)
                        println("고체·유체·계면 저장 ",coupled_path)
                    end
                elseif haskey(solved.checks,"energy_levels")
                    println(solved.plan["reason"])
                    for r in solved.checks["energy_levels"]
                        println("n=",r["n"],"  혼합 유출(K) ",r["bulk_out_K"],"  관측(K) ",r["probe_K"],
                            "  벽 열량(W) ",r["wall_in_W"],"  최대 셀 Pe ",r["peak_cell_Pe"])
                    end
                    for key in ("reference_K","bulk_in_K","mass_in_kg_s","backflow_kg_s","net_advection_in_W",
                                "net_conduction_in_W","balance_W","max_cell_residual_W","peak_certified")
                        println(key," = ",solved.checks[key])
                    end
                    println(solved.checks["scope"])
                    foreach(println,solved.checks["unmet"])
                    if !isnothing(energy_path)
                        NuriFields.write_energy_field(energy_path,solved)
                        println("열 수송장 ",energy_path)
                    end
                elseif haskey(solved.checks,"duct_levels")
                    println(solved.plan["reason"])
                    println(solved.plan["physics"])
                    println(solved.plan["boundary_note"])
                    for level in solved.checks["duct_levels"]
                        println("n=",level["n"],"  유량(m³/s) ",level["inlet_m3_s"],"  압력차(Pa) ",level["pressure_drop_Pa"],
                            "  관측 속도(m/s) ",level["probe_velocity_m_s"],"  관측 압력(Pa) ",level["probe_pressure_Pa"])
                    end
                    for key in ("port_Re","Re_bound","mass_balance_kg_s","pressure_power_W","gradient_dissipation_W",
                                "kinetic_net_out_W","energy_relative")
                        println(key," = ",solved.checks[key])
                    end
                    println(solved.checks["scope"])
                    for issue in solved.checks["unmet"]
                        println(issue)
                    end
                    if !isnothing(flow_path)
                        NuriFields.write_duct_field(flow_path,solved)
                        println("속도장 ",flow_path)
                    end
                elseif solved.checks["state"]=="steady_entry_3d"
                    println(solved.checks["scope"])
                    println(NuriCore.decision_report(solved.result.decisions))
                    for key in ("steps","drop_first_last_Pa","downstream_loss_Pa_m","max_divergence_s_1","max_flux_spread")
                        println(key," = ",solved.checks[key])
                    end
                    println("입구와 출구 최고 축속도(m/s) ",first(solved.checks["axial_peak_m_s"]),
                        " → ",last(solved.checks["axial_peak_m_s"]))
                    println("최고 횡속도(m/s) ",maximum(solved.checks["transverse_max_m_s"]))
                elseif solved.checks["state"]=="fully_developed_section"
                    println(solved.checks["scope"])
                    println(NuriCore.decision_report(solved.result.decisions))
                    for key in ("flow_m3_s","mean_velocity_m_s","reynolds","pressure_drop_Pa",
                                "wall_gradient_drop_Pa","mass_imbalance_kg_s","pressure_power_W","dissipation_W")
                        println(key," = ",solved.checks[key])
                    end
                    for (name,row) in solved.checks["walls"]
                        println(name," 벽 전단(Pa) ",row["shear_Pa"],"  미끄럼(m/s) ",row["slip_m_s"])
                    end
                elseif haskey(solved.checks,"load_levels")
                    println(solved.plan["face_scope"])
                    println("무응력 온도(K) ",solved.checks["thermal_reference_K"]," 차압(Pa) ",solved.checks["pressure_range_Pa"])
                    println("원래 계면 합력(N) ",solved.checks["source_force_N"]," 모멘트(N·m) ",solved.checks["source_moment_Nm"])
                    for name in ("pressure","thermal","combined")
                        level = solved.checks[name]
                        println(name," 내부 변위(m) ",level["interior_displacement_m"]," 응력(Pa) ",level["interior_stress_Pa"],
                            " 에너지(J) ",level["strain_energy_J"]," 반력(N) ",level["reaction_N"])
                    end
                    println(solved.checks["scope"])
                    foreach(println,solved.checks["unmet"])
                elseif haskey(solved.checks,"thermo_levels")
                    println(solved.plan["transfer"])
                    println("매핑 ",solved.checks["mapping"],"  무응력 기준(K) ",solved.checks["thermal_reference_K"])
                    for row in solved.checks["thermo_levels"]
                        println("n=",row["n"],"  평균 온도(K) ",row["mean_temperature_K"],
                            "  면 평균 변위(m) ",row["loaded_mean_m"],"  내부 등가응력(Pa) ",row["interior_vm_Pa"],
                            "  표본 최대(Pa) ",row["sampled_max_vm_Pa"])
                    end
                    for key in ("reaction_N","reaction_moment_Nm","strain_energy_J","energy_relative","mean_transfer_error_K")
                        println(key," = ",solved.checks[key])
                    end
                    println(solved.checks["scope"])
                    for issue in solved.checks["unmet"]
                        println(issue)
                    end
                elseif haskey(solved.checks,"boundary_flux")
                    println(solved.plan["reason"])
                    for item in solved.checks["boundary_flux"]
                        println(item["name"],"  면적(m²) ",item["area_m2"],"  유입(W) ",item["in_W"],
                            "  평균 유입(W/m²) ",item["mean_in_W_m2"],"  벽(K) ",item["wall_K"])
                    end
                    println("체적 발열(W) ",solved.checks["generation_W"])
                    println("관측점 순서 ",solved.checks["probe_names"])
                    if !isnothing(field_path)
                        NuriFields.write_mixed_field(field_path,solved)
                        println("온도장 ",field_path)
                    end
                elseif haskey(solved.checks,"mesh_results")
                    if !isnothing(vtk)
                        NuriFields.write_structure_vtk(vtk,solved)
                        println("VTK ",vtk)
                    end
                    println(solved.plan["face_scope"])
                    for row in solved.checks["mesh_results"]
                        println("n=",row["n"]," 하중면 평균 변위(m) ",row["loaded_mean_m"],
                            " 내부 등가응력(Pa) ",row["interior_vm_Pa"]," 적분점 최대(Pa) ",row["sampled_max_vm_Pa"])
                    end
                    for key in ("reaction_N","reaction_moment_Nm","strain_energy_J","free_traction_rms_Pa",
                                "mean_displacement_stable","energy_stable","interior_stress_stable","global_peak_certified")
                        println(key," = ",solved.checks[key])
                    end
                    println(solved.checks["scope"])
                    println(solved.checks["free_surface_note"])
                    println(solved.checks["note"])
                elseif haskey(solved.checks,"tube_probes")
                    println(solved.checks["scope"])
                    println(NuriCore.decision_report(solved.result.decisions))
                    for row in solved.checks["tube_probes"]
                        println(row["name"],"  반경 변위(m) ",row["ur_m"],"  반경 응력(Pa) ",
                            row["radial_Pa"],"  원주 응력(Pa) ",row["hoop_Pa"],"  축 응력(Pa) ",row["axial_Pa"])
                    end
                else
                    println(result_summary(model,solved.result))
                end
                println("계산 상태 ",solved.checks["state"])
                if haskey(solved.checks,"levels")
                    for row in solved.checks["levels"]
                        println("h = ",row["h_m"]," m, 관측 온도 ",row["probe_K"]," K, 열수지 차 ",row["balance_W"]," W")
                    end
                    println(solved.checks["goal_note"])
                end
                for key in ("relative_residual","correction_ratio","net_force_N","inlet_m3_s","outlet_m3_s","center_speed_m_s")
                    haskey(solved.checks,key) && println(key," = ",solved.checks[key])
                end
            end
            # 자동 정상 유동이 시각 상한에서 멈춘 경우에도 진단 결과를 출력한다.
            if solved.checks["state"] in ("goal_unmet", "steady_not_reached", "refinement_required")
                return 2
            end
        end
    elseif length(args) == 2 && args[1] == "plan"
        model = load_case(args[2])
        model.solver == "flow3d" || throw(ArgumentError("plan supports flow3d octree only"))
        TOML.print(stdout,NuriFlow3D.octree_plan(model.params);sorted=true)
    elseif length(args) == 2 && args[1] == "check"
        haskey(load_case(args[2]).params,"checkpoint") && throw(ArgumentError("checkpoint requires run, check executes the solver"))
        TOML.print(stdout,NuriFields.check_file(args[2]);sorted=true)
    elseif length(args) == 2 && args[1] == "run"
        case = load_case(args[2])
        println("Case: ", case.name, " (", case.solver, ")")
        result = haskey(case.params,"checkpoint") ? OctreeCheckpoint.execute(case) : run_case(case)
        print(result_summary(case, result))
        println()
    else
        println(stderr, "Usage: nuri.jl version | solvers | run <case.toml> | check <case.toml> | plan <case.toml>")
        return 1
    end
    return 0
end

if abspath(PROGRAM_FILE) == @__FILE__
    exit(try
        main(ARGS)
    catch exception
        showerror(stderr, exception)
        println(stderr)
        1
    end)
end
