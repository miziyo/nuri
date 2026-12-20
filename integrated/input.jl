# 짧은 한 입력에서 세 공개 솔버에 전달할 정규 케이스를 구성한다.
function section(data,key,required,optional=())
    values = get(data,key,nothing)
    F.allowed(values,(required...,optional...))
    for name in required
        if !haskey(values,name)
            F.invalid("$key.$name 항목이 필요합니다")
        end
    end
    return values
end

function parse_input(path)
    if !isfile(path) || !endswith(lowercase(path),".toml") || !(0<filesize(path)<=65536)
        F.invalid("64 KiB 이내의 TOML 파일을 지정하세요")
    end
    data = TOML.parsefile(path)
    F.allowed(data,("name","units","geometry","fluid","wall","grid","frame"))
    F.physics_input(data)
    get(data,"units",nothing)=="SI" || F.invalid("units = SI가 필요합니다")
    title = get(data,"name","")
    if !(title isa String) || isempty(strip(title)) || length(title)>70 || any(iscntrl,title)
        F.invalid("name은 70자 이내의 한 줄로 지정하세요")
    end
    frame = get(data,"frame",nothing)
    g = section(data,"geometry",("fluid","wall","inlet","outlet","contact","fixed","fluid_probe_m","wall_probe_m"),("scale",))
    for key in ("fluid","wall")
        if !(g[key] isa String) || !endswith(lowercase(g[key]),".stl")
            F.invalid("geometry.$key 항목에 폐합 STL 파일을 지정하세요")
        end
        g[key] = normpath(joinpath(dirname(abspath(path)),g[key]))
    end
    if isnothing(frame)
        F.positive(g,"scale")
        for key in ("inlet","outlet","contact","fixed")
            F.plane_selector(g[key])
        end
    else
        F.frame_scale(frame)
    end
    f = section(data,"fluid",("density_kg_m3","viscosity_m2_s","heat_capacity_J_kgK","conductivity_W_mK","inlet_K"),
        ("pressure_drop_Pa","flow_m3_s","backflow_K"))
    if count(k->haskey(f,k),("pressure_drop_Pa","flow_m3_s"))!=1
        F.invalid("pressure_drop_Pa 또는 flow_m3_s 중 하나만 지정하세요")
    end
    w = section(data,"wall",("conductivity_W_mK","generation_W_m3","ambient_K","film_W_m2K",
        "young_Pa","poisson","expansion_per_K","reference_K","pressure_reference_Pa","exterior_Pa"))
    grid = section(data,"grid",("temperature_goal_K",),("structure_levels","max_cells","max_memory_MiB","max_pcg_iterations"))
    return (;title,g,f,w,grid,frame,file=basename(path))
end

function save_table(path,data)
    open(io->TOML.print(io,data;sorted=true),path,"w")
end

function build_stages(input,temp)
    g,f,w,grid = input.g,input.f,input.w,input.grid
    case(solver) = Dict("name"=>input.title,"solver"=>solver)
    bc(name,kind,surface) = Dict{String,Any}("name"=>name,"kind"=>kind,"surface"=>surface)
    coord(key) = Dict("stl"=>g[key],"stl_scale"=>g["scale"])
    drive = haskey(f,"flow_m3_s") ? "flow_m3_s" : "pressure_drop_Pa"
    liquid = Dict{String,Any}("density"=>f["density_kg_m3"],"viscosity"=>f["viscosity_m2_s"])
    supply = bc("공급","inlet",g["inlet"])
    outlet = bc("배출","outlet",g["outlet"])
    flow = joinpath(temp,"flow.toml")
    flow_data = Dict{String,Any}("case"=>case("flow3d"),"geometry"=>coord("fluid"),
        "auto3d"=>Dict("units"=>"SI","stl_duct"=>true),"fluid"=>liquid,
        "flow"=>Dict("model"=>"stokes",drive=>f[drive]),
        "boundary"=>[Dict("kind"=>"inlet","surface"=>g["inlet"]),Dict("kind"=>"outlet","surface"=>g["outlet"]),
            Dict("kind"=>"no_slip","surface"=>"remaining")],"probe"=>Dict("point"=>g["fluid_probe_m"]))
    save_table(flow,flow_data)
    supply["temperature"] = f["inlet_K"]
    supply["inflow"] = "feed"
    supply["outflow"] = outlet["outflow"] = "zero_gradient"
    outlet["backflow"] = haskey(f,"backflow_K") ? "feed" : "reject"
    if haskey(f,"backflow_K")
        outlet["backflow_temperature"] = f["backflow_K"]
    end
    cooling = bc("외부 대류","convection",g["fixed"])
    cooling["ambient"] = w["ambient_K"]
    cooling["h"] = w["film_W_m2K"]
    liquid["specific_heat"] = f["heat_capacity_J_kgK"]
    liquid["conductivity"] = f["conductivity_W_mK"]
    heat = joinpath(temp,"heat.toml")
    heat_data = Dict{String,Any}("case"=>case("heat3d_steady"),"geometry"=>coord("wall"),
        "auto3d"=>Dict{String,Any}("units"=>"SI","conjugate"=>true,"goal_delta_K"=>grid["temperature_goal_K"]),
        "transport"=>Dict("flow_case"=>"flow.toml"),"fluid"=>liquid,
        "solid"=>Dict("conductivity"=>w["conductivity_W_mK"],"generation"=>w["generation_W_m3"],"probe"=>g["wall_probe_m"]),
        "boundary"=>[supply,outlet,bc("전열면","interface",g["contact"]),bc("나머지 벽","insulated","remaining")],
        "external"=>[cooling,bc("외부 단열","insulated","remaining")],"probe"=>Dict("point"=>g["fluid_probe_m"]))
    save_table(heat,heat_data)
    load = joinpath(temp,"load.toml")
    settings = Dict{String,Any}("units"=>"SI","wall_load"=>true)
    for key in keys(grid)
        if key!="temperature_goal_K"
            settings[key] = grid[key]
        end
    end
    load_data = Dict{String,Any}("case"=>case("solid3d_static"),"auto3d"=>settings,
        "thermal"=>Dict{String,Any}("case_file"=>"heat.toml","reference_K"=>w["reference_K"]),
        "pressure"=>Dict("source"=>"adjacent_cell","exposed"=>"interface","ends"=>"open",
            "reference_Pa"=>w["pressure_reference_Pa"],"exterior_Pa"=>w["exterior_Pa"]),
        "material"=>Dict("youngs_modulus"=>w["young_Pa"],"poisson_ratio"=>w["poisson"],
            "conductivity"=>w["conductivity_W_mK"],"expansion_per_K"=>w["expansion_per_K"]),
        "fixed"=>[Dict("face"=>g["fixed"])],"probe"=>Dict("point"=>g["wall_probe_m"]))
    save_table(load,load_data)
    return (;flow,heat,load,heat_data,load_data)
end
