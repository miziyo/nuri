# 원관 입구 전용 3차원 MAC. 형상은 유체 영역이고 속도는 각 면의 양의 축 방향이다.
function prepare_entry_pipe(model,params,options)
    allowed(options,("units","max_cells"))
    allowed(params,("geometry","fluid","boundary","flow","grid","iteration"))
    geom = duct_geometry(params)
    if geom.inner_m!=0
        invalid("입구 발달은 현재 단일 원관만 지원합니다")
    end
    flow = params["flow"]
    allowed(flow,("mode","regime","incompressible","fully_developed"))
    if get(flow,"mode","")!="steady" || get(flow,"regime","")!="laminar" ||
            get(flow,"incompressible",false)!==true || get(flow,"fully_developed",true)!==false
        invalid("정상 비압축성 층류 입구 조건을 모두 명시하세요")
    end
    fluid = get(params,"fluid",Dict())
    allowed(fluid,("viscosity","density"))
    nu = positive(fluid,"viscosity")
    density = positive(fluid,"density")
    Flow.check_flow_scales(params,nu,density)
    boundary = get(params,"boundary",Dict())
    allowed(boundary,("outer","z_min","z_max"))
    inlet = get(boundary,"z_min",Dict())
    allowed(inlet,("type","peak_velocity"))
    if get(inlet,"type","")!="inflow_quartic" || get(boundary,"outer","")!="wall" ||
            get(boundary,"z_max","")!="outflow"
        invalid("z_min 4차 유입, z_max 자유 유출과 정지 벽이 필요합니다")
    end
    peak = positive(inlet,"peak_velocity")
    diameter = 2*geom.outer_m
    ratio = geom.length_m/diameter
    reynolds = peak*diameter/nu
    if !isfinite(reynolds) || !(0<reynolds<=8) || !(2<=ratio<=6)
        invalid("최고 유입 속도 기준 Re는 8 이하, 길이는 지름의 2~6배여야 합니다")
    end
    grid = get(params,"grid",Dict())
    allowed(grid,("diameter_cells",))
    log = NuriCore.DecisionLog()
    n = NuriCore.decide_setting!(log,grid,"diameter_cells";name="grid.diameter_cells") do
        (12,"균일 MAC 격자에서 지름을 12칸으로 나누는 저Re 초기 설정")
    end
    if !(n isa Integer) || n ∉ (8,12,16)
        invalid("검사 격자는 지름 8, 12, 16칸입니다")
    end
    nz = round(Int,n*ratio)
    if abs(nz-n*ratio)>1e-10
        invalid("정사각 단면 칸과 같은 간격으로 길이를 나누어야 합니다")
    end
    cap = duct_integer(get(options,"max_cells",20000),1,20000,"max_cells")
    plan = Dict{String,Any}("case"=>model.name,"solver"=>model.solver,"units"=>"SI",
        "method"=>"원관 입구 3D MAC, 중심 대류, 다중격자 압력 투영",
        "unit_detail"=>"m, m/s, m²/s (동점도), kg/m³, Pa, m³/s",
        "method_reason"=>"축방향 발달과 횡류를 풀기 위해 전체 공간의 세 속도 성분과 압력 사용",
        "max_cells"=>cap,"dims"=>[n,n,nz],"peak_reynolds"=>reynolds,"boundary"=>boundary,
        "defeaturing"=>"off","diameter_m"=>diameter,"length_m"=>geom.length_m,"fluid"=>fluid,
        "pressure_reference"=>"마지막 압력 칸 단면의 면적 평균 0 Pa")
    cell_budget!(plan,(n,n,nz))
    settings = get(params,"iteration",Dict())
    allowed(settings,("max_steps","steady_tolerance"))
    steps = NuriCore.decide_setting!(log,settings,"max_steps";name="iteration.max_steps") do
        (min(1600,div(27000000,n*n*nz)),"최대 1600회, 배경 칸 수와 반복 수의 곱은 2700만 이하")
    end
    limit = duct_integer(steps,1,1600,"max_steps")
    if limit*n*n*nz>27000000
        invalid("반복 예산 초과")
    end
    tol = NuriCore.decide_setting!(log,settings,"steady_tolerance";name="iteration.steady_tolerance") do
        (1e-4,"속도 변화율을 νU/D²로 무차원화한 상한")
    end
    if !(tol isa Real) || tol isa Bool || !(1e-6<=tol<=1e-4)
        invalid("정상 허용치 범위 1e-6~1e-4")
    end
    h = diameter/n
    origin = geom.center .- (geom.outer_m,geom.outer_m,geom.length_m/2)
    mac = Flow.StaggeredGrid(origin,h,(n,n,nz))
    plan["grid_m"]=h
    plan["settings"]=settings_trace(log)
    entry = (;geom,mac,n,nz,nu,density,peak,diameter,limit,tol)
    (;model,plan,log,entry)
end

# 압력과 횡방향 질량 유속은 중심이 유체 안인 칸으로 이뤄진 계단형 영역을 쓴다.
# 축방향 점성항은 직선 격자선과 실제 원호의 교점까지 거리로 비균일 3점식을 구성한다.
function entry_mesh(cfg)
    n,h = cfg.n,cfg.mac.h
    section = falses(n+2,n+2)
    for i in 2:n+1, j in 2:n+1
        x,y,_ = Flow.cell_center(cfg.mac,CartesianIndex(i,j,2))
        section[i,j] = Geo.signed_distance(cfg.geom.shape,(x,y,cfg.geom.center[3]))<0
    end
    cells = findall(section)
    open = falses(n+2,n+2,3)
    coefficients = Flow.vector_field(cfg.mac)
    links = Tuple{CartesianIndex{2},Int,Float64,Float64,Float64}[]
    bound = 9.0
    for cell in cells
        i,j = Tuple(cell)
        open[cell,1] = section[i-1,j]
        open[cell,2] = section[i,j-1]
        open[cell,3] = true
        for k in 2:cfg.nz+1, d in 1:3
            coefficients[cell,k,d] = open[cell,d]
        end
        row = 2.0
        for d in 1:2
            step = CartesianIndex(d==1,d==2)
            along = cell[d]-1.5-n/2
            across = cell[3-d]-1.5-n/2
            span = sqrt((n/2)^2-across^2)
            left = section[cell-step] ? 1.0 : span+along
            right = section[cell+step] ? 1.0 : span-along
            if min(left,right)<=0
                invalid("원호와 격자의 교점 거리 오류")
            end
            row += 2/(left*right)
            if left!=1 || right!=1
                push!(links,(cell,d,2/(left*(left+right))-1,2/(right*(left+right))-1,2-2/(left*right)))
            end
        end
        bound = max(bound,row)
    end
    # 폐쇄된 횡방향 면의 속도는 0이다. 접선 성분은 반 칸 거리의 정지 벽으로 반사한다.
    sides = Tuple{CartesianIndex{2},Int,Int}[]
    for cell in cells, d in 1:2
        if open[cell,d]
            step = CartesianIndex(d==2,d==1)
            count = Int(!open[cell-step,d])+Int(!open[cell+step,d])
            if count>0
                push!(sides,(cell,d,count))
            end
        end
    end
    dt = 0.85/(bound*cfg.nu/h^2 + 3*cfg.peak/h)
    if !isfinite(dt) || dt<=0
        invalid("가상 시간 간격 범위 오류")
    end
    (;cells,open,coefficients,links,sides,dt)
end

function entry_initial(cfg,mesh)
    function inlet(x,time)
        r2 = ((x[1]-cfg.geom.center[1])^2+(x[2]-cfg.geom.center[2])^2)/cfg.geom.outer_m^2
        (0.,0.,cfg.peak*max(0.,1-r2^2))
    end
    wall = Flow.VelocityBC((0.,0.,0.))
    bc = Flow.DomainBoundaries((wall,wall,Flow.VelocityBC(inlet)),(wall,wall,Flow.OutflowBC()))
    sim = Flow.FlowSimulation(cfg.mac,bc;nu=cfg.nu,density=cfg.density,scheme=Flow.CentralScheme(),
        reference_velocity=cfg.peak,initial_velocity=x->inlet(x,0.),poisson_tolerance=1e-9*cfg.peak/cfg.n)
    Flow.update_coefficients!(sim.poisson,mesh.coefficients)
    # 초기장은 유입을 그대로 연장한다. 외부 가상 칸은 0으로 두고 벽 보정은 점성항에만 준다.
    fill!(sim.u,0.)
    for cell in mesh.cells
        axial = inlet(Flow.face_center(cfg.mac,CartesianIndex(cell,2),3),0.)[3]
        for k in 1:cfg.nz+2
            sim.u[cell,k,3] = axial
        end
    end
    sim
end

function entry_rhs!(sim,cfg,mesh)
    rhs,u = sim.rhs_start,sim.u
    Flow.momentum_rhs!(rhs,u,sim.grid,cfg.nu,sim.scheme)
    scale = cfg.nu/cfg.mac.h^2
    @inbounds for (cell,d,left,right,center) in mesh.links
        step = CartesianIndex(d==1,d==2)
        for k in 3:cfg.nz+1
            rhs[cell,k,3] += scale*(left*u[cell-step,k,3]+right*u[cell+step,k,3]+center*u[cell,k,3])
        end
    end
    @inbounds for (cell,d,count) in mesh.sides
        for k in 2:cfg.nz+1
            rhs[cell,k,d] -= scale*count*u[cell,k,d]
        end
    end
    rhs
end

# 유입은 고정한다. 유출 예측 속도에는 개방된 면만으로 전역 호환 조건을 맞춘다.
# 투영 후에는 따로 단면 유량을 조작하지 않는다.
function entry_step!(sim,cfg,mesh)
    rhs = entry_rhs!(sim,cfg,mesh)
    u,dt = sim.u,mesh.dt
    copyto!(sim.u_start,u)
    @inbounds for cell in Flow.interior_cells(sim.grid), d in 1:3
        u[cell,d] += dt*mesh.coefficients[cell,d]*rhs[cell,d]
    end
    Flow.apply_side!(u,sim.grid,sim.boundaries.lower[3],3,:lower,0.)
    Flow.apply_side!(u,sim.grid,sim.boundaries.upper[3],3,:upper,0.)
    outlet = cfg.nz+2
    shift = sum(u[cell,2,3]-u[cell,outlet,3] for cell in mesh.cells)/length(mesh.cells)
    for cell in mesh.cells
        u[cell,outlet,3] += shift
    end
    phi = sim.potential_predictor
    iterations,_ = Flow.project!(sim,phi)
    Flow.refresh_tangential_side!(u,sim.grid,sim.boundaries.lower[3],3,:lower,0.)
    Flow.refresh_tangential_side!(u,sim.grid,sim.boundaries.upper[3],3,:upper,0.)
    sim.steps += 1
    sim.time += dt
    sim.last_dt = dt
    sim.last_poisson_iterations = iterations
    change = 0.0
    @inbounds for cell in Flow.interior_cells(sim.grid), d in 1:3
        change = max(change,abs(u[cell,d]-sim.u_start[cell,d]))
    end
    change*cfg.diameter^2/(dt*cfg.nu*cfg.peak),shift
end

function run_entry(cfg,mesh)
    sim = entry_initial(cfg,mesh)
    history = Dict{String,Any}[]
    maxshift = 0.
    for iteration in 1:cfg.limit
        residual,shift = entry_step!(sim,cfg,mesh)
        maxshift = max(maxshift,abs(shift))
        if !isfinite(residual) || residual>1e4 || maximum(abs,sim.u)>3cfg.peak
            invalid("입구 반복 불안정, $iteration 단계")
        end
        if iteration==1 || iteration%50==0 || residual<=cfg.tol || iteration==cfg.limit
            push!(history,Dict{String,Any}("step"=>iteration,"residual"=>residual,
                "max_div_s_1"=>Flow.max_divergence(sim),"outlet_shift_m_s"=>shift))
        end
        if residual<=cfg.tol
            gauge = sum(sim.potential_predictor[cell,cfg.nz+1] for cell in mesh.cells)/length(mesh.cells)
            @. sim.pressure = (sim.potential_predictor-gauge)/mesh.dt
            Flow.fill_pressure_ghosts!(sim.pressure,sim.grid)
            return (;sim,history,maxshift)
        end
        if iteration==cfg.limit
            invalid("입구 정상 해석 미수렴, $iteration 단계, 무차원 잔차 $residual")
        end
    end
end

# 축 속도와 유량은 z 면에서, 압력과 횡방향 속도는 각 압력 층에서 측정한다.
function entry_checks(cfg,mesh,run)
    sim = run.sim
    u = sim.u
    h = cfg.mac.h
    count = length(mesh.cells)
    flux = [sum(u[cell,k,3] for cell in mesh.cells)*h^2 for k in 2:cfg.nz+2]
    pressure = [sum(sim.pressure[cell,k] for cell in mesh.cells)*cfg.density/count for k in 2:cfg.nz+1]
    peak = [maximum(u[cell,k,3] for cell in mesh.cells) for k in 2:cfg.nz+2]
    transverse = Float64[]
    normal = 0.0
    for k in 2:cfg.nz+1
        speed = 0.
        for cell in mesh.cells
            cross2 = 0.
            for d in 1:2
                next = cell+CartesianIndex(d==1,d==2)
                cross2 += ((u[cell,k,d]+u[next,k,d])/2)^2
                if !mesh.open[cell,d]
                    normal = max(normal,abs(u[cell,k,d]))
                end
                if !mesh.open[next,d]
                    normal = max(normal,abs(u[next,k,d]))
                end
            end
            speed = max(speed,sqrt(cross2))
        end
        push!(transverse,speed)
    end
    # 압력차를 독립적으로 뺀 운동량 잔차를 마지막 속도장에서 다시 계산한다.
    rhs = entry_rhs!(sim,cfg,mesh)
    balance = 0.
    for cell in Flow.interior_cells(cfg.mac), d in 1:3
        if mesh.coefficients[cell,d]>0 && cell[d]>2
            grad = (sim.pressure[cell]-sim.pressure[cell-Flow.unit_offset(d)])/h
            balance = max(balance,abs(rhs[cell,d]-grad))
        end
    end
    scale = cfg.diameter^2/(cfg.peak*cfg.nu)
    divergence = Flow.max_divergence(sim)
    spread = maximum(abs,flux .- first(flux))/first(flux)
    outlet_difference = maximum(abs(u[cell,cfg.nz+2,3]-u[cell,cfg.nz+1,3]) for cell in mesh.cells)
    if !all(isfinite,pressure) || !isfinite(balance) || balance*scale>2cfg.tol ||
            divergence*cfg.diameter/cfg.peak>1e-7 || normal!=0 || spread>1e-7
        invalid("3D 정상 운동량 또는 연속 수지 실패")
    end
    if minimum(u[cell,cfg.nz+2,3] for cell in mesh.cells)<0 || outlet_difference>0.002cfg.peak
        invalid("출구 역류 또는 축방향 변화가 큽니다. 길이를 늘려 확인하세요")
    end
    # 끝에서 1D 떨어진 층과 그 앞 0.5D 사이의 압력 기울기다.
    last_layer = cfg.nz-cfg.n
    first_layer = last_layer-div(cfg.n,2)
    gradient = (pressure[first_layer]-pressure[last_layer])/((last_layer-first_layer)*h)
    checks = Dict{String,Any}("state"=>"steady_entry_3d","steps"=>sim.steps,"pseudo_dt_s"=>mesh.dt,
        "scope"=>"3D 원관 입구, 유체 칸 중심 판정과 원호 점성 보정. 마지막 압력 층 평균 0 Pa.",
        "area_m2"=>count*h^2,"active_cells"=>count*cfg.nz,"history"=>run.history,
        "relative_residual"=>last(run.history)["residual"],"momentum_residual"=>balance*scale,
        "max_divergence_s_1"=>divergence,"wall_normal_m_s"=>normal,"max_flux_spread"=>spread,
        "net_outward_kg_s"=>cfg.density*(last(flux)-first(flux)),
        "inlet_m3_s"=>first(flux),"outlet_m3_s"=>last(flux),
        "outlet_mismatch_m_s"=>outlet_difference,"max_outlet_shift_m_s"=>run.maxshift,
        "drop_first_last_Pa"=>first(pressure)-last(pressure),"downstream_loss_Pa_m"=>gradient,
        "gradient_interval_m"=>[(first_layer-0.5)*h,(last_layer-0.5)*h],
        "face_z_m"=>collect(0:cfg.nz).*h,"layer_z_m"=>(collect(1:cfg.nz).-0.5).*h,
        "section_flow_m3_s"=>flux,"axial_peak_m_s"=>peak,"mean_pressure_Pa"=>pressure,
        "transverse_max_m_s"=>transverse)
    for (key,value) in checks
        check_scalar(value,key)
    end
    checks
end

function solve_entry_pipe(prepared)
    cfg = prepared.entry
    mesh = entry_mesh(cfg)
    run = run_entry(cfg,mesh)
    checks = entry_checks(cfg,mesh,run)
    checks["settings"]=settings_trace(prepared.log)
    result = (;simulation=run.sim,decisions=prepared.log)
    (;result,checks,plan=prepared.plan)
end
