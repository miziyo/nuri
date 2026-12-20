# 명시적인 CLI 전용 형식. Julia 객체나 함수는 파일에서 불러오지 않는다.
module OctreeCheckpoint
import NuriCore, NuriFlow3D as F, SHA, TOML

const MAGIC = "NURI3DCP"
const VERSION_ID = UInt32(1)
const HEADER = 144
const DATA = HEADER + 32
const LIMIT = 2^31
const STEP_LIMIT = 10_000_000
fail(msg) = throw(ArgumentError("checkpoint: " * msg))
require(ok,msg) = ok || fail(msg)
kind(r) = r === nothing ? 0 : r isa F.OctreeForceRecorder ? 1 : 2
fields(s) = (s.u, s.face_velocity, s.pressure, s.potential_predictor, s.potential_corrector)
function hardware()
    require(Base.ENDIAN_BOM == 0x04030201 && Sys.WORD_SIZE == 64, "requires little-endian 64-bit runtime")
end

# 실행별로 바뀔 수 있는 종료 시각과 파일 위치만 제외한다.
function finite_settings(x)
    x isa AbstractDict && return all(finite_settings,values(x))
    x isa AbstractVector && return all(finite_settings,x)
    !(x isa AbstractFloat) || isfinite(x)
end

function config_id(params)
    require(finite_settings(params),"non-finite setting")
    p = deepcopy(params)
    pop!(p,"checkpoint",nothing)
    pop!(p["time"],"end_time",nothing)
    haskey(p,"output") && pop!(p["output"],"history",nothing)
    data = IOBuffer()
    TOML.print(data,p; sorted=true)
    geometry = get(p,"geometry",Dict())
    if haskey(geometry,"stl")
        path = geometry["stl"]
        require(isfile(path),"missing geometry file")
        write(data,open(SHA.sha256,path))
    end
    SHA.sha256(take!(data))
end

function grid_id(s,r)
    m = s.mesh
    ctx = SHA.SHA2_256_CTX()
    for x in (m.centers,m.sizes,m.face_lower,m.face_upper,m.face_axis,m.face_boundary,
              m.face_area,m.face_center,m.face_distance,s.fluid_fraction,s.first_moment,s.face_fraction)
        SHA.update!(ctx,reinterpret(UInt8,vec(x)))
    end
    if r !== nothing
        SHA.update!(ctx,reinterpret(UInt8,r.inside))
    end
    SHA.digest!(ctx)
end

# 격자 메타데이터와 설정을 묶어 실제 격자를 생성하기 전에도 교차 검사한다.
function binding(id,grid,k,nc,nf)
    io = IOBuffer()
    write(io,id,grid,Int64(k),Int64(nc),Int64(nf))
    SHA.sha256(take!(io))
end

function check_target(path)
    require(!isempty(strip(path)) && !occursin('\0',path) && isdir(dirname(path)), "invalid output path")
    require(!ispath(path) && !islink(path),"refusing existing output: $path")
end

# 같은 디렉터리에서 완성한 파일을 하드 링크로 원자적 공개한다.
# 다른 프로세스가 목적지를 먼저 만들면 실패하고 기존 파일은 보존된다.
function publish(writer,path; hook=identity)
    check_target(path)
    tmp,io = mktemp(dirname(path); cleanup=false)
    try
        close(io)
        writer(tmp)
        hook(:before)
        hardlink(tmp,path)
        hook(:after)
    finally
        isopen(io) && close(io)
        rm(tmp;force=true)
    end
    path
end

function paths(params)
    cp = params["checkpoint"]
    require(cp isa AbstractDict, "expected [checkpoint]")
    require(all(k -> k in ("save_prefix","every_steps","resume_from"), keys(cp)), "unknown option")
    t = get(params,"time",Dict())
    require(get(get(params,"grid",Dict()),"type","")=="octree" && get(t,"mode","")=="transient",
            "requires grid.type=octree and time.mode=transient")
    finish = get(t,"end_time",nothing)
    require(finish isa Real && !(finish isa Bool) && isfinite(finish) && finish>0, "explicit end_time in seconds required")
    function path(section,key)
        haskey(section,key) || return nothing
        x = section[key]
        require(x isa String && !isempty(strip(x)) && !occursin('\0',x) &&
                !isempty(basename(x)) && basename(x) ∉ (".",".."),"invalid $key")
        abspath(x)
    end
    prefix = path(cp,"save_prefix")
    input = path(cp,"resume_from")
    output = path(get(params,"output",Dict()),"history")
    require(prefix !== nothing || input !== nothing,"set save_prefix or resume_from")
    require((prefix !== nothing)==haskey(cp,"every_steps"),"set save_prefix and every_steps together")
    every = get(cp,"every_steps",1)
    require(every isa Integer && !(every isa Bool) && 1<=every<=STEP_LIMIT,"invalid every_steps")
    input === nothing || require(isfile(input) && !islink(input),"input must be a regular file")
    output === nothing || check_target(output)
    if prefix !== nothing
        check_target(prefix)
        stem = basename(prefix)*".step-"
        require(!any(n->startswith(n,stem),readdir(dirname(prefix))),"save_prefix is already in use")
        if output !== nothing
            require(realpath(dirname(prefix))!=realpath(dirname(output)) ||
                    (basename(prefix)!=basename(output) && !startswith(basename(output),stem)),
                    "history and checkpoint names overlap")
        end
    end
    (; prefix,input,output,every)
end

function expected(nc,nf,n,k)
    require(1<=nc<=LIMIT÷48 && 1<=nf<=LIMIT÷8 && 1<=n<=STEP_LIMIT && k in 0:2,"invalid dimensions")
    size = DATA + 8*(6nc+nf+(k==1 ? 6 : 0)+n*(k==0 ? 2 : 6))
    require(size<=LIMIT,"file exceeds v1 limit")
    size
end

# 헤더와 본문을 고정 크기 버퍼로 검사한다. 체크섬 자리만 건너뛴다.
function digest(io)
    seekstart(io)
    ctx = SHA.SHA2_256_CTX()
    SHA.update!(ctx,read(io,HEADER))
    seek(io,DATA)
    buf = Vector{UInt8}(undef,65536)
    while !eof(io)
        n = readbytes!(io,buf)
        SHA.update!(ctx,buf,n)
    end
    SHA.digest!(ctx)
end

# 원본 파일의 숫자로 배열 크기를 정하지 않는다. 격자를 만들기 전 전수 검사한다.
function inspect(io,id)
    hardware()
    seekstart(io)
    require(DATA<=filesize(io)<=LIMIT,"invalid file length")
    require(String(read(io,8))==MAGIC,"invalid identifier (raw files are unsupported)")
    require(read(io,UInt32)==VERSION_ID,"unsupported version")
    require(read(io,UInt32)==Base.ENDIAN_BOM && read(io,Int64)==64,"expected little-endian Float64")
    k,nc,nf,n,it = ntuple(_->read(io,Int64),5)
    t,dt = read(io,Float64),read(io,Float64)
    require(filesize(io)==expected(nc,nf,n,k),"file length does not match header")
    require(isfinite(t) && 0<dt<=t && 0<=it<=600,"invalid time or iteration count")
    signature = read(io,32)
    grid = read(io,32)
    require(signature==binding(id,grid,k,nc,nf),"settings, dimensions or grid changed")
    require(position(io)==HEADER,"header layout")
    hash = read(io,32)
    require(digest(io)==hash,"SHA256 mismatch")
    seek(io,DATA)
    buf = Vector{Float64}(undef,8192)
    remaining = 6nc+nf+(k==1 ? 6 : 0)
    while remaining>0
        count = min(remaining,length(buf))
        part = view(buf,1:count)
        read!(io,part)
        require(all(isfinite,part),"non-finite field or recorder")
        remaining -= count
    end
    # 보정 투영의 압력 관계도 고정 크기 버퍼로 확인한다.
    history = position(io)
    other = similar(buf)
    for first in 0:length(buf):nc-1
        len = min(length(buf),nc-first)
        seek(io,DATA+8*(3nc+nf+first))
        read!(io,view(buf,1:len))
        seek(io,DATA+8*(5nc+nf+first))
        read!(io,view(other,1:len))
        require(all(i -> buf[i]==other[i]*2/dt,1:len),"inconsistent pressure and corrector")
    end
    seek(io,history)
    clock = 0.0
    for i in 1:n
        delta = read(io,Float64)
        iterations = read(io,Int64)
        finish = clock + delta
        require(isfinite(finish) && finish>clock && 0<=iterations<=600,"bad step record")
        if k!=0
            mid = read(io,Float64)
            width = k==1 ? finish-clock : delta
            require(mid==clock+width/2,"force history time mismatch")
            require(all(isfinite,ntuple(_->read(io,Float64),3)),"non-finite force")
        end
        if i==n
            require(dt==delta && it==iterations && t==finish,"terminal step mismatch")
        end
        clock = finish
    end
    require(eof(io),"unexpected trailing data")
    (; k,nc,nf,n,it,t,dt,grid,hash)
end

function setup(params)
    log = NuriCore.DecisionLog()
    cfg = F.prepare_octree_case(params; log)
    require(cfg.mode=="transient","not a transient case")
    s = F.OctreeFlowSimulation(cfg.mesh,cfg.boundaries;cfg.options...)
    r = cfg.shape === nothing ? nothing : F.make_octree_recorder(s,
        F.octree_force_box(cfg.shape,cfg.report_table,cfg.fine_size)...,cfg.force_method)
    # Heun 기록기는 이미 간격과 반복 횟수를 기록한다.
    deltas = kind(r)==2 ? r.intervals : Float64[]
    iterations = kind(r)==2 ? r.iterations : Int[]
    (; cfg,log,s,r,deltas,iterations,grid=grid_id(s,r))
end

function save(path,state,id; hook=identity)
    hardware()
    (;s,r,deltas,iterations,grid) = state
    nc,nf,n,k = F.cell_count(s.mesh),F.face_count(s.mesh),s.steps,kind(r)
    bytes = expected(nc,nf,n,k)
    require(length(deltas)==length(iterations)==n,"incomplete step history")
    if k!=0
        require(length(r.times)==length(r.forces)==n && r.previous_time==s.time,"incomplete force history")
        k==2 && require(r.previous_step==n,"recorder step mismatch")
    end
    publish(path;hook) do tmp
        open(tmp,"w+") do io
            write(io,MAGIC,VERSION_ID,Base.ENDIAN_BOM,Int64(64),Int64(k),Int64(nc),Int64(nf),
                  Int64(n),Int64(s.last_poisson_iterations),s.time,s.last_dt,binding(id,grid,k,nc,nf),grid,zeros(UInt8,32))
            require(position(io)==DATA,"header layout")
            for a in fields(s)
                write(io,a)
            end
            if k==1
                write(io,r.previous_momentum...,r.previous_transport...)
            end
            for i in 1:n
                write(io,deltas[i],Int64(iterations[i]))
                k==0 || write(io,r.times[i],r.forces[i]...)
            end
            require(position(io)==bytes,"payload layout")
            flush(io)
            hash = digest(io)
            seek(io,HEADER)
            write(io,hash)
            flush(io)
            inspect(io,id)
        end
    end
end

# 일치 여부 확인 후 새 실행 전용 객체에만 복원한다. 실패한 상태는 호출자에게 반환하지 않는다.
function restore(io,params,id)
    h = inspect(io,id)
    require(params["time"]["end_time"]>=h.t || params["time"]["end_time"]>h.t-h.dt,
            "end_time precedes the saved step")
    expected_kind = !haskey(params,"geometry") ? 0 :
        get(get(params,"report",Dict()),"force_method","control_volume")=="heun_balance" ? 2 : 1
    require(h.k==expected_kind,"recorder mismatch")
    state = setup(params)
    (;s,r,deltas,iterations) = state
    require(h.k==kind(r) && F.cell_count(s.mesh)==h.nc && F.face_count(s.mesh)==h.nf &&
            h.grid==state.grid,"mesh or recorder mismatch")
    seek(io,DATA)
    for a in fields(s)
        read!(io,a)
    end
    if h.k==1
        r.previous_momentum = ntuple(_->read(io,Float64),3)
        r.previous_transport = ntuple(_->read(io,Float64),3)
    end
    for i in 1:h.n
        push!(deltas,read(io,Float64))
        push!(iterations,read(io,Int64))
        if h.k!=0
            push!(r.times,read(io,Float64))
            push!(r.forces,ntuple(_->read(io,Float64),3))
        end
    end
    require(eof(io) && digest(io)==h.hash,"input changed while reading")
    s.time,s.last_dt,s.steps,s.last_poisson_iterations = h.t,h.dt,h.n,h.it
    h.k==0 || (r.previous_time=h.t)
    h.k==2 && (r.previous_step=h.n)
    state
end

function execute(model)
    hardware()
    require(model.solver=="flow3d","only flow3d is supported")
    params = model.params
    paths0 = paths(params)
    id = config_id(params)
    state = paths0.input === nothing ? setup(params) : open(io->restore(io,params,id),paths0.input,"r")
    (;cfg,log,s,r,deltas,iterations) = state
    first_step = s.steps
    function store_step()
        path = paths0.prefix*".step-"*lpad(string(s.steps),10,'0')*".ncp"
        elapsed = @elapsed save(path,state,id)
        println(stderr,"checkpoint step=",s.steps," time_s=",s.time," bytes=",filesize(path)," write_s=",elapsed," ",path)
    end
    function after_step(sim)
        if kind(r)!=2
            push!(deltas,sim.last_dt)
            push!(iterations,sim.last_poisson_iterations)
        end
        if paths0.prefix !== nothing && sim.steps % paths0.every == 0
            store_step()
        end
    end
    progress = F.run_transient!(s;end_time=cfg.end_time,recorder=r,monitor=after_step,monitor_every=1)
    if paths0.prefix !== nothing && s.steps>first_step && s.steps % paths0.every != 0
        store_step()
    end
    status = (steady=false,time=progress.time,steps=progress.steps,residual=NaN)
    report = F.build_octree_report(s,cfg.shape,cfg.report_table,cfg.fine_size;
        recorder=r,statistics_start=cfg.statistics_start,statistics_end=cfg.statistics_end)
    if paths0.output !== nothing
        publish(paths0.output) do tmp
            if cfg.format=="coefficients"
                F.write_octree_coefficients(tmp,r,F.dynamic_force_scale(s,cfg.report_table))
            else
                F.write_force_history(tmp,r,s,cfg.report_table)
            end
        end
    end
    F.FlowCaseResult(s,log,status,report,r)
end
end
