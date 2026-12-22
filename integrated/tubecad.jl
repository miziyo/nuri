function tube_input(path,table)
    F.allowed(table,("name","units","model","cad","fluid","wall","external","resolution","structure"))
    get(table,"units",nothing)=="SI" || F.invalid("물성과 입구점은 SI 단위를 사용하세요")
    cad=get(table,"cad",nothing)
    cad isa AbstractDict || F.invalid("[cad]에 관벽 STL과 단위, 입구 지시를 넣으세요")
    file=get(cad,"stl",nothing)
    file isa String && endswith(lowercase(file),".stl") || F.invalid("cad.stl에 중공 관벽 STL 경로가 필요합니다")
    fluid=get(table,"fluid",nothing)
    fluid isa AbstractDict || F.invalid("fluid 표를 확인하세요")
    for key in ("pressure_drop_Pa","flow_m3_s")
        if haskey(fluid,key) && F.number(fluid,key)<=0
            F.invalid("STL 입구와 모순됩니다. 양의 구동을 지정하고 역방향은 입구점 또는 방향을 바꾸세요")
        end
    end
    geom=F.tube_geometry(normpath(joinpath(dirname(abspath(path)),file)),cad)
    actual=copy(table)
    delete!(actual,"cad")
    actual["model"]="round_developed"
    actual["pipe"]=geom.pipe
    return (;geom,actual,original=table)
end

function tube_report(io,fit)
    println(io,"STL 중공 직관 · ",fit["format"]," · 삼각형 ",fit["facets"],"개 · 원주 ",fit["segments"],"분할")
    println(io,"  적용한 원통  ",fit["warning"])
    @printf(io,"  내경 %.9g m   외경 %.9g m   길이 %.9g m\n",2fit["inner_radius_m"],2fit["outer_radius_m"],fit["length_m"])
    println(io,"  입구 지시 ",fit["selection"],"   단위 ",fit["length_unit"],"   흐름축 ",fit["axis"])
    println(io,"  입구 중심 [m] ",fit["inlet_center_m"],"   출구 중심 [m] ",fit["outlet_center_m"])
    @printf(io,"  꼭짓점 최대 편차 %.5g m   외벽 현과 호의 최대 간격 %.5g m\n",fit["vertex_fit_max_m"],fit["nominal_outer_sagitta_m"])
    @printf(io,"  STL − 적용 원통  벽 체적 %+.6f %%   전체 면적 %+.6f %%\n",100fit["volume_relative"],100fit["total_area_relative"])
    println(io,"  내벽은 유체 접촉, 외벽은 열 경계와 외압, 양쪽 환형 단면은 단열입니다.")
end

function tube_preview(dir,job)
    f=job.geom.fit
    p=job.actual
    save_table(joinpath(dir,"applied.toml"),p)
    open(joinpath(dir,"geometry.svg"),"w") do io
        label(x,y,v,n=16)=println(io,"<text x=\"$x\" y=\"$y\" font-size=\"$n\">$v</text>")
        a,b,L=f["inner_radius_m"],f["outer_radius_m"],f["length_m"]
        n=f["segments"]
        println(io,"""<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1150 640" width="1150" height="640">
        <rect width="1150" height="640" fill="#edf3f7"/><g font-family="Malgun Gothic, Noto Sans CJK KR, sans-serif" fill="#14334c">
        <rect x="25" y="89" width="440" height="450" rx="14" fill="white"/>
        <rect x="483" y="89" width="640" height="450" rx="14" fill="white"/>""")
        label(35,49,"중공 직관  /  "*escape_xml(first(p["name"],32)),25)
        label(754,46,"$(f["format"])  ·  $(f["facets"]) 면  ·  $n 분할")
        label(47,128,"입구 단면  ·  CAD 경계와 적용 원",19)
        for (k,ring) in enumerate(reverse(job.geom.profile))
            points=join(["$(245+159*x/b),$(317-159*y/b)" for (x,y) in ring]," ")
            col=k==1 ? "#cad9e1" : "#e5f7f6"
            println(io,"<polygon points=\"$points\" fill=\"$col\" stroke=\"#294866\" stroke-width=\"3\"/>")
            println(io,"<circle cx=\"245\" cy=\"317\" r=\"$(159*(k==1 ? 1 : a/b))\" fill=\"none\" stroke=\"#e07820\" stroke-width=\"1.7\" stroke-dasharray=\"5 5\"/>")
        end
        label(209,321,"유체 영역")
        label(60,514,"실선  삼각망 윤곽     /     주황 점선  해석 원")
        label(508,128,"선택한 유동 방향과 경계  ·  축척 별도",19)
        println(io,"""<rect x="559" y="196" width="484" height="140" fill="#cad9e1" stroke="#36516a"/>
        <rect x="559" y="$(266-70a/b)" width="484" height="$(140a/b)" fill="#e5f7f6" stroke="#13877f"/>
        <path d="M595 266 H1005 m-16 -8 l16 8 -16 8" fill="none" stroke="#087868" stroke-width="3"/>""")
        label(555,178,"입구")
        label(745,178,"외벽 열 경계")
        label(1001,178,"출구")
        label(716,367,"길이 $(short(1000L)) mm")
        label(522,405,"내경 $(short(2000a)) mm   /   외경 $(short(2000b)) mm")
        label(522,438,"입구 중심 [m]  "*join(short.(f["inlet_center_m"]),", "))
        label(522,471,"출구 중심 [m]  "*join(short.(f["outlet_center_m"]),", "))
        label(522,506,"유동축  "*join(short.(f["axis"]),", "))
        label(35,578,"삼각망 − 적용 원통   |   관벽 체적 $(short(100f["volume_relative"])) %    ·    전체 표면적 $(short(100f["total_area_relative"])) %    ·    외벽 현 높이 $(short(1e6*f["nominal_outer_sagitta_m"])) µm")
        label(35,612,f["warning"])
        println(io,"</g></svg>")
    end
end
