function simscape_lib_fluid_systems_refrigeration_cycle(folder, cases, transient)
% 513a 정격 초기화의 열교환기 상태를 읽는다. 냉매는 공통 물 물성표를 사용한다.
% 세 번째 인자는 false(정격), true(정격 속도의 과도 시험), 'speed'(속도 변화 시험)다.
if nargin < 1 || isempty(folder)
    folder=fullfile(fileparts(mfilename('fullpath')),'..','data');
end
if nargin < 2
    cases=1:5;
end
if nargin < 3
    transient=false;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
% 냉방 부하[W], 냉방 COP, 기계 효율, 응축·증발 압력[Pa], 과냉·과열[K]
ratings=[100 3 .95 200000 100000 5 10
         60 4 .90 200000 100000 5 10
         120 5 1 200000 100000 5 10
         150 4 .92 250000 90000 6 12
         90 3.5 .97 180000 105000 4 8];
for k=cases
    run_cycle(folder,k,ratings(k,:),transient);
end
end

function run_cycle(folder,k,rating,transient)
[~,tag]=fileparts(tempname);
model=['nuri513a_' tag];
new_system(model);
cleanup=onCleanup(@() close_system(model,0));
num=@(x)sprintf('%.17g',x);
table=two_phase_basic_models('P1');
ports={'n0','n1','n2','n3','f'};
domain='fluids.two_phase_fluid.thermodynamic_cycles.enum.RefrigerationCycleFluidDomain.Gas';
params={'cond_domain',domain,'evap_domain',domain,'evap_T_in_nominal','420','cond_T_in_nominal','293.15',...
    'Q_evap_nominal',num(rating(1)),'Q_evap_nominal_unit','W','COP_nominal',num(rating(2)),...
    'comp_eta_m',num(rating(3)),'p_cond_nominal',num(rating(4)),'p_cond_nominal_unit','Pa',...
    'p_evap_nominal',num(rating(5)),'p_evap_nominal_unit','Pa',...
    'delta_T_sub_nominal',num(rating(6)),'delta_T_sup_nominal',num(rating(7)),...
    'cond_mdot_nominal','0.1','evap_mdot_nominal','0.1'};
blocks={{'fl_lib/Two-Phase Fluid/Utilities/Two-Phase Fluid Properties (2P)',table.blocks{1}.params,{'f'},{'R1'},{},[]}};
add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/drive'],'constant','1');
for j=1:4
    T=293.15;
    if j>2
        T=420;
    end
    pressure=101325-mod(j-1,2)*1000;
    spec={'pressure_spec','foundation.enum.pressure_spec.specified','reservoir_temperature',num(T),'reservoir_temperature_unit','K',...
        'reservoir_pressure',num(pressure),'reservoir_pressure_unit','Pa'};
    blocks{end+1}={'fl_lib/Gas/Elements/Reservoir (G)',spec,ports(j),{'L1'},{},[]};
end
lib='SimscapeFluids_lib/Two-Phase Fluid/Thermodynamic Cycles/System-Level Refrigeration Cycle (2P)';
selectors={'L3','L4','R5','R6','L1'};
units={'W','W','W','kg/s'};
blocks{end+1}={lib,params,ports,selectors,{'drive'},1:numel(units)};
nuri_lib_fluid_systems_wire(model,blocks);
for i=1:numel(units)
    set_param(sprintf('%s/y%d_ps',model,i),'Unit',units{i});
end
if isequal(transient,'speed') || transient
    transient_replay(folder,model,k,isequal(transient,'speed'))
    return
end
% 정격 초기 상태만 읽는다. 과도 응답은 이 대조의 기준으로 삼지 않는다.
set_param(model,'StopTime','0','OutputOption','RefineOutputTimes','Refine','1','MinStepSizeMsg','error');
set_param(model,'SimscapeLogType','all','SimscapeLogName','simlog');
out=sim(model,'TimeOut',120);
assert(out.tout(1)==0 && size(out.yout,2)==4 && all(isfinite(out.yout),'all'));
cycle=out.simlog.b6;
cond=cycle.condenser;
evap=cycle.evaporator;
% 압축기 토출 과도 상태와 응축기 입구의 정격 초기 상태는 서로 다를 수 있다.
states=[first(evap.refrigerant.h_out,'J/kg') first(cond.refrigerant.h_in,'J/kg') ...
    first(cond.refrigerant.h_out,'J/kg') first(evap.refrigerant.h_in,'J/kg')];
gas=[gas_values(cond.external_fluid) gas_values(evap.external_fluid)];
row=[rating states gas out.yout(1,:)];
assert(all(isfinite(row)));
file=fullfile(folder,sprintf('simscape_lib_fluid_systems_refrigeration_cycle_%02d.csv',k));
fid=fopen(file,'w');
assert(fid>=0);
closer=onCleanup(@() fclose(fid));
fprintf(fid,['Q_evap_W,COP,eta_m,p_cond_Pa,p_evap_Pa,sub_K,sup_K,h1_J_kg,h2_J_kg,h3_J_kg,h4_J_kg,' ...
    'cond_kg_s,cond_hA_J_kg,cond_hB_J_kg,evap_kg_s,evap_hA_J_kg,evap_hB_J_kg,Qc0_W,Qe0_W,Pwr0_W,W0_kg_s\n']);
fprintf(fid,'%.17e',row(1));
fprintf(fid,',%.17e',row(2:end));
fprintf(fid,'\n');
fprintf('case=%d rated_gas_W=[%.12g %.12g] initial_W=[%.12g %.12g %.12g]\n',...
    k,gas(1)*(gas(3)-gas(2)),gas(4)*(gas(5)-gas(6)),out.yout(1,1:3));
end

function values=gas_values(node)
values=[first(node.mdot_A,'kg/s') first(node.h_A,'J/kg') first(node.h_B,'J/kg')];
end

function value=first(node,unit)
times=node.series.time;
assert(times(1)==0);
data=node.series.values(unit);
value=data(1);
end

function transient_replay(folder,model,k,speed_sweep)
% 건조 기체 회로에서 적분기만 바꾸고 기존 상대·절대 허용치와 101개 표본 시각은 유지한다.
set_param(model,'StopTime','0.001','OutputOption','SpecifiedOutputTimes',...
    'OutputTimes','linspace(0,0.001,101)','Solver','ode23t','MinStepSizeMsg','error',...
    'SimscapeLogType','all','SimscapeLogName','simlog');
if speed_sweep
    steps=[2.5e-6 2.5e-6 2.5e-6];
    speeds=[0.5 1.25 0];
else
    steps=[1e-5 5e-6 2.5e-6];
    speeds=ones(size(steps));
end
for level=1:numel(steps)
    if speed_sweep
        set_param([model '/drive'],'constant',sprintf('%.17g',speeds(level)));
    end
    set_param(model,'MaxStep',sprintf('%.12g',steps(level)));
    out=sim(model,'TimeOut',120);
    t=out.tout(:);
    assert(isequal(size(out.yout),[101 4]) && max(abs(t-linspace(0,0.001,101)'))<1e-13);
    node=out.simlog.b6;
    compressor=node.compressor;
    times=compressor.mdot.series.time;
    assert(isequal(t,times(:)));
    data=[t,out.yout,compressor.mdot.series.values('kg/s'),...
        compressor.h_in.series.values('J/kg'),compressor.h_out.series.values('J/kg'),...
        compressor.p_in.series.values('Pa'),compressor.p_out.series.values('Pa'),compressor.eta_v.series.values];
    assert(all(isfinite(data),'all'));
    if speed_sweep
        name=sprintf('simscape_lib_fluid_systems_refrigeration_cycle_speed_%02d_%03d.csv',k,100*speeds(level));
    else
        name=sprintf('simscape_lib_fluid_systems_refrigeration_trace_%02d_%d.csv',k,level);
    end
    write_trace(fullfile(folder,name),data)
    fprintf('cycle %d level %d speed=%.4g h=%.8g Qc=%.12g Qe=%.12g Pwr=%.12g\n',...
        k,level,speeds(level),steps(level),data(end,2:4));
end
end

function write_trace(file,data)
fid=fopen(file,'w');
assert(fid>=0);
closer=onCleanup(@() fclose(fid));
fprintf(fid,['t_s,Qc_W,Qe_W,Pwr_W,W_kg_s,mdot_kg_s,h_in_J_kg,h_out_J_kg,' ...
    'p_in_Pa,p_out_Pa,eta_v\n']);
format=['%.17e' repmat(',%.17e',1,size(data,2)-1) '\n'];
fprintf(fid,format,data');
end
