function simscape_lib_fluid_systems_hydraulic_tee(output_folder, cases)
% 500k 유압 티의 세 포트 체적 유량을 각각 계측한다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')), '..', 'data');
end
if nargin < 2
    cases = 1:16;
end
for k = cases
    [model,header] = tee_circuit(k);
    cleanup = onCleanup(@() close_system(model,0));
    out = sim(model,'TimeOut',60);
    data = [out.tout(:),out.yout];
    assert(abs(data(end,1)-1)<1e-12,'Incomplete run at t = %.12g',data(end,1));
    assert(isequal(size(data),[101,numel(split(header,','))]) && all(isfinite(data),'all'));
    file = sprintf('simscape_lib_fluid_systems_hydraulic_tee_%02d.csv',k);
    fid = fopen(fullfile(output_folder,file),'w');
    assert(fid >= 0);
    closer = onCleanup(@() fclose(fid));
    fprintf(fid,'%s\n',header);
    fmt = [repmat('%.17e,',1,size(data,2)-1) '%.17e\n'];
    fprintf(fid,fmt,data');
    fprintf('Tee %d: min=%.12g max=%.12g\n',k,min(data(:,2)),max(data(:,2)));
    clear closer cleanup
end
end

function [model,header] = tee_circuit(k)
num = @(value) num2str(value,17);
load_system('fl_lib');
load_system('sh_lib');
load_system('nesl_utility');
model = sprintf('nuri500k_%d_%d',k,randi(1e9));
new_system(model);
states = [3 1 1;1 3 1;1 1 3;3 1 2;1 3 2;2 3 1;3 2 1;1 2 3;2 1 3;1 1 1; ...
    2 2 2;2 2 2;2 2 2;2 2 2;2 2 2;2 2 2];
pressures = states(k,:)*1e6;
amplitudes = zeros(1,3);
if k >= 11
    amplitudes = [30000 -19000 8000];
    if k == 12 || k == 15
        amplitudes = [20 -40 50];
    elseif k == 16
        pressures = pressures + [0.5 0 -2];
        amplitudes = zeros(1,3);
    end
end
params = {};
if (k >= 4 && k <= 9) || k >= 13
    params = {'main_diam','0.015','branch_diam','0.009','kp_ab','1.2','kp_ba','0.85', ...
        'kp_aa1','1.8','kp_a1a','1.4','kp_a1b','2.2','kp_ba1','1.6'};
end
if ismember(k,[6,8,12,14,15,16])
    params = [params,{'lam_spec','2','Re_cr','210'}];
elseif k == 13
    params = [params,{'B_lam','0.987'}];
end
PS = 'fl_lib/Physical Signals/Sources/';
H = 'fl_lib/Hydraulic/';
prop = {'density','870','viscosity_kin','2e-5','bulk','1.5e9','alpha','0','suppress_warning','true'};
blocks = {
    {[H 'Hydraulic Utilities/Custom Hydraulic Fluid'],prop,{'n0'},{'R1'},{},[]}
    {[H 'Hydraulic Elements/Hydraulic Reference'],{},{'ref'},{'L1'},{},[]}
    };
for i = 1:3
    input = sprintf('p%d',i);
    node = sprintf('n%d',i-1);
    port = sprintf('a%d',i);
    if amplitudes(i) == 0
        add_block([PS 'PS Constant'],[model '/' input],'constant',num(pressures(i)),'constant_unit','Pa');
    else
        add_block([PS 'PS Sine Wave'],[model '/' input],'bias',num(pressures(i)), ...
            'amplitude',num(abs(amplitudes(i))),'phase',num(pi*(amplitudes(i)<0)), ...
            'frequency_SI','1','frequency_SI_unit','Hz');
    end
    blocks{end+1,1} = {[H 'Hydraulic Sources/Hydraulic Pressure Source'],{},{'ref',node},{'R2','L1'},{input},[]};
    blocks{end+1,1} = {[H 'Hydraulic Sensors/Hydraulic Flow Rate Sensor'],{},{node,port},{'L1','R2'},{},[2*i-1,2*i]};
end
blocks{end+1,1} = {'sh_lib/Local Hydraulic Resistances/T-junction',params,{'a1','a2','a3'},{'L1','R1','L2'},{},[]};
header = 't_s,q_A,mdot_A,q_B,mdot_B,q_A1,mdot_A1';
nuri_lib_fluid_systems_wire(model,blocks);
% 세 압력의 작은 차이도 같은 시각에 대조할 수 있도록 고정 간격의 음함수 해법을 쓴다.
set_param(model,'Solver','ode14x','FixedStep','0.01','OutputOption','RefineOutputTimes','Refine','1');
for i = 1:3
    set_param(sprintf('%s/y%d_ps',model,2*i-1),'Unit','m^3/s');
    set_param(sprintf('%s/y%d_ps',model,2*i),'Unit','kg/s');
end
end
