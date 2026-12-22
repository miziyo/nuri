function simscape_lib_fluid_systems_receiver_2p(output_folder,cases)
% 511a 비포화 초기 상태와 포화 초기 상태에서 벽 열유속, 두 상의 상태와 액위를 읽는다.
if nargin < 1
    output_folder = fullfile(fileparts(mfilename('fullpath')),'..','data');
end
if nargin < 2
    cases = 1:12;
end
load_system('fl_lib');
load_system('SimscapeFluids_lib');
load_system('nesl_utility');
F = 'SimscapeFluids_lib/Two-Phase Fluid/Tanks & Accumulators/Receiver Accumulator (2P)';
L = 'fl_lib/Two-Phase Fluid/';
sensor = [L 'Sensors/Pressure, Temperature & Internal Energy Sensor (2P)'];
table = two_phase_basic_models('P1');
for k = cases
    model = sprintf('nuri511a_%d_%d',k,randi(1e8));
    new_system(model);
    cleanup = onCleanup(@() close_system(model,0));
    params = {'saturated_init','false'};
    wall = 390;
    if k == 10
        params = {'tau_vap_cond','0.025'};
        wall = 355;
    elseif k == 2
        wall = 340;
        params = [params,{'V_frac_liq_init','0.21'}];
    elseif k == 3
        params = [params,{'p_init','0.5','V_frac_liq_init','0.72','volume','2','tank_area','0.7','hc_liq','48','hc_vap','28'}];
        wall = 430;
    elseif k == 4 || k == 5
        params = {};
        if k == 5
            wall = 355;
        end
    end
    blocks = {
        {[L 'Utilities/Two-Phase Fluid Properties (2P)'],table.blocks{1}.params,{'n0'},{'R1'},{},[]}
        {F,params,{'n0','liq','h','BV','BL'},{'L1','L2','L3','R1','R2'},{},1}
        {sensor,{'temperature','true','internal_energy','true'},{'n0'},{'L1'},{},[2 3 4]}
        {sensor,{'pressure','false','temperature','true','internal_energy','true'},{'liq'},{'L1'},{},[5 6]}
        {'fl_lib/Thermal/Thermal Sources/Temperature Source',{'temperature',num2str(wall),'temperature_unit','K'},{'wall'},{'L1'},{},[]}
        {'fl_lib/Thermal/Thermal Sensors/Heat Flow Rate Sensor',{},{'wall','h'},{'L1','R2'},{},7}
    };
    if k == 11 || k == 12
        ports = {'BL','BV'};
        add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/flow'],'constant','0.001','constant_unit','kg/s');
        blocks{end+1} = {[L 'Elements/Reservoir (2P)'],{'energy_spec','foundation.enum.ReservoirEnergySpec2P.Quality','reservoir_quality','0.35'},{'in'},{'L1'},{},[]};
        blocks{end+1} = {[L 'Sources/Flow Rate Source (2P)'],{'power_spec','foundation.enum.power_spec.none'},{'in',ports{k-10}},{'L1','R1'},{'flow'},[]};
    elseif k >= 6 && k <= 9
        ports = {'BL','BV','BL','BV'};
        flow = [0.03 0.001 -0.03 -0.001];
        T = [320 415 320 415];
        add_block('fl_lib/Physical Signals/Sources/PS Constant',[model '/flow'],'constant',num2str(flow(k-5)),'constant_unit','kg/s');
        blocks{end+1} = {[L 'Elements/Reservoir (2P)'],{'reservoir_temperature',num2str(T(k-5)),'reservoir_temperature_unit','K'},{'in'},{'L1'},{},[]};
        blocks{end+1} = {[L 'Sources/Flow Rate Source (2P)'],{'power_spec','foundation.enum.power_spec.none'},{'in',ports{k-5}},{'L1','R1'},{'flow'},[]};
    end
    nuri_lib_fluid_systems_wire(model,blocks);
    set_param([model '/y2_ps'],'Unit','Pa');
    for j = [4 6]
        set_param(sprintf('%s/y%d_ps',model,j),'Unit','J/kg');
    end
    out = sim(model,'TimeOut',90);
    data = [out.tout(:),out.yout];
    assert(isequal(size(data),[101,8]) && all(isfinite(data),'all'));
    file = sprintf('simscape_lib_fluid_systems_receiver_2p_%02d.csv',k);
    fid = fopen(fullfile(output_folder,file),'w');
    assert(fid >= 0);
    closer = onCleanup(@() fclose(fid));
    fprintf(fid,'t_s,L,p_Pa,T_vap_K,u_vap_J_kg,T_liq_K,u_liq_J_kg,Q_H_W\n');
    fprintf(fid,[repmat('%.17e,',1,7) '%.17e\n'],data');
    fprintf('511a %d: p=%.12g L=%.12g Q=%.12g\n',k,data(end,3),data(end,2),data(end,8));
    clear closer cleanup
end
end
