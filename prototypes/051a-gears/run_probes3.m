% 051a 시험 묶음 3: 표 바깥, 열, 점성, 유효 범위.
here = fileparts(mfilename('fullpath'));
addpath(here);
data = fullfile(here, 'data');
SG = 'sdl_lib/Gears/Simple Gear';
HD = 'sdl_lib/Gears/Harmonic Drive';
VE = 'sdl_lib/Gears/Simple Gear with Variable Efficiency';
LD = 'sdl.enum.gear_efficiencies_load.loadDependent';
TL = 'sdl.enum.gear_efficiencies_load.temperatureLoad';
tab = {'temperature_TLU','[280 300 320 340]','load_TLU','[1 5 10]','efficiency_TLU2','[0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]'};
t0 = {'temperature_specify','on','temperature_priority','High','temperature','270'};
probes = {
  'TL3', SG, [{'ratio','2','friction_model',TL,'w_thr','0.01','thermal_mass','0.5','mu_visc','[0.01 0.02]'}, tab, t0], ...
     {'L',1,'r','V','30*sin(2*u) + 3'; 'R',1,'r','T','30*cos(3*u) + 2'}
  'VE2', VE, {'ratio','2','min_efficiency','0.2','pwr_thr','0.01','mu_visc','[0.01 0.02]','thermal_port','simscape.enum.thermaleffects.model','thermal_mass','1','temperature_specify','on','temperature_priority','High','temperature','290'}, ...
     {'L',1,'s','S','0.4 + 0.5*sin(5*u)'; 'L',2,'r','V','3*sin(2*u) + 0.2'; 'R',1,'r','T','4*cos(3*u) + 1'}
  'HL2', HD, {'n_ellipse','100','n_circle','102','friction_model',LD,'T_noload','0.01','T_nom','5','efficiency_nom','0.8','w_thr','0.01','mu_visc','[0.001 0.01]'}, ...
     {'L',1,'r','V','40*sin(2*u) + 2*sin(17*u)'; 'R',1,'r','T','8*cos(3*u) + 1.5'}
};
for k = 1:size(probes, 1)
  try
    gear_probe(data, probes{k, 1}, probes{k, 2}, probes{k, 3}, probes{k, 4}, 2);
  catch err
    fprintf('%s FAILED: %s\n', probes{k, 1}, err.message);
    for c = 1:numel(err.cause), fprintf('  cause: %s\n', err.cause{c}.message); end
  end
end
% 유효 범위: 짧게 풀어 컴파일 오류만 본다.
base_ld = {'ratio','2','friction_model',LD,'T_noload','0.1','T_nom','5','efficiency_nom','0.8','w_thr','0.01'};
base_tl = [{'ratio','2','friction_model',TL,'w_thr','0.01'}, tab];
checks = {
  'ld_ok', SG, base_ld
  'ld_Tnoload0', SG, [base_ld, {'T_noload','0'}]
  'ld_Tnom0', SG, [base_ld, {'T_nom','0'}]
  'ld_eta0', SG, [base_ld, {'efficiency_nom','0'}]
  'ld_eta1', SG, [base_ld, {'efficiency_nom','1'}]
  'ld_eta_edge', SG, [base_ld, {'efficiency_nom','0.96'}]
  'ld_wthr0', SG, [base_ld, {'w_thr','0'}]
  'tl_eff1', SG, [base_tl, {'efficiency_TLU2','[0.85 0.8 0.75; 1 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]'}]
  'tl_eff0', SG, [base_tl, {'efficiency_TLU2','[0.85 0.8 0.75; 0 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]'}]
  'tl_load0', SG, [base_tl, {'load_TLU','[0 5 10]'}]
  'tl_loadneg', SG, [base_tl, {'load_TLU','[-1 5 10]'}]
  'tl_loaddec', SG, [base_tl, {'load_TLU','[1 10 5]'}]
  'tl_size', SG, [base_tl, {'load_TLU','[1 5]'}]
  've_min0', VE, {'min_efficiency','0'}
  've_min1', VE, {'min_efficiency','1'}
  've_pth0', VE, {'pwr_thr','0'}
  'hd_ld_rot', HD, {'model_circular_spline_rotation','true','friction_model',LD}
};
for k = 1:size(checks, 1)
  try
    gear_probe(data, ['chk_' checks{k, 1}], checks{k, 2}, checks{k, 3}, {'L',1,'r','V','sin(u)'; 'R',1,'r','T','cos(u)'}, 0.01);
    fprintf('CHECK %s: OK\n', checks{k, 1});
  catch err
    msg = err.message;
    if ~isempty(err.cause), msg = err.cause{1}.message; end
    fprintf('CHECK %s: ERROR %s\n', checks{k, 1}, msg);
  end
end
