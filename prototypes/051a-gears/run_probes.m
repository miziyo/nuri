% 051a 시험 묶음. 배치 MATLAB으로 실행한다: run('run_probes.m')
here = fileparts(mfilename('fullpath'));
addpath(here);
data = fullfile(here, 'data');
SG = 'sdl_lib/Gears/Simple Gear';
HD = 'sdl_lib/Gears/Harmonic Drive';
VE = 'sdl_lib/Gears/Simple Gear with Variable Efficiency';
LD = 'sdl.enum.gear_efficiencies_load.loadDependent';
TL = 'sdl.enum.gear_efficiencies_load.temperatureLoad';
% B 속도 원천 (0을 천천히 지남), F 토크 원천 (0을 지나고 T_nom을 넘음): 네 사분면과 낮은 속도.
wB = '0.4*sin(2*u) + 0.05*sin(17*u)';
tF = '8*cos(3*u) + 1.5';
probes = {
  'LD1', SG, {'ratio','2','friction_model',LD,'T_noload','0.1','T_nom','5','efficiency_nom','0.8','w_thr','0.01'}, ...
     {'L',1,'r','V',wB; 'R',1,'r','T',tF}
  'LD2', SG, {'ratio','3','rotation_direction','sdl.enum.shaftOutputDirection.same','friction_model',LD,'T_noload','0.5','T_nom','2','efficiency_nom','0.6','w_thr','0.1'}, ...
     {'L',1,'r','V',wB; 'R',1,'r','T',tF}
  'LD3', SG, {'ratio','2','friction_model',LD,'T_noload','0.3','T_nom','5','efficiency_nom','0.7','w_thr','0.05'}, ...
     {'L',1,'r','T','3*cos(4*u) + 0.5'; 'R',1,'r','V','0.3*sin(3*u) - 0.05'}
  'LD4', SG, {'ratio','2','friction_model',LD,'T_noload','0.1','T_nom','5','efficiency_nom','0.8','w_thr','0.01','mu_visc','[0.01 0.02]'}, ...
     {'L',1,'r','V',wB; 'R',1,'r','T',tF}
  'TL1', SG, {'ratio','2','friction_model',TL,'temperature_TLU','[280 300 320 340]','load_TLU','[1 5 10]', ...
     'efficiency_TLU2','[0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]','w_thr','0.01','thermal_mass','2','temperature','285'}, ...
     {'L',1,'r','V','20*sin(2*u) + 2'; 'R',1,'r','T','12*cos(3*u) + 1'}
  'TL2', SG, {'ratio','3','rotation_direction','sdl.enum.shaftOutputDirection.same','friction_model',TL,'temperature_TLU','[280 300 320 340]','load_TLU','[1 5 10]', ...
     'efficiency_TLU2','[0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]','w_thr','0.1','thermal_mass','2','temperature','285'}, ...
     {'L',1,'r','T','6*cos(4*u) + 0.5'; 'R',1,'r','V','8*sin(3*u) - 0.5'}
  'HL1', HD, {'n_ellipse','100','n_circle','102','friction_model',LD,'T_noload','0.1','T_nom','5','efficiency_nom','0.9','w_thr','0.01'}, ...
     {'L',1,'r','V','40*sin(2*u) + 2*sin(17*u)'; 'R',1,'r','T','30*cos(3*u) + 5'}
  'HT1', HD, {'n_ellipse','100','n_circle','102','friction_model',TL,'temperature_TLU','[280 300 320 340]','load_TLU','[1 5 10]', ...
     'efficiency_TLU2','[0.85 0.8 0.75; 0.95 0.9 0.85; 0.9 0.82 0.7; 0.8 0.7 0.6]','w_thr','0.01','thermal_mass','2','T_init','285'}, ...
     {'L',1,'r','V','300*sin(2*u) + 20'; 'R',1,'r','T','300*cos(3*u) + 50'}
};
for k = 1:size(probes, 1)
  try
    gear_probe(data, probes{k, 1}, probes{k, 2}, probes{k, 3}, probes{k, 4}, 2);
  catch err
    fprintf('%s FAILED: %s\n', probes{k, 1}, err.message);
  end
end
