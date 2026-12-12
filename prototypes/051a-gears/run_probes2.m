% 051a 시험 묶음 2: 반대 방향 계수, 유효 범위 오류, 가변 효율.
here = fileparts(mfilename('fullpath'));
addpath(here);
data = fullfile(here, 'data');
SG = 'sdl_lib/Gears/Simple Gear';
HD = 'sdl_lib/Gears/Harmonic Drive';
VE = 'sdl_lib/Gears/Simple Gear with Variable Efficiency';
LD = 'sdl.enum.gear_efficiencies_load.loadDependent';
wB = '0.4*sin(2*u) + 0.05*sin(17*u)';
tF = '8*cos(3*u) + 1.5';
probes = {
  'LD5', SG, {'ratio','2','friction_model',LD,'T_noload','0.3','T_nom','5','efficiency_nom','0.7','w_thr','0.01'}, {'L',1,'r','V',wB; 'R',1,'r','T',tF}
  'LD6', SG, {'ratio','3','rotation_direction','sdl.enum.shaftOutputDirection.same','friction_model',LD,'T_noload','0.2','T_nom','4','efficiency_nom','0.75','w_thr','0.02'}, {'L',1,'r','V',wB; 'R',1,'r','T',tF}
  'LD7', SG, {'ratio','0.5','friction_model',LD,'T_noload','0.1','T_nom','3','efficiency_nom','0.9','w_thr','0.01'}, {'L',1,'r','V',wB; 'R',1,'r','T','3*cos(3*u) + 0.5'}
  'LD2', SG, {'ratio','3','rotation_direction','sdl.enum.shaftOutputDirection.same','friction_model',LD,'T_noload','0.5','T_nom','2','efficiency_nom','0.6','w_thr','0.1'}, {'L',1,'r','V',wB; 'R',1,'r','T',tF}
  'HL1', HD, {'n_ellipse','100','n_circle','102','friction_model',LD,'T_noload','0.01','T_nom','5','efficiency_nom','0.8','w_thr','0.01'}, {'L',1,'r','V','40*sin(2*u) + 2*sin(17*u)'; 'R',1,'r','T','8*cos(3*u) + 1.5'}
  'VE1', VE, {'ratio','2','min_efficiency','0.05','pwr_thr','0.01'}, {'L',1,'s','S','0.6 + 0.5*sin(5*u)'; 'L',2,'r','V',wB; 'R',1,'r','T',tF}
};
for k = 1:size(probes, 1)
  try
    gear_probe(data, probes{k, 1}, probes{k, 2}, probes{k, 3}, probes{k, 4}, 2);
  catch err
    fprintf('%s FAILED: %s\n', probes{k, 1}, err.message);
    for c = 1:numel(err.cause)
      fprintf('  cause: %s\n', err.cause{c}.message);
      for c2 = 1:numel(err.cause{c}.cause)
        fprintf('    cause: %s\n', err.cause{c}.cause{c2}.message);
      end
    end
  end
end
