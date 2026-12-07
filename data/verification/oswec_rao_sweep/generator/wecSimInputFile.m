%% WEC-Sim input for the OSWEC regular-wave RAO sweep (driven by environment variables; see generate_wecsim_reference.py).
%% Same bodies, mass, inertia, constraint and PTO location as the WEC-Sim OSWEC example; PTO damping 0; body hydrodynamics from hydroData/oswec.h5.
simu = simulationClass();
simu.simMechanicsFile = 'OSWEC.slx';
simu.mode = 'normal';
simu.explorer = 'off';
simu.startTime = 0;
simu.rampTime = str2double(getenv('OS_RAMP'));
simu.endTime = str2double(getenv('OS_END'));
simu.solver = getenv('OS_SOLVER');
simu.dt = str2double(getenv('OS_DT'));
simu.cicEndTime = str2double(getenv('OS_CIC'));
simu.saveWorkspace = 0;

waves = waveClass(getenv('OS_WAVETYPE'));
waves.height = str2double(getenv('OS_HEIGHT'));
waves.period = str2double(getenv('OS_PERIOD'));

body(1) = bodyClass('hydroData/oswec.h5');
body(1).geometryFile = 'geometry/flap.stl';
body(1).mass = 127000;
body(1).inertia = [1.85e6 1.85e6 1.85e6];
body(2) = bodyClass('hydroData/oswec.h5');
body(2).geometryFile = 'geometry/base.stl';
body(2).mass = 999;
body(2).inertia = [999 999 999];

constraint(1)= constraintClass('Constraint1');
constraint(1).location = [0 0 -10];

pto(1) = ptoClass('PTO1');
pto(1).stiffness = 0;
pto(1).damping = 0;
pto(1).location = [0 0 -8.9];
