% os_sweep.m -- WEC-Sim driver for the OSWEC regular-wave RAO sweep (see generate_wecsim_reference.py).
% Runs one WEC-Sim simulation per wave period and writes the pitch record of body 1 (flap) to a CSV.
% Configuration comes from environment variables set by generate_wecsim_reference.py:
%   OS_CASE (case folder with OSWEC.slx, geometry, hydroData/oswec.h5), OS_OUT (record folder), OS_TAG,
%   OS_PERIODS (comma list), OS_DT, OS_END, OS_RAMP, OS_SOLVER, OS_WAVETYPE, OS_CIC.
% WEC-Sim's source folder must be on the MATLAB path (the WEC-Sim install instructions do this in startup.m).
here = fileparts(mfilename('fullpath'));
set(0,'DefaultFigureVisible','off');
caseDir = getenv('OS_CASE'); cd(caseDir);
copyfile(fullfile(here,'wecSimInputFile.m'), fullfile(caseDir,'wecSimInputFile.m'));
outDir = getenv('OS_OUT'); if ~exist(outDir,'dir'), mkdir(outDir); end
tag = getenv('OS_TAG');
periods = str2double(strsplit(getenv('OS_PERIODS'),','));
dtv = str2double(getenv('OS_DT')); stride = max(1, round(0.03/dtv));
for ip = 1:numel(periods)
    setenv('OS_PERIOD', num2str(periods(ip)));
    clear body waves simu output pto constraint ptoSim
    t0 = tic;
    run('initializeWecSim');
    simu.explorer = 'off';
    try, set_param('OSWEC','SimMechanicsOpenEditorOnUpdate','off'); catch, end
    sim(simu.simMechanicsFile, [], simset('SrcWorkspace','base'));
    run('stopWecSim');
    tt = output.bodies(1).time(:); yy = output.bodies(1).position(:,5);   % pitch (rad)
    idx = stride:stride:numel(tt);
    fn = fullfile(outDir, sprintf('%s_T%.3f.csv', tag, periods(ip)));
    fid = fopen(fn,'w');
    fprintf(fid,'# tag=%s period=%g wave_type=%s dt=%g solver=%s cicEndTime=%g ramp=%g endTime=%g amplitude=%.10g omega=%.10g wall_s=%.1f nsamples_total=%d\n', ...
        tag, periods(ip), waves.type, simu.dt, simu.solver, simu.cicEndTime, simu.rampTime, simu.endTime, waves.amplitude, waves.omega, toc(t0), numel(tt));
    fprintf(fid,'%.6f,%.10g\n',[tt(idx)'; yy(idx)']);
    fclose(fid);
    fprintf('OSRUN done %s T=%g wall=%.1f s samples=%d\n', tag, periods(ip), toc(t0), numel(tt));
    close all force
end
bdclose('all');
fprintf('OSRUN ALL DONE %s\n', tag);
