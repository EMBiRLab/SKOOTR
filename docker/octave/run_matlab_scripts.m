% Headless Octave driver for the two MATLAB scripts in CODE/Matlab.
% Env: SKOOTR_MATLAB_DIR (scripts), SKOOTR_OUT (output dir for PNG + values),
%      SKOOTR_IK_INPUT ("x y yaw pitch" used for the second visualizer run).
outdir = getenv('SKOOTR_OUT');
mdir = getenv('SKOOTR_MATLAB_DIR');
ik_in = str2num(getenv('SKOOTR_IK_INPUT'));
warning('off', 'all');
graphics_toolkit('gnuplot');  % headless; qt would need an X server
set(0, 'defaultfigurevisible', 'off');

disp('[octave] --- SKOOTR_leg_visualizer.m, inputs as shipped (x=220 y=-100 yaw=50 pitch=50) ---');
cd(mdir);
try
  SKOOTR_leg_visualizer
  printf('[octave] shipped inputs: q1=%.4f q2=%.4f\n', q1, q2);
catch err
  printf('[octave] shipped inputs are outside the leg workspace: %s\n', err.message);
end
close all

% Second run on a copy with the input block replaced (upstream file untouched).
src = fileread(fullfile(mdir, 'SKOOTR_leg_visualizer.m'));
src = regexprep(src, 'x = 220;', sprintf('x = %g;', ik_in(1)));
src = regexprep(src, 'y = -100;', sprintf('y = %g;', ik_in(2)));
src = regexprep(src, 'yaw = 50;', sprintf('yaw = %g;', ik_in(3)));
src = regexprep(src, 'pitch = 50;', sprintf('pitch = %g;', ik_in(4)));
tmpd = tempname(outdir);
mkdir(tmpd);
fid = fopen(fullfile(tmpd, 'leg_visualizer_input.m'), 'w');
fputs(fid, src);
fclose(fid);
printf('[octave] --- SKOOTR_leg_visualizer.m, inputs x=%g y=%g yaw=%g pitch=%g ---\n', ik_in);
cd(tmpd);
leg_visualizer_input
print(fullfile(outdir, 'leg_visualizer.png'), '-dpng');
fid = fopen(fullfile(outdir, 'octave_ik.txt'), 'w');
fprintf(fid, '%.6f %.6f %.6f\n', q0, q1, q2);
fclose(fid);
printf('[octave] leg visualizer: q0=%.4f q1=%.4f q2=%.4f deg, figure saved\n', q0, q1, q2);
qyaw = ik_in(3);
qpitch = ik_in(4);

disp('[octave] --- SKOOTR_calc_q0.m (symbolic) ---');
pkg load symbolic
% Octave (7.3 here, also 8.4/9.4 with symbolic 3.1-3.2) fails on a matrix literal
% that mixes all-double rows with sym rows ([1 0; 0 x] -> "map_value(): wrong
% type argument 'scalar'"). Run a copy in which a row's leading number n is
% written as sym(n); the maths is unchanged.
src = fileread(fullfile(mdir, 'SKOOTR_calc_q0.m'));
src = regexprep(src, '(^|\[|;)([ \t]*)(\d+)', '$1$2sym($3)', 'lineanchors');
fid = fopen(fullfile(tmpd, 'calc_q0_octave.m'), 'w');
fputs(fid, src);
fclose(fid);
cd(tmpd);
calc_q0_octave
qn = double(subs(q0, {yaw, pitch, L0}, {sym(qyaw)*sym(pi)/180, sym(qpitch)*sym(pi)/180, sym(126)})) * 180 / pi;
printf('[octave] calc_q0 at yaw=%g pitch=%g deg: %.4f deg\n', qyaw, qpitch, qn);
fid = fopen(fullfile(outdir, 'octave_q0sym.txt'), 'w');
fprintf(fid, '%.6f\n', qn);
fclose(fid);
