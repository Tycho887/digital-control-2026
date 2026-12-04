function gains = kf_tune(options)
%KF_TUNE Compute the steady-state wheel and gyro gains with the multirate DARE.
%   g = kf_tune() uses the measured defaults and writes dare_gains.csv,
%   dare_gains.h and dare_results.mat under src/models/kalman_filter_tuning.
%   g = kf_tune(struct('sigma_gyro_dps',0.17,'output_dir',tempdir))
%   overrides the gyro noise (deg/s) and artifact directory.
if nargin == 0, options = struct(); end
projectDir = fileparts(fileparts(mfilename('fullpath')));
previousPath = path;
restorePath = onCleanup(@() path(previousPath));
addpath(fullfile(projectDir,'models','kalman_filter_tuning'));
gains = solve_dare(options);
end
