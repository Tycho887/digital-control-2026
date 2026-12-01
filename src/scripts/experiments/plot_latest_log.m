% Plot the newest compatible capture in src/logs. For a specific log use log_plotting(path).
scriptDirectory = fileparts(mfilename('fullpath'));
addpath(fileparts(scriptDirectory));
report = log_plotting();
data = report.data;
time_s = data(:,1);
logPath = report.logPath;
figureHandle = report.figures(1);
pngPath = report.pngPaths{1};
turnRateCalibration = isfield(report,'calibration');
if turnRateCalibration
    calibration = report.calibration;
else
    referenceSpeed_m_s = data(:,3);
    referenceYawRate_rad_s = data(:,32);
    estimatedSpeed_m_s = data(:,33);
    estimatedYawRate_rad_s = data(:,34);
    wheelSetpoint_rad_s = data(:,30:31);
    filteredWheelFeedback_rad_s = data(:,42:43);
end
