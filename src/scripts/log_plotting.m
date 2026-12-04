function report = log_plotting(logPath, outputDirectory)
% Plot the last compatible capture in a monitor log, or find the newest one.
sourceDir = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(logPath)
    files = dir(fullfile(sourceDir,'logs','*.log'));
    [~,order] = sort([files.datenum],'descend');
    candidates = fullfile({files(order).folder},{files(order).name});
else
    candidates = {char(logPath)};
end
for i = 1:numel(candidates)
    logPath = candidates{i};
    [data,header,isCalibration] = readBlock(logPath);
    if isCalibration || ~isempty(data), break; end
end
if isempty(candidates) || (~isCalibration && isempty(data))
    error('log_plotting:NoCapture','No compatible format-4 or turn-rate capture found.');
end
if nargin < 2 || isempty(outputDirectory), outputDirectory = fileparts(logPath); end
if ~isempty(outputDirectory) && ~isfolder(outputDirectory), mkdir(outputDirectory); end
[~,name] = fileparts(logPath);
report.logPath = logPath;
if isCalibration
    [fig,png,capture] = plot_turn_rate_calibration(logPath,outputDirectory);
    report.data = capture.data;
    report.calibration = capture;
    report.figures = fig;
    report.pngPaths = {png};
    return
end
report.data = data;
t = data(:,1);
controller = token(header,'% Route outer controller (\S+)','');
lqr = startsWith(controller,'lqr');
if lqr
    command = 'LQR command';
    mode = [controller ' (heading and yaw PIDs bypassed)'];
else
    command = 'Outer-loop command';
    mode = 'PID cascade';
end
preview = str2double(token(header,'% Steering preview \(ms\) (\d+)','0'));
route = token(header,'% Trajectory Lecture 10 ([^:\r\n]+):','');
report.route = route;
report.controller = controller;
report.figures = gobjects(1,3);
[f,layout] = canvas(name,'Chassis tracking',3,1);
report.figures(1) = f;
axesList = gobjects(1,3);
axesList(1) = series(layout,t,data(:,[3 40 33]),{'Programmed',command,'Fused estimate'},'Forward speed','m/s');
yawLabel = 'Programmed';
if preview > 0, yawLabel = 'Previewed reference'; end
yaw = data(:,[32 41 34]);
labels = {yawLabel,command,'Fused estimate'};
if size(data,2)>=51
    yaw(:,end+1) = data(:,51); labels{end+1} = 'Mapped gyro';
end
axesList(2) = series(layout,t,yaw,labels,'Yaw rate','rad/s');
if size(data,2)>=47
    axesList(3) = series(layout,t,rad2deg(data(:,47)),{'Reference minus feedback'},['Wrapped heading error  |  ' mode],'deg');
else
    axesList(3) = nexttile(layout); title('Heading error unavailable in capture');
end
if ~isempty(route)
    boundaries = find(diff(data(:,2))~=0)+1;
    ids = [20 25 21 22 26 23 24 2];
    names = {'Entry','Entry turn','Entry pivot','Circle','Exit turn','Exit pivot','Return','Hold'};
    for k = boundaries(:)'
        j = find(ids==data(k,2),1);
        if isempty(j), continue; end
        for ax = axesList
            line = xline(ax,t(k),':','HandleVisibility','off','Color',[.55 .55 .55]);
            if ax==axesList(1), line.Label = names{j}; end
        end
    end
end
linkaxes(axesList,'x'); xlabel(axesList(end),'Time (s)');

outer = ~lqr && size(data,2)>=49;
[f,layout] = canvas(name,['Controller performance  |  ' mode],3+outer,2);
report.figures(2) = f;
wheelAxes = gobjects(0);
for side = 1:2
    titles = {'Left wheel','Right wheel'};
    wheelAxes(end+1) = series(layout,t,data(:,[29+side 41+side]),{'Setpoint','Filtered feedback'},titles{side},'motor rad/s');
end
for side = 1:2
    wheelAxes(end+1) = series(layout,t,data(:,29+side)-data(:,41+side),{'Setpoint minus feedback'},[titles{side} ' speed error'],'motor rad/s');
end
for side = 1:2
    wheelAxes(end+1) = series(layout,t,data(:,24+side),{'PI output'},[titles{side} ' voltage request'],'V');
end
if outer
    ax = nexttile(layout); yyaxis(ax,'left'); plot(ax,t,rad2deg(data(:,47))); ylabel(ax,'Error (deg)');
    yyaxis(ax,'right'); plot(ax,t,data(:,49)); ylabel(ax,'Correction (rad/s)'); grid(ax,'on');
    title(ax,'Heading PID'); wheelAxes(end+1) = ax;
    cols = 39; labels = {'Yaw error'};
    if size(data,2)>=65 && contains(header,'% 65 yaw-rate PID output')
        cols = [39 65]; labels{end+1} = 'PID output';
    end
    wheelAxes(end+1) = series(layout,t,data(:,cols),labels,'Yaw-rate PID','rad/s');
end
linkaxes(wheelAxes,'x');
for ax=wheelAxes(end-1:end), xlabel(ax,'Time (s)'); end

[f,layout] = canvas(name,'Course in the starting frame',1,1);
report.figures(3) = f; ax = nexttile(layout); hold(ax,'on');
angle = data(1,35)-data(1,13);
report.xy = (data(:,11:12)-data(1,11:12))*[cos(angle) -sin(angle);sin(angle) cos(angle)];
entry = numbers(header,'% Entry, radius, gap, arc length (m)');
exitLeg = numbers(header,'% Exit length (m), exit heading (rad), arc cruise (m/s)');
if ~isempty(route) && numel(entry)==4 && numel(exitLeg)==3
    R=entry(2); gap=entry(3); center=[entry(1)+sqrt(R^2-(gap/2)^2),gap/2];
    startAngle=atan2(-gap/2,entry(1)-center(1));
    theta=linspace(startAngle,startAngle+entry(4)/R,512)';
    finish=[entry(1),gap]+exitLeg(1)*[cos(exitLeg(2)),sin(exitLeg(2))];
    marking=[0 0; center+R*[cos(theta),sin(theta)]; finish];
    plot(ax,marking(:,1),marking(:,2),'k:','LineWidth',2,'DisplayName','Tape centreline');
    plot(ax,finish(1),finish(2),'ks','DisplayName','Marked finish');
    plot(ax,center(1)+R,center(2),'k+','DisplayName','Farthest +x');
end
report.plannedXY = plannedTrack(fullfile(sourceDir,'firmware'),route);
if ~isempty(report.plannedXY)
    plot(ax,report.plannedXY(:,1),report.plannedXY(:,2),'--','LineWidth',1.8,'DisplayName','Nominal route table');
elseif startsWith(route,'smooth-')
    subtitle(ax,['Route table unavailable for ' route]);
end
plot(ax,report.xy(:,1),report.xy(:,2),'LineWidth',1.2,'DisplayName','Fused odometry');
plot(ax,0,0,'o','DisplayName','Start');
plot(ax,report.xy(end,1),report.xy(end,2),'x','DisplayName','Estimated endpoint');
axis(ax,'equal'); grid(ax,'on'); legend(ax,'Location','best'); xlabel(ax,'Forward x (m)'); ylabel(ax,'Left y (m)');
title(ax,strtrim(['Estimated track  ' route]),'Interpreter','none');
suffix = {'_tracking.png','_controllers.png','_course.png'};
fprintf('Selected %s (%d samples).\n',logPath,size(data,1));
for i=1:3
    report.pngPaths{i}=fullfile(outputDirectory,[name suffix{i}]);
    exportgraphics(report.figures(i),report.pngPaths{i},'Resolution',160);
    fprintf('Saved %s\n',report.pngPaths{i});
end
end

function [fig,layout]=canvas(name,heading,rows,cols)
fig=figure('Name',[heading ' - ' name],'NumberTitle','off','Position',[80 60 1180 820],'Color','w');
if isprop(fig,'Theme'), fig.Theme='light'; end
layout=tiledlayout(fig,rows,cols,'TileSpacing','compact','Padding','compact');
sgtitle(layout,[heading '  |  ' name],'Interpreter','none');
end

function ax=series(layout,t,values,labels,heading,units)
ax=nexttile(layout); lines=plot(ax,t,values,'LineWidth',1.1);
if numel(lines)>1, lines(1).LineStyle='--'; end
title(ax,heading,'Interpreter','none'); ylabel(ax,units); grid(ax,'on');
if numel(lines)>1, legend(ax,labels,'Location','best'); end
end

function value=token(text,pattern,fallback)
match=regexp(text,pattern,'tokens','once');
if isempty(match), value=fallback; else, value=strtrim(match{1}); end
end

function v=numbers(header,prefix)
v=sscanf(token(header,[regexptranslate('escape',prefix) '[ \t]+([^\r\n]+)'],''),'%f')';
end

function xy=plannedTrack(folder,route)
xy=[];
if ~startsWith(route,'smooth-'), return; end
files=dir(fullfile(folder,'*route_table.h'));
for f=files'
    text=fileread(fullfile(folder,f.name));
    pattern=['smoothVersion\[\]\s*=\s*"' regexptranslate('escape',route) '";\s*constexpr PathKnot smoothKnots\[\]\s*=\s*\{([^;]+)\};'];
    rows=token(text,pattern,'');
    if isempty(rows), continue; end
    knots=reshape(sscanf(regexprep(rows,'[{},f]',' '),'%f'),4,[])';
    % Firmware linearly interpolates unwrapped heading versus distance.
    s=unique([knots(:,1); (0:.002:knots(end,1))']);
    h=interp1(knots(:,1),knots(:,2),s,'linear');
    xy=cumtrapz(s,[cos(h),sin(h)]);
    return
end
end

function [data,header,calibration]=readBlock(path)
text=fileread(path);
beg=regexp(text,'(?m)^% (?:Basebot log[^\r\n]*|CAL [^\r\n]*)');
bounds=[beg,numel(text)+1];
data=[]; header=''; calibration=false;
for i=numel(beg):-1:1
    block=text(bounds(i):bounds(i+1)-1);
    if startsWith(block,'% CAL turn-rate-calibration')
        if ~isempty(regexp(block,'(?m)^\s*\d[^\r\n]+','once'))
            calibration=true; return
        end
    end
    if ~contains(lower(block),'% log format 4'), continue; end
    lines=regexp(block,'\r?\n','split');
    numeric=~cellfun('isempty',regexp(lines,'^\s*[-+]?\d','once'));
    rows=cellfun(@(x) sscanf(x,'%f')',lines(numeric),'UniformOutput',false);
    widths=cellfun(@numel,rows);
    required=[1 3 30 31 32 33 34 42 43];
    rows=rows(widths>=max(required));
    if isempty(rows), continue; end
    widths=cellfun(@numel,rows); data=vertcat(rows{widths==mode(widths)});
    data=data(all(isfinite(data(:,required)),2),:);
    if isempty(data), continue; end
    header=strjoin(lines(startsWith(lines,'%')),newline);
    return
end
end
