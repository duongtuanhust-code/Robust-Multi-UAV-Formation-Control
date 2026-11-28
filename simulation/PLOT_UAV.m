function metrics = PLOT_UAV(result)
% This function only plots existing results; it does not run the model.
clc; close all;
set(groot,'DefaultFigureWindowStyle','docked');

if nargin == 0, result = evalin('base','out'); end
if isstruct(result) && isfield(result,'out'), result = result.out; end

[t,X]   = read_signal(result,'uav_X',36);
[~,LC] = read_signal(result,'uav_logC',132);
[~,LP] = read_signal(result,'uav_logP',45);
[~,ref]= read_signal(result,'uav_ref',8);

% CHECK REFERENCE TAI TUNG WAYPOINT

P = evalin('base','P');

% Gia su ref va t tuong ung cung cac moc thoi gian
refWP = interp1(t,ref(:,1:3), ...
    P.waypointTime,'linear');

err = refWP - P.waypoint.';

Tcheck = table( ...
    (1:numel(P.waypointTime)).', ...
    P.waypointTime(:), ...
    vecnorm(err,2,2), ...
    'VariableNames', ...
    {'Waypoint','Time_s','Error_m'});

disp(Tcheck);

fprintf('Max waypoint error = %.6f m\n', ...
    max(Tcheck.Error_m));

% ========
assert(all(isfinite(X(:))) && all(isfinite(LC(:))) && ...
       all(isfinite(LP(:))) && all(isfinite(ref(:))), ...
       'Ket qua co NaN/Inf; khong coi day la mo phong thanh cong.');
assert(numel(t) >= 2 && all(diff(t)>0), ...
       'Vector thoi gian phai co it nhat hai mau va tang nghiem ngat.');
assert(size(LC,1)==numel(t) && size(LP,1)==numel(t) && ...
       size(ref,1)==numel(t), 'Cac tin hieu log phai cung so mau voi uav_X.');

vehicleNames = {'Leader','Follower 1','Follower 2'};
colors = [0 0.4470 0.7410; ...  % Blue
          0 0.6500 0.2000; ... % Green
          1 0 0];              % Red



%% 1. Static 3-D trajectories
fig = figure('Name','Quy dao 3D','Color','w');
ax = axes('Parent',fig);
light_axes(ax,true);
hold(ax,'on');

% Mau: Leader xanh duong, Follower 1 xanh la, Follower 2 do
colors3D = [
    0 0 1;   % Leader - Blue
    0 1 0;   % Follower 1 - Green
    1 0 0    % Follower 2 - Red
];

h = gobjects(4,1);

for i = 1:3
    k = 12*(i-1);
    h(i) = plot3(ax, ...
        X(:,k+1), X(:,k+2), X(:,k+3), ...
        'Color',colors3D(i,:), ...
        'LineWidth',2);
end
% Quy dao dat cua Leader
h(4) = plot3(ax, ...
    ref(:,1),ref(:,2),ref(:,3), ...
    'k--','LineWidth',2);
xlabel(ax,'x_E (m)');
ylabel(ax,'y_E (m)');
zlabel(ax,'z_E (m)');

grid(ax,'on');
axis(ax,'equal');
view(ax,35,25);

legend(ax,h, ...
    {'Leader','Follower 1','Follower 2','Leader Ref'}, ...
    'Location','northeast', ...
    'Color','w', ...
    'TextColor','k', ...
    'AutoUpdate','off');

rotate3d(fig,'on');

%% COMPARE WAYPOINT VS SIMULINK REFERENCE

figure('Name','Compare Reference','Color','w');

plot3(P.waypoint(1,:), ...
    P.waypoint(2,:), ...
    P.waypoint(3,:), ...
    'b-o','LineWidth',2);

hold on;

plot3(ref(:,1),ref(:,2),ref(:,3), ...
    'r--','LineWidth',2);

grid on;
axis equal;

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

legend('P.waypoint','Simulink ref', ...
    'Location','best');

title('Waypoint vs Simulink Reference');
view(40,25);

%% 2. Position errors
fig = figure('Name','Sai so vi tri - dung he toa do','Color','w');
labels={'e_x (m)','e_y (m)','e_z (m)'};
for axisIndex=1:3
    ax=subplot(3,1,axisIndex,'Parent',fig); light_axes(ax,false); hold(ax,'on');
    h=gobjects(3,1);
    for i=1:3
        h(i)=plot(ax,t,LC(:,44*(i-1)+axisIndex), ...
            'Color',colors(i,:),'LineWidth',1.7);
    end
    ylabel(ax,labels{axisIndex});
    if axisIndex==3
        xlabel(ax,'Thoi gian (s)');
        legend(ax,h,vehicleNames,'Location','best', ...
            'Color','w','TextColor','k','AutoUpdate','off');
    end
end
sgtitle(fig,'Sai số vị trí 3 phương xyz', ...
    'Color','k');

%% 3. Actual and desired attitude - tach rieng roll / pitch / yaw

deg = 180/pi;

% ===== 3.1 ROLL =====
fig = figure('Name','Roll angle','Color','w');
for i=1:3
    ax = subplot(3,1,i,'Parent',fig); 
    light_axes(ax,false); hold(ax,'on');

    phiActual = X(:,12*(i-1)+7)*deg;                 % phi thuc
    phiTarget = asin(max(-1,min(1,LC(:,44*(i-1)+16))))*deg; % sf(1) -> phi dat sau loc

    h1 = plot(ax,t,phiActual,'b','LineWidth',1.5);
    h2 = plot(ax,t,phiTarget,'r--','LineWidth',1.3);

    title(ax,[vehicleNames{i} ' - roll \phi'],'Color','k');
    ylabel(ax,'\phi (deg)');
    xlabel(ax,'Thoi gian (s)');
    legend(ax,[h1 h2],{'\phi thuc','\phi dat sau loc'}, ...
        'Location','best','Color','w','TextColor','k','AutoUpdate','off');
end
sgtitle(fig,'So sanh roll thuc va roll dat sau loc','Color','k');

% ===== 3.2 PITCH =====
fig = figure('Name','Pitch angle','Color','w');
for i=1:3
    ax = subplot(3,1,i,'Parent',fig); 
    light_axes(ax,false); hold(ax,'on');

    thetaActual = X(:,12*(i-1)+8)*deg;                 % theta thuc
    thetaTarget = asin(max(-1,min(1,LC(:,44*(i-1)+17))))*deg; % sf(2) -> theta dat sau loc

    h1 = plot(ax,t,thetaActual,'b','LineWidth',1.5);
    h2 = plot(ax,t,thetaTarget,'r--','LineWidth',1.3);

    title(ax,[vehicleNames{i} ' - pitch \theta'],'Color','k');
    ylabel(ax,'\theta (deg)');
    xlabel(ax,'Thoi gian (s)');
    legend(ax,[h1 h2],{'\theta thuc','\theta dat sau loc'}, ...
        'Location','best','Color','w','TextColor','k','AutoUpdate','off');
end
sgtitle(fig,'So sanh pitch thuc va pitch dat sau loc','Color','k');

% ===== 3.3 YAW =====
% Leader: yaw dat = ref(:,7)
% Followers: yaw dat = yaw cua Leader
fig = figure('Name','Yaw angle','Color','w');
for i=1:3
    ax = subplot(3,1,i,'Parent',fig); 
    light_axes(ax,false); hold(ax,'on');

    psiActual = X(:,12*(i-1)+9)*deg;   % psi thuc

    if i==1
        psiTarget = ref(:,7)*deg;      % Leader yaw reference
    else
        psiTarget = X(:,9)*deg;        % Follower yaw dat = yaw Leader
    end

    h1 = plot(ax,t,psiActual,'b','LineWidth',1.5);
    h2 = plot(ax,t,psiTarget,'r--','LineWidth',1.3);

    title(ax,[vehicleNames{i} ' - yaw \psi'],'Color','k');
    ylabel(ax,'\psi (deg)');
    xlabel(ax,'Thoi gian (s)');
    legend(ax,[h1 h2],{'\psi thuc','\psi dat'}, ...
        'Location','best','Color','w','TextColor','k','AutoUpdate','off');
end
sgtitle(fig,'So sanh yaw thuc va yaw dat','Color','k');



%% 4. HOSM - Moi kenh nhieu la mot Figure rieng
% 6 Figure: X, Y, Z, Roll, Pitch, Yaw
% Tat ca Figure duoc dock vao MATLAB

channelNames = {'X','Y','Z','Roll','Pitch','Yaw'};
channelUnits = {'m/s^2','m/s^2','m/s^2', ...
                'rad/s^2','rad/s^2','rad/s^2'};

for a = 1:6

    fig = figure( ...
        'Name',['HOSM - ' channelNames{a}], ...
        'NumberTitle','on', ...
        'Color','w', ...
        'WindowStyle','docked');

    ax = axes('Parent',fig);
    light_axes(ax,false);
    hold(ax,'on');

    h = gobjects(6,1);

    for i = 1:3

        % Nhieu that - UAV_PLANT
        deltaTrue = LP(:,15*(i-1)+a);

        % Nhieu uoc luong (neu useHOSM = 1)
        deltaHat = LC(:,44*(i-1)+20+a);

        % Net dut: nhieu that
        h(2*i-1) = plot(ax,t,deltaTrue,'--', ...
            'Color',colors(i,:), ...
            'LineWidth',1.3);

        % Net lien: nhieu uoc luong
        h(2*i) = plot(ax,t,deltaHat,'-', ...
            'Color',colors(i,:), ...
            'LineWidth',1.6);
    end

    title(ax,['HOSM - ' channelNames{a}], ...
        'FontSize',14, ...
        'FontWeight','bold', ...
        'Interpreter','none');

    xlabel(ax,'Thời gian (s)', ...
        'FontSize',12, ...
        'Interpreter','none');

    ylabel(ax,channelUnits{a}, ...
        'FontSize',12, ...
        'Interpreter','none');

    legendText = {
        'Leader - nhiễu thực'
        'Leader - ước lượng'
        'Follower 1 - nhiễu thực'
        'Follower 1 - ước lượng'
        'Follower 2 - nhiễu thực'
        'Follower 2 - ước lượng'
    };

    legend(ax,h,legendText, ...
        'Location','northeastoutside', ...
        'Interpreter','none', ...
        'FontSize',10, ...
        'Color','w', ...
        'TextColor','k', ...
        'AutoUpdate','off');

    xlim(ax,[t(1) t(end)]);
    grid(ax,'on');
end

%% 5. Control signals
fig=figure('Name','Tin hieu dieu khien','Color','w');
units={'U1 (N)','U2 (N)','U3 (N)','U4 (N.m)'};
for a=1:4
    ax=subplot(4,1,a,'Parent',fig); light_axes(ax,false); hold(ax,'on');
    h=gobjects(3,1);
   for i=1:3
    h(i)=plot(ax,t,LC(:,44*(i-1)+34+a), ...
        'Color',colors(i,:), ...
        'LineWidth',1.8);
   end
    ylabel(ax,units{a});
    if a==4
        xlabel(ax,'Thoi gian (s)');
        legend(ax,h,vehicleNames,'Location','best', ...
            'Color','w','TextColor','k','AutoUpdate','off');
    end
end

%% 6. Metrics (unchanged equations)
late=t>=max(t(1),t(end)-5);
metrics.rmsPosition=zeros(3,1); metrics.rmsLast5s=zeros(3,1);
metrics.maxTiltDeg=zeros(3,1); metrics.minAltitude=zeros(3,1);
metrics.limitFraction=zeros(3,6);
for i=1:3
    e=LC(:,44*(i-1)+(1:3));
    metrics.rmsPosition(i)=sqrt(trapz(t,sum(e.^2,2))/(t(end)-t(1)));
    metrics.rmsLast5s(i)=sqrt(trapz(t(late),sum(e(late,:).^2,2))/ ...
        (t(end)-t(find(late,1))));
    metrics.maxTiltDeg(i)=max(max(abs(X(:,12*(i-1)+(7:8)))))*180/pi;
    metrics.minAltitude(i)=min(X(:,12*(i-1)+3));
    metrics.limitFraction(i,:)=mean(LC(:,44*(i-1)+(39:44)),1);
end
disp(table(vehicleNames',metrics.rmsPosition,metrics.rmsLast5s, ...
    metrics.maxTiltDeg,metrics.minAltitude, ...
    'VariableNames',{'UAV','RMS_3D_m','RMS_cuoi_5s_m','Max_goc_do','Min_z_m'}));
if any(metrics.limitFraction(:,6)>0)
    warning('Da cham nguong bao ve cos. Ket qua khong nam trong mien thiet ke.');
end
if any(metrics.maxTiltDeg>30)
    warning('Goc thuc vuot 30 do. Can xem lai gia thiet goc nho cua PT (4).');
end
if any(metrics.minAltitude<0)
    disp('Luu y: PT (4) khong co mat dat. z am co the xuat hien do dieu kien dau/doi hinh.');
end



%% 7. VIDEO ANIMATION DOI HINH 3 UAV
% Xuat video tu ket qua Simulink, khong chay lai mo hinh

fps = 30;

videoTimes = (t(1):1/fps:t(end)).';

% Noi suy theo thoi gian video
Xvideo = interp1(t, X, videoTimes, 'linear');

% Ten video theo trang thai HOSM
if isfield(P,'useHOSM') && any(P.useHOSM(:))
    videoFile = 'UAV_Formation_Animation_HOSM.mp4';
else
    videoFile = 'UAV_Formation_Animation_noHOSM.mp4';
end

%% 7.1 TAO FIGURE RIENG CHO VIDEO

figVideo = figure( ...
    'Name','Animation 3 UAV', ...
    'NumberTitle','off', ...
    'Color','w', ...
    'WindowStyle','normal', ...
    'Units','pixels', ...
    'Position',[100 100 1280 720], ...
    'Resize','off', ...
    'MenuBar','none', ...
    'ToolBar','none', ...
    'Visible','on');

axVideo = axes( ...
    'Parent',figVideo, ...
    'Units','normalized', ...
    'Position',[0.08 0.13 0.70 0.76]);

light_axes(axVideo,true);

hold(axVideo,'on');
grid(axVideo,'on');

xlabel(axVideo,'x_E (m)','Color','k');
ylabel(axVideo,'y_E (m)','Color','k');
zlabel(axVideo,'z_E (m)','Color','k');

view(axVideo,35,25);
axis(axVideo,'equal');

%% 7.2 CO DINH GIOI HAN KHONG GIAN

allX = [X(:,1); X(:,13); X(:,25); ref(:,1)];
allY = [X(:,2); X(:,14); X(:,26); ref(:,2)];
allZ = [X(:,3); X(:,15); X(:,27); ref(:,3)];

armLength = 0.23;

set_limits(axVideo, ...
    allX,allY,allZ,max(0.5,2*armLength));

axis(axVideo,'manual');

%% 7.3 QUY DAO THAM CHIEU LEADER

hRef = plot3(axVideo, ...
    ref(:,1), ...
    ref(:,2), ...
    ref(:,3), ...
    'k--', ...
    'LineWidth',1.7);

%% 7.4 KHOI TAO 3 UAV

trail = gobjects(3,1);
body1 = gobjects(3,1);
body2 = gobjects(3,1);
dotH  = gobjects(3,1);

colorsVideo = [
    0 0 1;
    0 1 0;
    1 0 0
];

for i = 1:3

    k = 12*(i-1);
    c = colorsVideo(i,:);

    % Duong bay UAV
    trail(i) = plot3(axVideo, ...
        nan,nan,nan, ...
        'Color',c, ...
        'LineWidth',2.2);

    % Than UAV - truc thu nhat
    body1(i) = plot3(axVideo, ...
        nan,nan,nan, ...
        'Color',c, ...
        'LineWidth',4, ...
        'HandleVisibility','off');

    % Than UAV - truc thu hai
    body2(i) = plot3(axVideo, ...
        nan,nan,nan, ...
        'Color',c, ...
        'LineWidth',4, ...
        'HandleVisibility','off');

    % Tam UAV
    dotH(i) = plot3(axVideo, ...
        nan,nan,nan, ...
        'o', ...
        'Color',c, ...
        'MarkerFaceColor',c, ...
        'MarkerSize',7, ...
        'HandleVisibility','off');

end

%% 7.5 LEGEND NEN TRANG CHU DEN

lgd = legend(axVideo, ...
    [hRef; trail], ...
    {'Leader reference', ...
     'Leader', ...
     'Follower 1', ...
     'Follower 2'}, ...
    'Location','northeastoutside', ...
    'AutoUpdate','off');

set(lgd, ...
    'Color',[1 1 1], ...
    'TextColor',[0 0 0], ...
    'EdgeColor',[0 0 0], ...
    'FontSize',11, ...
    'Box','on');

title(axVideo, ...
    'Mo phong doi hinh 3 UAV', ...
    'FontSize',14, ...
    'FontWeight','bold', ...
    'Color','k');

drawnow;

%% 7.6 KHOI TAO VIDEO WRITER

v = VideoWriter(videoFile,'MPEG-4');

v.FrameRate = fps;
v.Quality = 95;

% Do phan giai xuat video
frameWidth  = 1280;
frameHeight = 720;

% Khung hinh dau ra phai giu nguyen kich thuoc
openedVideo = false;
framesWritten = 0;

try

    open(v);
    openedVideo = true;

    %% 7.7 VONG LAP ANIMATION

    for n = 1:numel(videoTimes)

        if ~isgraphics(figVideo)
            error('Figure video da bi dong.');
        end

        for i = 1:3

            k = 12*(i-1);

            % Lay vi tri
            px = Xvideo(:,k+1);
            py = Xvideo(:,k+2);
            pz = Xvideo(:,k+3);

            % Cap nhat quy dao
            set(trail(i), ...
                'XData',px(1:n), ...
                'YData',py(1:n), ...
                'ZData',pz(1:n));

            % Vi tri hien tai
            xc = px(n);
            yc = py(n);
            zc = pz(n);

            % Goc yaw
            psi = Xvideo(n,k+9);

            dx = armLength*cos(psi);
            dy = armLength*sin(psi);

            % Truc UAV thu nhat
            set(body1(i), ...
                'XData',[xc-dx xc+dx], ...
                'YData',[yc-dy yc+dy], ...
                'ZData',[zc zc]);

            % Truc UAV thu hai
            set(body2(i), ...
                'XData',[xc+dy xc-dy], ...
                'YData',[yc-dx yc+dx], ...
                'ZData',[zc zc]);

            % Cap nhat tam UAV
            set(dotH(i), ...
                'XData',xc, ...
                'YData',yc, ...
                'ZData',zc);

        end

        %% CAP NHAT TIEU DE

        title(axVideo, ...
            sprintf( ...
            'Mo phong doi hinh 3 UAV - t = %.2f s', ...
            videoTimes(n)), ...
            'FontSize',14, ...
            'FontWeight','bold', ...
            'Color','k');

        drawnow;

        %% 7.8 CHUAN HOA KICH THUOC FRAME

        frame = getframe(figVideo);

        img = frame.cdata;

        % Bat buoc moi frame cung kich thuoc
        if size(img,1) ~= frameHeight || ...
           size(img,2) ~= frameWidth

            % Noi suy nearest-neighbor, khong can
            % Image Processing Toolbox
            rowIdx = round(linspace( ...
                1,size(img,1),frameHeight));

            colIdx = round(linspace( ...
                1,size(img,2),frameWidth));

            img = img(rowIdx,colIdx,:);

        end

        % Ghi frame RGB vao video
        writeVideo(v,img);

        framesWritten = framesWritten + 1;

    end

    %% 7.9 DONG VIDEO

    close(v);
    openedVideo = false;

catch ME

    if openedVideo
        close(v);
    end

    rethrow(ME);

end

%% 7.10 THONG BAO KET QUA

if framesWritten > 0

    fprintf('\n===== XUAT VIDEO THANH CONG =====\n');

    fprintf('File: %s\n', ...
        fullfile(pwd,videoFile));

    fprintf('So frame: %d\n',framesWritten);

    fprintf('FPS: %d\n',fps);

    fprintf('Do phan giai: %d x %d\n', ...
        frameWidth,frameHeight);

    fprintf('Thoi gian mo phong: %.2f s\n', ...
        t(end)-t(1));

    fprintf('Thoi luong video: %.2f s\n', ...
        framesWritten/fps);

else

    warning('Khong co frame nao duoc ghi.');

end


end

function light_axes(ax,is3d)
% Explicit axis styling is independent of MATLAB dark theme.
set(ax,'Color',[1 1 1], ...
    'XColor',[0 0 0],'YColor',[0 0 0], ...
    'GridColor',[0.65 0.65 0.65],'GridAlpha',0.30, ...
    'Box','on');
if is3d
    set(ax,'ZColor',[0 0 0]);
end
grid(ax,'on');
end

function set_limits(ax,x,y,z,pad)
% Prevent identical minimum and maximum from breaking xlim/ylim/zlim.
v={x,y,z}; lim=cell(1,3);
for j=1:3
    low=min(v{j}); high=max(v{j});
    extra=max(pad,0.03*max(high-low,0));
    lim{j}=[low-extra high+extra];
end
xlim(ax,lim{1}); ylim(ax,lim{2}); zlim(ax,lim{3});
end

function [t,data]=read_signal(result,name,width)
if isa(result,'Simulink.SimulationOutput')
    signal=result.get(name);
else
    signal=result.(name);
end
assert(isa(signal,'timeseries'),'Tin hieu %s phai la timeseries.',name);
t=signal.Time(:); data=squeeze(signal.Data);
if size(data,1)~=numel(t) && size(data,2)==numel(t)
    data=data.';
end
assert(isequal(size(data),[numel(t) width]), ...
    'Sai kich thuoc tin hieu %s.',name);
end
