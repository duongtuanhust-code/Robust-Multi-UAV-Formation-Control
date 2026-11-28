clc; clear all; close all;

%% THAM_SO_UAV - FILE DUY NHAT CAN CHAY TRUOC MOI LAN MO PHONG
% Dung cho MATLAB/Simulink R2025a. 
P = struct;                      % chi tao lai nhom tham so cua mo hinh nay

%% 1. Cac nut dieu khien thuong dung
% P.stopTime = 35;                  % [CHON] s; hinh trong bao den 25 s
P.stopTime = 25;                  % [CHON] s; hinh trong bao den 25 s
P.step = 0.001;                   % [CHON] buoc ode4 (RK4), s
P.useHOSM = [1 1 1];             % Leader, Follower1, Follower2; 0=tat, 1=bat
P.windOn = 1;                    % 0=khong gio, 1=co gio
P.mismatchOn = 1;                % 0=dung danh dinh, 1=+5% m va I so voi nominal
P.formationFrame = 1;            % 1=he than Leader, dung PT (5); 0=he dat [CHON]
P.smoothPath = 1;                % 1=noi moc bang bac 5 [CHON]; 0=doan thang [BAO]

%% 2. Tham so vat ly
P.g = 9.81;                      % [CHON] m/s^2
P.m0 = 1.3;                      % [BAO] Bang 1, kg
P.J0 = [0.081; 0.081; 0.142];     % [BAO] Bang 1, kg.m^2 danh định nominal
P.massScale = 1 + 0.05*P.mismatchOn; % [BAO] Bang 1
P.inertiaScale = 1 + 0.05*P.mismatchOn;
P.arm = 0.23;                    % [CHON] l, m; bai bao khong cho so
P.Ir0 = 0;                       % [CHON] chua mo hinh rotor rieng
P.OmegaR = 0;                    % [CHON] toc do rotor tong co dau can bang
% Trong PT (4): tau_roll=l*U2, tau_pitch=l*U3, tau_yaw=U4.
% U1, U2, U3 co don vi N; U4 co don vi N.m.
% C_tau=0.0048 va C_D=0.0002351 o Bang 1 duoc ghi nhan nhung CHUA dung.
% Bai bao chua lam ro mapping cua chung vao U va vao Cd khí động ở mục 5.

%% 3. Gio va khi dong hoc (muc 5)
P.windSpeed = [10 5 5];           % [BAO] m/s
P.windDirection = 7*pi/4;         % [BAO] rad
P.windDirectionChange = 0.2;      % [BAO] beta=beta0+0.2*beta0, KHONG phai beta dao dong
P.windVariation = 0.1;            % [BAO] bien do tuong doi
P.windOmega = 0.1;                % [BAO] rad/s; [SUA] sin(omega*t)
P.rho = 1.225;                   % [CHON] kg/m^3
P.aeroCd = 1.0;                  % [CHON] he so can than; chua dong nhat voi C_D Bang 1
P.area = [0.02; 0.02];            % [CHON] Ax, Ay, m^2
P.aeroCenter = [0; 0; 0.03];      % [CHON] vector tu CG den tam khi dong, he than, m
P.windNoiseAmplitude = 0.025;     % [BAO] he so 0.025; [CHON] N~U[-1,1]
P.windNoiseTs = 0.10;             % [CHON] noi tuyen tinh giua cac mau ngau nhien
P.randomSeed = 7;                % [CHON] giu cung gio giua cac lan so sanh
% Bo dieu khien chi biet luc/momen danh dinh duoi day; khong nhan nhieu that.
P.forceNominal = zeros(3,1);      % [CHON] F^0 trong he earth, N
P.torqueNominal = zeros(3,1);     % [CHON] T^0 trong he body, N.m

%% 4. Quy dao va doi hinh
P.waypointTime = [0 4 8 14 17];   % [BAO] muc 5: quỹ đạo leader
P.waypoint = [0 1 1 0 0; ...     % [BAO] moi cot la [x;y;z] cua Leader
              0 0 1 1 0; ...
              0 1 1 1 1];
P.leaderYaw = 0;                 % [CHON] rad; bai bao khong cho quy dao yaw
P.offset = [1.0 2.0; ...          % [BAO] Bang 2, Ld=R_L'*(pL-pF), KHONG phai pF-pL
            0.5 0.1; ...
            0.2 0.2];
P.initialPosition = [0 0.5 1; ... % [BAO] Bang 3; cot: Leader, F1, F2
                     0 0.5 1; ...
                     0 0   0];
P.initialVelocity = zeros(3,3);  % [BAO] Bang 3: vận tốc ban đầu cả 3 UAV
P.initialAngle = zeros(3,3);     % [BAO] [phi;theta;psi], rad
P.initialAngleRate = zeros(3,3); % [BAO] [phi_dot;theta_dot;psi_dot], PT (4)

% %==== Kịch bản 2
% 
% % Thoi gian tai tung waypoint
% P.waypointTime = [0 3 7 10 14 17 21 24 28 32 35];
% 
% % Moi cot la [X; Y; Z] cua Leader
% P.waypoint = [ ...
%     0  1  2  3  3  2  1  0 -1 -1  0;  % X (m)
%     0  0  1  1  2  3  3  2  2  1  0;  % Y (m)
%     0  1  1  2  2  3  3  2  2  1  1]; % Z (m)
% 
% P.leaderYaw = 0;
% 
% % Giu doi hinh tam giac deu, canh 2 m
% d = 2;
% 
% P.offset = [sqrt(3)/2*d, sqrt(3)/2*d;
%     d/2,       -d/2;
%     0,          0];
% 
% % Vi tri ban dau
% pL0 = P.waypoint(:,1);
% 
% P.initialPosition = [pL0, ...
%     pL0-P.offset(:,1), ...
%     pL0-P.offset(:,2)];
% 
% P.initialVelocity = zeros(3,3);
% P.initialAngle = zeros(3,3);
% P.initialAngleRate = zeros(3,3);


%% 5. He so PI (BAI BAO KHONG CONG BO GIA TRI: tat ca la [CHON])
% % Moi vector theo thu tu x,y,z hoac roll,pitch,yaw.
P.Kp = [0.6; 0.6; 0.8]; % Hệ số cho vị trí
P.Kip = [0.08; 0.08; 0.12];
P.Kv = [2.0; 2.0; 2.5]; % Hệ số vận tốc
P.Kiv = [0.13; 0.13; 0.18];
P.Ka = [7; 7; 5];
P.Kia = [0.15; 0.15; 0.1];
P.Kw = [14; 14; 10];
P.Kiw = [0.3; 0.3; 0.17];

%% 6. Dao ham co loc va gioi han (tat ca [CHON], khong co trong bai bao)
P.tauV = 0.15;                   % s; loc van toc ao: vf_dot=(vstar-vf)/tauV
P.tauS = 0.10;                   % s; loc sin(phi_d), sin(theta_d)
P.tauW = 0.05;                   % s; loc van toc goc ao
P.maxSpeed = 3;                  % m/s; gioi han norm cua vstar
P.maxTilt = 30*pi/180;            % rad; gioi han GOC DAT, khong ep goc that
P.maxRate = [2; 2; 1.5];          % rad/s; gioi han van toc goc dat
P.minThrust = 0.5;               % N
P.maxThrust = 2.5*P.m0*P.g;      % N
P.maxTorque = [2; 2; 1];         % N.m; gioi han momen vat ly
P.minCos = 0.25;                 % bao ve phep chia; can xem canh bao khi cham nguong
P.integralLimit = [4;4;2; 3;3;2; 0.5;0.5;0.5; 1;1;1];
% 12 so: [Ip(3); Iv(3); Ia(3); Iw(3)], don vi = don vi sai so * s.

%% 7. HOSM (tat ca he so [CHON]; KHONG tuyen bo da chung minh PT (51))
P.lambda1 = [8;8;8;8;8;8];
P.lambda2 = [12;12;12;12;12;12];
P.observerEpsilon = [0.01;0.01;0.01;0.02;0.02;0.02];
% epsilon>0: thay sign(e) bang sat(e/epsilon) de mo phong it rung.
% epsilon=0: sign ly tuong nhu bai bao; can giam buoc va kiem tra hoi tu so.
% 3 kenh dau: sai so van toc; 3 kenh sau: sai so van toc goc [SUA PT 49-50].

%% 8. Tao dieu kien dau va nhieu - thuong khong can sua phan nay
assert(P.step > 0 && P.step <= min([P.tauV P.tauS P.tauW])/10, ...
    'Buoc qua lon so voi hang so thoi gian cua bo loc.');
assert(all(diff(P.waypointTime)>0) && all(P.lambda1>0) && all(P.lambda2>0));
assert(all(P.observerEpsilon>=0) && P.maxTilt<pi/2 && P.minThrust>0);
assert(all(P.useHOSM==0 | P.useHOSM==1) && numel(P.useHOSM)==3);
assert(isequal(size(P.offset),[3 2]), 'P.offset phai co kich thuoc 3x2.');
assert(P.massScale>0 && P.inertiaScale>0 && P.windNoiseTs>0);
assert(P.stopTime>0 && P.step>0 && P.arm>0 && all(P.J0>0) && P.m0>0);

oldRandomState = rng; % tạo trước dữ liệu nhiễu gió
rng(P.randomSeed,'twister');
numberOfWindSamples = ceil(P.stopTime/P.windNoiseTs)+2;
P.windNoise = 2*rand(numberOfWindSamples,6)-1;
rng(oldRandomState);             % khong doi trang thai random cua cong viec khac

% Moi UAV co 12 trang thai vat ly, nen X0 co 36 phan tu.
X0 = zeros(36,1);
% Moi UAV co 32 trang thai dieu khien, nen C0 co 96 phan tu.
C0 = zeros(96,1);

phiL = P.initialAngle(1,1); thetaL = P.initialAngle(2,1); psiL = P.initialAngle(3,1);
Rx = [1 0 0; 0 cos(phiL) -sin(phiL); 0 sin(phiL) cos(phiL)];
Ry = [cos(thetaL) 0 sin(thetaL); 0 1 0; -sin(thetaL) 0 cos(thetaL)];
Rz = [cos(psiL) -sin(psiL) 0; sin(psiL) cos(psiL) 0; 0 0 1];
RL = Rz*Ry*Rx;
qL = P.initialAngleRate(:,1);
omegaL = [qL(1)-sin(thetaL)*qL(3); ...
    cos(phiL)*qL(2)+sin(phiL)*cos(thetaL)*qL(3); ...
    -sin(phiL)*qL(2)+cos(phiL)*cos(thetaL)*qL(3)];
SkewL = [0 -omegaL(3) omegaL(2); omegaL(3) 0 -omegaL(1); -omegaL(2) omegaL(1) 0];
RLdot = RL*SkewL;
if P.formationFrame==0, RL=eye(3); RLdot=zeros(3); end
vReference0 = zeros(3,1);
if P.smoothPath==0
    vReference0=(P.waypoint(:,2)-P.waypoint(:,1))/(P.waypointTime(2)-P.waypointTime(1));
end
for vehicle = 1:3
    ix = (vehicle-1)*12;
    ic = (vehicle-1)*32;
    X0(ix+(1:12)) = [P.initialPosition(:,vehicle); P.initialVelocity(:,vehicle); ...
        P.initialAngle(:,vehicle); P.initialAngleRate(:,vehicle)];
    if vehicle==1
        ep = P.initialPosition(:,1)-P.waypoint(:,1); % công thức 12-14
        vstar = vReference0-P.Kp.*ep; % vận tốc ảo ban đầu leader
    else  % dành cho follower
        separation = P.initialPosition(:,1)-P.initialPosition(:,vehicle);
        ep = RL'*separation-P.offset(:,vehicle-1); 
        vstar = P.initialVelocity(:,1)+RL*(RLdot'*separation+P.Kp.*ep);
    end
    vstar = vstar*min(1,P.maxSpeed/max(norm(vstar),1e-12));
    C0(ic+(13:15)) = vstar;                        % vf(0)=vstar(0)
    C0(ic+(16:17)) = sin(P.initialAngle(1:2,vehicle));
    C0(ic+(18:20)) = P.initialAngleRate(:,vehicle);
    C0(ic+(21:26)) = [P.initialVelocity(:,vehicle)-vstar; zeros(3,1)];
end

clear oldRandomState numberOfWindSamples phiL thetaL psiL Rx Ry Rz RL RLdot qL omegaL SkewL
clear vehicle ix ic ep vstar separation vReference0
disp('Da nap THAM_SO_UAV: P, X0, C0. Mo model va bam Run; khong can build lai.');
