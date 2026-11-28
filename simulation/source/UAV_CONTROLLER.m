function [U,Cdot,logC] = UAV_CONTROLLER(X,C,ref,P)
%#codegen
% Moi cot cua U la [U1;U2;U3;U4] cho Leader, F1, F2.
% Khong persistent, khong tu tich phan bang dt trong MATLAB Function.
% Cdot duoc dua vao khoi Integrator ben ngoai.
% Ip=C(1:3), Iv=C(4:6), Ia=C(7:9), Iw=C(10:12),
% vf=C(13:15), sf=C(16:17), wf=C(18:20), z=C(21:26), dhat=C(27:32).
% Thu tu nay lap lai cho tung UAV, moi UAV 32 so.
U = zeros(12,1);
Cdot = zeros(96,1);
logC = zeros(132,1); % moi UAV 44 so; xem BANG_TIN_HIEU_VI.md
pL = X(1:3); vL = X(4:6); etaL = X(7:9); qL = X(10:12);
[RL,RLdot] = rotation_and_derivative(etaL,qL);
if P.formationFrame==0
    RL=eye(3); RLdot=zeros(3); % [CHON] mode he dat, khac PT (5)
end

for vehicle=1:3
    ix=(vehicle-1)*12; ic=(vehicle-1)*32; iu=(vehicle-1)*4;
    il=(vehicle-1)*44;
    p=X(ix+(1:3)); v=X(ix+(4:6));
    eta=X(ix+(7:9)); q=X(ix+(10:12));
    integral = C(ic+(1:12));
    % Gioi han ca gia tri su dung va dao ham tich phan [CHON].
    integralUsed=max(-P.integralLimit,min(P.integralLimit,integral));
    Ip=integralUsed(1:3); Iv=integralUsed(4:6);
    Ia=integralUsed(7:9); Iw=integralUsed(10:12);
    vf=C(ic+(13:15)); sf=C(ic+(16:17)); wf=C(ic+(18:20));
    observerState=C(ic+(21:26)); disturbanceEstimate=C(ic+(27:32));
    compensation=P.useHOSM(vehicle)*disturbanceEstimate;

    %% A. Sai so vi tri va van toc ao: PT (5), (12)-(17), SUA (9)-(26)
    if vehicle==1
        desiredPosition=ref(1:3);
        ep=p-desiredPosition;       % Leader: sai so vi tri tuyet doi
        vstar=ref(4:6)-P.Kp.*ep-P.Kip.*Ip;
        yawDesired=ref(7); yawRateDesired=ref(8);
    else
        separation=pL-p;
        L=RL'*separation;           % PT (5); tuong duong (6)-(8)
        ep=L-P.offset(:,vehicle-1); % PT (12)-(14), he Leader
        desiredPosition=pL-RL*P.offset(:,vehicle-1);
        % Tu Ldot=RLdot'*(pL-pF)+RL'*(vL-vF), Ld_dot=0.
        % Dau +Kp*ep la do ep dinh nghia theo pL-pF.
        vstar=vL+RL*(RLdot'*separation+P.Kp.*ep+P.Kip.*Ip);
        yawDesired=etaL(3); yawRateDesired=qL(3);
    end
    speedLimited=double(norm(vstar)>P.maxSpeed);
    vstar=vstar*min(1,P.maxSpeed/max(norm(vstar),1e-12));
    vfDot=(vstar-vf)/P.tauV;        % [CHON] dao ham co loc, sau PT (26)
    ev=v-vf;                      % PT (27)-(32), dat vd=vf
    accel=vfDot-P.Kv.*ev-P.Kiv.*Iv-compensation(1:3)-P.forceNominal/P.m0;

    %% B. U1 va sin goc dat: PT (34)-(35), (54), dung THAM SO DANH DINH
    phi=eta(1); theta=eta(2); psi=eta(3);
    cphi=cos(phi); ctheta=cos(theta); cpsi=cos(psi);
    sphi=sin(phi); stheta=sin(theta); spsi=sin(psi);
    cp=safe_cos(cphi,P.minCos); ct=safe_cos(ctheta,P.minCos);
    cy=safe_cos(cpsi,P.minCos);
    thrustRaw=P.m0*(P.g+accel(3))/(cp*ct);
    thrust=max(P.minThrust,min(P.maxThrust,thrustRaw));
    sinThetaRaw=P.m0*(accel(1)-sphi*spsi*thrust/P.m0)/(cp*cy*thrust);
    sinPhiRaw=-P.m0*(accel(2)-cphi*stheta*spsi*thrust/P.m0)/(cy*thrust);
    sinRaw=[sinPhiRaw;sinThetaRaw];
    sinTarget=max(-sin(P.maxTilt),min(sin(P.maxTilt),sinRaw));
    sfDot=(sinTarget-sf)/P.tauS;    % [CHON] loc sin goc dat

    %% C. PI goc -> van toc goc ao: PT (36)-(41) va yaw sau PT (43)
    ea=[sphi-sf(1);stheta-sf(2);atan2(sin(psi-yawDesired),cos(psi-yawDesired))];
    wstar=[(sfDot(1)-P.Ka(1)*ea(1)-P.Kia(1)*Ia(1))/cp; ...
           (sfDot(2)-P.Ka(2)*ea(2)-P.Kia(2)*Ia(2))/ct; ...
           yawRateDesired-P.Ka(3)*ea(3)-P.Kia(3)*Ia(3)];
    wstarLimited=max(-P.maxRate,min(P.maxRate,wstar));
    wfDot=(wstarLimited-wf)/P.tauW; % [CHON] dao ham co loc
    ew=q-wf;                      % sai so van toc goc, khac sai so goc ea

    %% D. U2,U3,U4: PT (54), voi phan danh dinh SUA PT (45)-(47)
    J=P.J0;
    drift=[(J(2)-J(3))*q(2)*q(3)/J(1)-P.Ir0*q(2)*P.OmegaR/J(1); ...
           (J(3)-J(1))*q(1)*q(3)/J(2)+P.Ir0*q(1)*P.OmegaR/J(2); ...
           (J(1)-J(2))*q(1)*q(2)/J(3)];
    alpha=wfDot-P.Kw.*ew-P.Kiw.*Iw-compensation(4:6);
    torqueRaw=J.*(alpha-drift)-P.torqueNominal;
    torque=max(-P.maxTorque,min(P.maxTorque,torqueRaw));
    control=[thrust;torque(1)/P.arm;torque(2)/P.arm;torque(3)];
    U(iu+(1:4))=control;

    %% E. HOSM: SUA bien do trong PT (49)-(50) thanh ev va ew
    % Observer chi nhan state do duoc, lenh DA gioi han va tham so danh dinh.
    % Tuyet doi khong nhan F that, T that, massScale hay delta that tu Plant.
    R=rotation_and_derivative(eta,q);
    accelNominal=R(:,3)*thrust/P.m0-[0;0;P.g]+P.forceNominal/P.m0;
    alphaNominal=drift+(torque+P.torqueNominal)./J;
    knownErrorDot=[accelNominal-vfDot;alphaNominal-wfDot];
    observerError=observerState-[ev;ew];  % Chính là Sx
    sigma=zeros(6,1);
    for axis=1:6
        if P.observerEpsilon(axis)>0
            sigma(axis)=max(-1,min(1,observerError(axis)/P.observerEpsilon(axis)));
        else
            sigma(axis)=sign(observerError(axis));
        end
    end
    observerDot=-P.lambda1.*sqrt(abs(observerError)).*sigma+disturbanceEstimate+knownErrorDot;
    estimateDot=-P.lambda2.*sigma;
    if P.useHOSM(vehicle)==0
        observerDot=zeros(6,1); estimateDot=zeros(6,1);
    end

    %% F. Cac dao ham tich phan PI: PT (21)-(23), (40)-(41), (55)
    integralDot=[ep;ev;ea;ew];
    for k=1:12
        if (integral(k)>=P.integralLimit(k) && integralDot(k)>0) || ...
           (integral(k)<=-P.integralLimit(k) && integralDot(k)<0)
            integralDot(k)=0; % [CHON] dung tich phan khi dang day vuot gioi han
        end
    end
    Cdot(ic+(1:32))=[integralDot;vfDot;sfDot;wfDot;observerDot;estimateDot];

    %% G. Log de kiem tra, khong tham gia dieu khien
    flags=[double(thrust~=thrustRaw);double(any(torque~=torqueRaw)); ...
           double(any(sinTarget~=sinRaw));double(any(wstarLimited~=wstar)); ...
           speedLimited;double(min(abs([cphi;ctheta;cpsi]))<P.minCos)];
    logC(il+(1:44))=[ep;ev;ea;ew;vf;sf;wf;compensation;desiredPosition;vstar; ...
                     sinTarget;control;flags];
end
end

function value=safe_cos(value,minimum)
% [CHON] Bao ve so hoc, KHONG lam mat diem ky di cua Euler.
if abs(value)<minimum
    if value<0, value=-minimum; else, value=minimum; end
end
end

function [R,Rdot]=rotation_and_derivative(eta,q)
% R: PT (1). Rdot lay dao ham CHINH XAC cua R theo Euler angle rates.
% q o day=[phi_dot;theta_dot;psi_dot], KHONG tu gan la body rate chinh xac.
phi=eta(1); theta=eta(2); psi=eta(3);
Rx=[1 0 0;0 cos(phi) -sin(phi);0 sin(phi) cos(phi)];
Ry=[cos(theta) 0 sin(theta);0 1 0;-sin(theta) 0 cos(theta)];
Rz=[cos(psi) -sin(psi) 0;sin(psi) cos(psi) 0;0 0 1];
R=Rz*Ry*Rx;
% omega=W(eta)^(-1)*eta_dot; W la PT (2).
omega=[q(1)-sin(theta)*q(3); ...
    cos(phi)*q(2)+sin(phi)*cos(theta)*q(3); ...
    -sin(phi)*q(2)+cos(phi)*cos(theta)*q(3)];
S=[0 -omega(3) omega(2);omega(3) 0 -omega(1);-omega(2) omega(1) 0];
Rdot=R*S;
end
