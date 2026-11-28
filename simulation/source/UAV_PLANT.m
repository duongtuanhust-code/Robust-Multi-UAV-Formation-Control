function [Xdot,logP] = UAV_PLANT(t,X,U,P)
%#codegen
% PT (4): mo hinh Euler goc nho cua bai bao, KHONG phai day du PT (3).
% Moi UAV: X=[p(3);v(3);eta(3);eta_dot(3)].
% logP chi ghi ket qua: [delta_that(6);F_E(3);T_B(3);vWind_E(3)]/UAV.
Xdot=zeros(36,1); logP=zeros(45,1);
for vehicle=1:3
    ix=(vehicle-1)*12; iu=(vehicle-1)*4; il=(vehicle-1)*15;
    v=X(ix+(4:6)); eta=X(ix+(7:9)); q=X(ix+(10:12));
    u=U(iu+(1:4));
    phi=eta(1); theta=eta(2); psi=eta(3);
    Rx=[1 0 0;0 cos(phi) -sin(phi);0 sin(phi) cos(phi)];
    Ry=[cos(theta) 0 sin(theta);0 1 0;-sin(theta) 0 cos(theta)];
    Rz=[cos(psi) -sin(psi) 0;sin(psi) cos(psi) 0;0 0 1];
    R=Rz*Ry*Rx; % PT (1), B -> E

    %% Gio: muc 5, sua thoi gian, chieu luc can va he toa do
    speed=P.windSpeed(vehicle)*(1+P.windVariation*sin(P.windOmega*t));
    beta=P.windDirection*(1+P.windDirectionChange);
    k=min(floor(max(0,t)/P.windNoiseTs)+1,size(P.windNoise,1)-1);
    fraction=max(0,min(1,t/P.windNoiseTs-(k-1)));
    noise=(1-fraction)*P.windNoise(k,2*vehicle-1:2*vehicle)+ ...
        fraction*P.windNoise(k+1,2*vehicle-1:2*vehicle);
    wind=P.windOn*[speed*cos(beta)+P.windNoiseAmplitude*noise(1); ...
                      speed*sin(beta)+P.windNoiseAmplitude*noise(2);0];
    apparentBody=R'*(v-wind);    % cung he toa do truoc khi tru van toc
    forceBody=-0.5*P.rho*P.aeroCd*[P.area(1)*apparentBody(1)*abs(apparentBody(1)); ...
        P.area(2)*apparentBody(2)*abs(apparentBody(2));0];
    forceEarth=R*forceBody;
    torqueWind=cross(P.aeroCenter,forceBody); % T=r x F; sua dau T_theta
    torqueControl=[P.arm*u(2);P.arm*u(3);u(4)];

    %% PT (4), tham so that = danh dinh * he so sai lech, Bang 1
    mass=P.m0*P.massScale; J=P.J0*P.inertiaScale;
    drift=[(J(2)-J(3))*q(2)*q(3)/J(1)-P.Ir0*q(2)*P.OmegaR/J(1); ...
           (J(3)-J(1))*q(1)*q(3)/J(2)+P.Ir0*q(1)*P.OmegaR/J(2); ...
           (J(1)-J(2))*q(1)*q(2)/J(3)];
    acceleration=R(:,3)*u(1)/mass-[0;0;P.g]+forceEarth/mass;
    alpha=drift+(torqueControl+torqueWind)./J;
    Xdot(ix+(1:12))=[v;acceleration;q;alpha];

    %% Delta that = RHS that - RHS danh dinh: PT (33), (48)
    % Chi xuat logP, khong noi vao Controller.
    J0=P.J0;
    drift0=[(J0(2)-J0(3))*q(2)*q(3)/J0(1)-P.Ir0*q(2)*P.OmegaR/J0(1); ...
            (J0(3)-J0(1))*q(1)*q(3)/J0(2)+P.Ir0*q(1)*P.OmegaR/J0(2); ...
            (J0(1)-J0(2))*q(1)*q(2)/J0(3)];
    acceleration0=R(:,3)*u(1)/P.m0-[0;0;P.g]+P.forceNominal/P.m0;
    alpha0=drift0+(torqueControl+P.torqueNominal)./J0;
    delta=[acceleration-acceleration0;alpha-alpha0];
    logP(il+(1:15))=[delta;forceEarth;torqueWind;wind];
end
end
