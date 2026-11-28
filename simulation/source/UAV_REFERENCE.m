function ref = UAV_REFERENCE(t,P)
%#codegen
% Muc 5: moc quy dao. ref=[p_dat(3);v_dat(3);yaw_dat;yaw_dot_dat].
% [CHON] Noi bac 5 de van toc va gia toc lien tuc tai cac moc.
ref = zeros(8,1);
ref(7) = P.leaderYaw;
if t >= P.waypointTime(5)
    ref(1:3) = P.waypoint(:,5);
else
    segment = 1;
    for k=1:4
        if t>=P.waypointTime(k), segment=k; end
    end
    duration = P.waypointTime(segment+1)-P.waypointTime(segment);
    s = max(0,min(1,(t-P.waypointTime(segment))/duration));
    if P.smoothPath==1
        h = 10*s^3-15*s^4+6*s^5;
        hdot = (30*s^2-60*s^3+30*s^4)/duration;
    else
        h = s;
        hdot = 1/duration;
    end
    change = P.waypoint(:,segment+1)-P.waypoint(:,segment);
    ref(1:3) = P.waypoint(:,segment)+h*change;
    ref(4:6) = hdot*change;
end
end
