function mission = demoMission()
%DEMOMISSION A 75-second test flight that exercises every autopilot channel.
%   mission = uav.demoMission() returns piecewise-constant commands:
%
%     t =  0 s   level at 100 m, 25 m/s, heading 0 deg
%     t =  5 s   turn right to heading 90 deg
%     t = 15 s   climb to 130 m
%     t = 30 s   accelerate to 30 m/s and turn left to heading -60 deg
%     t = 45 s   descend to 110 m and slow to 22 m/s
%     t = 60 s   hold

d2r = pi/180;
mission.t   = [0;   5;      15;     30;      45;      60];
mission.h   = [100; 100;    130;    130;     110;     110];
mission.Va  = [25;  25;     25;     30;      22;      22];
mission.psi = [0;   90*d2r; 90*d2r; -60*d2r; -60*d2r; -60*d2r];
end
