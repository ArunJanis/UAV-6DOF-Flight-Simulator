function AP = designAutopilot(P, Va0, TM, W)
%DESIGNAUTOPILOT LQR autopilot with integral action, designed on the linear model.
%   AP = uav.designAutopilot(P, Va0, TM) trims the aircraft at Va0 [m/s],
%   linearises it and computes two LQI gain matrices:
%
%   Longitudinal  x = [u w q theta h  int(h-h_ref)  int(Va-Va_ref)]'
%                 u = [de dt]'          -> holds altitude and airspeed
%   Lateral       x = [v p r phi psi  int(psi-psi_ref)]'
%                 u = [da dr]'          -> holds heading, coordinates turns
%
%   Weights follow Bryson's rule: each state and input is divided by the
%   largest value we are willing to accept. TM is the trim map from
%   uav.trimMap, used for feed-forward over the whole speed range.
%
%   AP = uav.designAutopilot(P, Va0, TM, W) overrides any of the Bryson
%   limits: W.xmaxLon (1x7), W.umaxLon (1x2), W.xmaxLat (1x6), W.umaxLat (1x2).
%
%   See also uav.autopilot, uav.lqrCare, uav.referenceGenerator.

d2r = pi/180;
[x12, d0, trimInfo] = uav.trim(Va0, 0, Inf, P);
lin = uav.linearize(x12, d0, P);
u0  = x12(4);  w0 = x12(6);

% ---------------------------------------------------------------- longitudinal LQI
Cz   = [0 0 0 0 1; u0/Va0 w0/Va0 0 0 0];             % outputs to integrate: h, Va
Alon = [lin.Alon zeros(5,2); Cz zeros(2,2)];
Blon = [lin.Blon; zeros(2,2)];
W0.xmaxLon = [2, 2, 20*d2r, 10*d2r, 3, 4, 3];         % u w q theta h  zh zV
W0.umaxLon = [8*d2r, 0.25];                           % de dt
W0.xmaxLat = [1.5, 30*d2r, 20*d2r, 8*d2r, 6*d2r, 10*d2r];    % v p r phi psi zpsi
W0.umaxLat = [10*d2r, 10*d2r];                               % da dr
if nargin >= 4
    f = fieldnames(W);
    for k = 1:numel(f), W0.(f{k}) = W.(f{k}); end
end
xmaxLon = W0.xmaxLon;  umaxLon = W0.umaxLon;
xmaxLat = W0.xmaxLat;  umaxLat = W0.umaxLat;
QLon = diag(1 ./ xmaxLon.^2);  RLon = diag(1 ./ umaxLon.^2);
[AP.Klon, ~, AP.lonInfo] = uav.lqrCare(Alon, Blon, QLon, RLon);

% ---------------------------------------------------------------- lateral LQI
Alat = [lin.Alat zeros(5,1); 0 0 0 0 1 0];            % integrate heading error
Blat = [lin.Blat; 0 0];
QLat = diag(1 ./ xmaxLat.^2);  RLat = diag(1 ./ umaxLat.^2);
[AP.Klat, ~, AP.latInfo] = uav.lqrCare(Alat, Blat, QLat, RLat);

% ---------------------------------------------------------------- bookkeeping
AP.Va0    = Va0;
AP.x12    = x12;
AP.delta0 = d0;
AP.trim   = trimInfo;
AP.lin    = lin;
AP.TM     = TM;
AP.latFF  = d0(2:3);                                  % aileron/rudder that cancel prop torque
AP.weights = struct('xmaxLon', xmaxLon, 'umaxLon', umaxLon, ...
                    'xmaxLat', xmaxLat, 'umaxLat', umaxLat);

% reference-model limits (what the guidance asks of the airframe)
AP.ref.hdotMax   = 3.0;          % max climb/descent rate        [m/s]
AP.ref.kh        = 0.4;          % altitude capture gain          [1/s]
AP.ref.tauH      = 1.5;          % climb-rate smoothing           [s]
AP.ref.psidotMax = 12*d2r;       % max turn rate                  [rad/s]
AP.ref.phiMax    = 30*d2r;       % max commanded bank angle       [rad]
AP.ref.kpsi      = 0.6;          % heading capture gain           [1/s]
AP.ref.tauPsi    = 1.0;          % turn-rate smoothing            [s]
AP.ref.aMax      = 0.8;          % max airspeed change rate       [m/s^2]
end
