function md = modes(lin, trimInfo, P)
%MODES Identify the classical dynamic modes and compare with textbook approximations.
%   md = uav.modes(lin, trimInfo, P) uses the linear models from
%   uav.linearize and the trim report from uav.trim.
%
%   md.table   struct array, one entry per mode: name, lambda, wn [rad/s],
%              zeta, period [s], tHalf [s] (time to halve; negative = time
%              to double for an unstable mode)
%   md.approx  the same quantities from reduced-order approximations:
%              short period (w-q), phugoid (u-theta, keeps X_u so the
%              propeller's speed dependence is included; Lanchester's
%              constant-thrust estimate is reported too), roll subsidence
%              (L_p), Dutch roll (v-r), spiral (stability criterion sign)

lamLon = eig(lin.Alon(1:4, 1:4));     % altitude only integrates, so leave it out
lamLat = eig(lin.Alat(1:4, 1:4));     % heading likewise

% ---------------------------------------------------------------- longitudinal
[~, k]  = sort(abs(lamLon), 'descend');
lamLon  = lamLon(k);
sp      = describe('Short period', lamLon(1:2));
ph      = describe('Phugoid',      lamLon(3:4));

% ---------------------------------------------------------------- lateral
isCplx = abs(imag(lamLat)) > 1e-9;
dr     = describe('Dutch roll', lamLat(isCplx));
real4  = real(lamLat(~isCplx));
[~, k] = sort(abs(real4), 'descend');
real4  = real4(k);
rl     = describe('Roll subsidence', real4(1));
sl     = describe('Spiral',          real4(end));

md.table = [sp, ph, rl, dr, sl];

% ---------------------------------------------------------------- approximations
Va = trimInfo.Va;
u0 = lin.x0(4);
Xu = lin.Alon(1, 1);
Zu = lin.Alon(2, 1);
md.approx.shortPeriod = describe('Short period (w-q approx.)', eig(lin.Alon([2 3], [2 3])));
md.approx.phugoid.wn   = sqrt(-P.g * Zu / u0);               % u-theta approximation
md.approx.phugoid.zeta = -Xu / (2 * md.approx.phugoid.wn);
md.approx.lanchester.wn   = sqrt(2) * P.g / Va;              % constant-thrust estimate
md.approx.lanchester.zeta = 1 / (sqrt(2) * trimInfo.LD);
md.approx.roll.lambda  = lin.Alat(2, 2);                     % L_p
md.approx.dutchRoll    = describe('Dutch roll (v-r approx.)', eig(lin.Alat([1 3], [1 3])));
md.approx.spiral.criterion = P.Clbeta*P.Cnr - P.Cnbeta*P.Clr;   % > 0 means stable
md.approx.spiral.predictsStable = md.approx.spiral.criterion > 0;
md.lamLon = lamLon;
md.lamLat = lamLat;
end

% =====================================================================
function s = describe(name, lam)
lam = lam(:);
s.name   = name;
s.lambda = lam;
if any(abs(imag(lam)) > 1e-9)
    l = lam(imag(lam) > 0);
    l = l(1);
    s.wn     = abs(l);
    s.zeta   = -real(l) / abs(l);
    s.period = 2*pi / imag(l);
    s.tHalf  = log(2) / -real(l);
else
    l = real(lam(1));                 % slowest root dominates a real pair
    if numel(lam) > 1
        [~, k] = min(abs(real(lam)));
        l = real(lam(k));
    end
    s.wn     = abs(l);
    s.zeta   = sign(-l);              % +1 stable first-order, -1 unstable
    s.period = Inf;
    s.tHalf  = log(2) / -l;
end
end
