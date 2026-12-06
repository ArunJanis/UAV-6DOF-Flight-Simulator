function D = drydenValidation(Va, dt, level, Tsim, seed)
%DRYDENVALIDATION Check simulated gusts against the Dryden spectra and variances.
%   D = uav.drydenValidation(Va, dt, level, Tsim, seed) generates Tsim
%   seconds of turbulence with uav.drydenModel and returns:
%
%   D.f, D.Psim (3xNf)   Welch estimate of the one-sided gust PSD [(m/s)^2/Hz]
%   D.Pth (3xNf)         theoretical one-sided PSD 2|H(j 2 pi f)|^2
%   D.sigmaSim, D.sigma  sample and specified standard deviations [m/s]
%   D.sigmaExact         standard deviations of the discrete model, from
%                        its discrete Lyapunov equation (no sampling noise)
%
%   The PSD estimator is a plain Welch average with a Hann window and
%   50% overlap, written out here so no Signal Processing Toolbox is needed.

G = uav.drydenModel(Va, dt, level);
rng(seed);
N = round(Tsim / dt);
x = zeros(G.n, 1);
g = zeros(3, N);
noise = G.Lq * randn(G.n, N);
for k = 1:N
    g(:, k) = G.C * x;
    x = G.Ad * x + noise(:, k);
end

% Welch PSD
fs   = 1 / dt;
Lseg = 2^nextpow2(round(120 / dt));          % ~2-minute segments
w    = 0.5 - 0.5*cos(2*pi*(0:Lseg-1).'/(Lseg-1));
step = Lseg / 2;
nSeg = floor((N - Lseg) / step) + 1;
nf   = Lseg/2 + 1;
Psim = zeros(3, nf);
for c = 1:3
    acc = zeros(nf, 1);
    for s = 1:nSeg
        seg = g(c, (s-1)*step + (1:Lseg)).';
        X   = fft(w .* (seg - mean(seg)));
        acc = acc + abs(X(1:nf)).^2;
    end
    Pc = acc / (nSeg * fs * sum(w.^2));
    Pc(2:end-1) = 2 * Pc(2:end-1);           % one-sided
    Psim(c, :) = Pc.';
end
f = (0:nf-1) * fs / Lseg;

% theory: one-sided PSD of each continuous shaping filter
s  = 1i * 2*pi*f;
a  = Va ./ G.L;
Hu = G.sigma(1) * sqrt(2*a(1)) ./ (s + a(1));
Hv = G.sigma(2) * sqrt(3*a(2)) * (s + a(2)/sqrt(3)) ./ (s + a(2)).^2;
Hw = G.sigma(3) * sqrt(3*a(3)) * (s + a(3)/sqrt(3)) ./ (s + a(3)).^2;
Pth = 2 * abs([Hu; Hv; Hw]).^2;

% exact discrete-model variance: X = Ad X Ad' + Qd
n  = G.n;
Xs = reshape((eye(n^2) - kron(G.Ad, G.Ad)) \ G.Qd(:), n, n);

D.f = f;  D.Psim = Psim;  D.Pth = Pth;
D.sigmaSim   = std(g, 0, 2).';
D.sigma      = G.sigma;
D.sigmaExact = sqrt(diag(G.C * Xs * G.C.')).';
D.g = g(:, 1:min(N, round(60/dt)));            % first minute, for plotting
D.dt = dt;  D.Tsim = Tsim;
end
