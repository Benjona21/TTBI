% TTBI_MH_Inversion_directCall.m
% Metropolis-Hastings MCMC for [E, rho, I, zeta] calling uq_TTBI_Model directly.
clearvars
close all
clc
rng(100,'twister')

fprintf('Running MH inversion (direct forward calls to uq_TTBI_Model)...\n');

%% -------------------- (0) Settings & Observations -----------------------
f_obs = 0.174;           % observed frequency [Hz]
sigma_obs = 0.02;        % assumed known observation noise (Hz)

nSamples = 20000;        % total MCMC draws
burnIn = 5000;
thin = 5;
nKeep = floor((nSamples - burnIn)/thin);
progress_every = 500;

%% Ensure forward function is available
if exist('uq_TTBI_Model','file') ~= 2
    error('uq_TTBI_Model not found on path. Add folder and try again.');
end

%% -------------------- (1) Priors ---------------------------------------
% E lognormal moments -> normal params
E_mean = 2.1e11; E_std = 2.1e10;
phi = sqrt(log(1 + (E_std/E_mean)^2));
mu_ln = log(E_mean) - 0.5*phi^2;

% rho Gaussian
rho_mean = 7850; rho_std = 500;

% I lognormal
I_mean = 0.015; I_std = 0.005;
phiI = sqrt(log(1 + (I_std/I_mean)^2));
muI_ln = log(I_mean) - 0.5*phiI^2;

% zeta uniform
zeta_a = 0.001; zeta_b = 0.05;

logprior = @(x) prior_logpdf(x, mu_ln, phi, rho_mean, rho_std, muI_ln, phiI, zeta_a, zeta_b);

%% -------------------- (2) Initialization & proposal --------------------
x0 = [E_mean, rho_mean, I_mean, (zeta_a+zeta_b)/2];
xt0 = transform_to_t(x0);

% Proposal covariance in t-space (tuned)
Cprop = diag([ (0.05)^2, (200)^2, (0.05)^2, (0.003)^2 ]);

samples_t = zeros(nSamples,4);
samples = zeros(nSamples,4);
logpost = -Inf(nSamples,1);
accept = false(nSamples,1);

% first sample
samples_t(1,:) = xt0;
samples(1,:) = x0;
% Evaluate forward model directly (call uq_TTBI_Model)
try
    f0 = uq_TTBI_Model(samples(1,:));    % expects row vector [E rho I zeta]
catch ME
    warning('Initial forward model call failed: %s', ME.message);
    f0 = NaN;
end
loglike0 = log_likelihood(f0, f_obs, sigma_obs);
logprior0 = logprior(samples(1,:));
logpost(1) = loglike0 + logprior0;
fprintf('Initial forward freq = %.6g Hz, logpost = %.3g\n', f0, logpost(1));

%% -------------------- (3) MH sampling ----------------------------------
nAccepted = 0;
for k = 2:nSamples
    % propose in t-space
    prop_t = mvnrnd(samples_t(k-1,:), Cprop);
    prop_x = transform_from_t(prop_t);
    
    % quick prior support check
    if prop_x(4) < zeta_a || prop_x(4) > zeta_b || prop_x(1)<=0 || prop_x(3)<=0
        samples_t(k,:) = samples_t(k-1,:);
        samples(k,:) = samples(k-1,:);
        logpost(k) = logpost(k-1);
        accept(k) = false;
        continue
    end
    
    % forward eval (direct function call)
    try
        f_prop = uq_TTBI_Model(prop_x);
    catch ME
        warning('Forward model error at iter %d: %s', k, ME.message);
        f_prop = NaN;
    end
    
    if ~isfinite(f_prop)
        samples_t(k,:) = samples_t(k-1,:);
        samples(k,:) = samples(k-1,:);
        logpost(k) = logpost(k-1);
        accept(k) = false;
        continue
    end
    
    % posterior
    lp_prop = logprior(prop_x);
    ll_prop = log_likelihood(f_prop, f_obs, sigma_obs);
    logpost_prop = lp_prop + ll_prop;
    
    logalpha = logpost_prop - logpost(k-1);
    if log(rand) < logalpha
        samples_t(k,:) = prop_t;
        samples(k,:) = prop_x;
        logpost(k) = logpost_prop;
        accept(k) = true;
        nAccepted = nAccepted + 1;
    else
        samples_t(k,:) = samples_t(k-1,:);
        samples(k,:) = samples(k-1,:);
        logpost(k) = logpost(k-1);
        accept(k) = false;
    end
    
    if mod(k, progress_every) == 0
        fprintf('Iter %d/%d, acc rate=%.3f, current E=%.3e\n', k, nSamples, nAccepted/(k-1), samples(k,1));
    end
end

accept_rate = nAccepted/(nSamples-1);
fprintf('Sampling done. Acceptance rate = %.3f\n', accept_rate);

%% -------------------- (4) Postprocess & save ---------------------------
idx = (burnIn+1):thin:nSamples;
post = samples(idx,:);
save('TTBI_MH_posterior_direct.mat','post','f_obs','sigma_obs','accept_rate','samples','logpost');

fprintf('Saved posterior to TTBI_MH_posterior_direct.mat\n');

% quick summaries
m = mean(post,1); s = std(post,[],1);
fprintf('Posterior means/std: E=%.3e(%.3e), rho=%.1f(%.1f), I=%.5f(%.5f), zeta=%.5f(%.5f)\n', ...
    m(1),s(1),m(2),s(2),m(3),s(3),m(4),s(4));

% Plots
figure;
subplot(4,1,1); plot(post(:,1)); ylabel('E'); title('Trace (post)');
subplot(4,1,2); plot(post(:,2)); ylabel('\rho');
subplot(4,1,3); plot(post(:,3)); ylabel('I');
subplot(4,1,4); plot(post(:,4)); ylabel('\zeta'); xlabel('index');

figure; plotmatrix(post); title('Posterior pairwise');

%% ===================== Helper functions =================================

function lp = prior_logpdf(x, mu_ln, phi, rho_mean, rho_std, muI_ln, phiI, zeta_a, zeta_b)
    E = x(1); rho = x(2); I = x(3); zeta = x(4);
    % E lognormal (normal on log(E))
    if E <= 0
        lpE = -Inf;
    else
        lpE = -0.5*((log(E)-mu_ln)/phi)^2 - log(E) - log(phi) - 0.5*log(2*pi);
    end
    lpR = -0.5*((rho-rho_mean)/rho_std)^2 - log(rho_std) - 0.5*log(2*pi);
    if I <= 0
        lpI = -Inf;
    else
        lpI = -0.5*((log(I)-muI_ln)/phiI)^2 - log(I) - log(phiI) - 0.5*log(2*pi);
    end
    if zeta < zeta_a || zeta > zeta_b
        lpZ = -Inf;
    else
        lpZ = -log(zeta_b - zeta_a);
    end
    lp = lpE + lpR + lpI + lpZ;
end

function t = transform_to_t(x)
    t = [log(x(1)), x(2), log(x(3)), x(4)];
end

function x = transform_from_t(t)
    x = [exp(t(1)), t(2), exp(t(3)), t(4)];
end

function ll = log_likelihood(f_model, f_obs, sigma)
    if ~isfinite(f_model)
        ll = -Inf;
    else
        r = f_obs - f_model;
        ll = -0.5*(r.^2)/(sigma^2) - log(sqrt(2*pi)*sigma);
    end
end
