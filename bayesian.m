% bayesian.m - Top-level UQLab driver for TTBI inversion of E (clean, TTBI-only)
clearvars
rng(100,'twister')

% Ensure our forward model exists
if exist('uq_TTBI_forward','file') ~= 2
    error('bayesian:MissingForward','uq_TTBI_forward.m not found on path. Put it in the current folder or add its folder to the path.');
end

% Initialize UQLab
uqlab

%% Header (optional)
uq_figure
try
    [I,~] = imread('SimplySupportedBeam.png');
    image(I)
    axis equal; set(gca,'visible','off');
catch
    clf; text(0.1,0.5,'TTBI UQ Inversion (E only)','FontSize',18); axis off;
end

%% Create UQLab MODEL object that points to uq_TTBI_forward
ModelOpts.mFile = 'uq_TTBI_forward';   % UQLab will call this with numeric inputs
ModelOpts.isVectorized = false;        % forward model is not vectorized
myForwardModel = uq_createModel(ModelOpts);

%% Define prior / input (only E)
PriorOpts.Marginals(1).Name = 'E';
PriorOpts.Marginals(1).Type = 'LogNormal';
% Moments: [mean, std] in Pa — adjust to reflect your prior belief
PriorOpts.Marginals(1).Moments = [30 4.5]*1e9;   % mean 30e9 Pa, std 4.5e9 Pa

myPriorDist = uq_createInput(PriorOpts);

%% Experimental DATA: target frequencies (modes 1 & 2)
target_mode1 = 0.174;
target_mode2 = 0.864;
myData.Name = 'Mode frequencies (target)';
myData.y = [target_mode1; target_mode2];
% Measurement noise (std) for the two frequencies — adjust if you have better estimates
myData.Sigma = [0.005; 0.01];

%% Bayesian inversion options
BayesOpts.Type = 'Inversion';
BayesOpts.Data = myData;
BayesOpts.Model = myForwardModel;
BayesOpts.Prior = myPriorDist;

% MCMC settings (tune as needed)
BayesOpts.Solver.Type = 'MCMC';
BayesOpts.Solver.MCMC.Steps = 6000;
BayesOpts.Solver.MCMC.BurnIn = 2000;
BayesOpts.Solver.MCMC.NChains = 2;
% BayesOpts.Solver.MCMC.Steps = 200;    % small quick test
% BayesOpts.Solver.MCMC.BurnIn = 50;
% BayesOpts.Solver.MCMC.NChains = 1;
BayesOpts.Solver.MCMC.Proposal.Cov = 0.2;

fprintf('Starting Bayesian inversion (this may take a while)...\n');
myBayesianAnalysis = uq_createAnalysis(BayesOpts);

%% Results
uq_print(myBayesianAnalysis)
uq_display(myBayesianAnalysis)

%% Extract posterior mean of E (robust attempts)
postE_mean = NaN;
R = myBayesianAnalysis.Results;

% 1) Try Posterior.Marginals
try
    if isfield(R,'Posterior') && isfield(R.Posterior,'Marginals')
        postMarg = R.Posterior.Marginals;
        for k=1:numel(postMarg)
            if strcmpi(postMarg(k).Name,'E')
                postE_mean = postMarg(k).Moments(1);
                break;
            end
        end
    end
end

% 2) Try typical PostProc MCMC samples (E is column 1 now)
if isnan(postE_mean)
    try
        if isfield(R,'PostProc') && isfield(R.PostProc,'PostProMCMC') && isfield(R.PostProc.PostProMCMC,'Samples')
            samples = R.PostProc.PostProMCMC.Samples;
            if size(samples,2) >= 1
                postE_mean = mean(samples(:,1));
            end
        end
    catch
    end
end

% 3) Try alternate PostProc location
if isnan(postE_mean)
    try
        if isfield(R,'PostProc') && isfield(R.PostProc,'PostProcMCMC') ...
                && isfield(R.PostProc.PostProcMCMC,'Posterior') && isfield(R.PostProc.PostProcMCMC.Posterior,'Marginals')
            pm = R.PostProc.PostProcMCMC.Posterior.Marginals;
            for k=1:numel(pm)
                if strcmpi(pm(k).Name,'E')
                    postE_mean = pm(k).Moments(1);
                    break;
                end
            end
        end
    catch
    end
end

% Final fallback: try scanning Results fields for Samples
if isnan(postE_mean)
    try
        % Scan entire Results for a Samples matrix (rare)
        fn = fieldnames(R);
        for i=1:numel(fn)
            fld = R.(fn{i});
            if isstruct(fld) && isfield(fld,'Samples')
                S = fld.Samples;
                if isnumeric(S) && size(S,2) >= 1
                    postE_mean = mean(S(:,1));
                    break;
                end
            end
        end
    catch
    end
end

% Report
if ~isnan(postE_mean)
    fprintf('Posterior mean of E: %.4e Pa\n', postE_mean);
else
    warning('Could not automatically determine posterior mean of E. Inspect myBayesianAnalysis.Results in workspace.');
end

%% Run TTBI once at posterior mean and plot results (if available)
if ~isnan(postE_mean)
    fprintf('Running forward model at posterior mean of E (and plotting static deflection)...\n');
    Ypost = uq_TTBI_forward(postE_mean, true);
    fprintf('Frequencies at posterior mean: mode1 = %.6f Hz, mode2 = %.6f Hz\n', Ypost(1), Ypost(2));
else
    warning('Skipping final TTBI run due to missing posterior mean.');
end

fprintf('bayesian.m completed.\n');
