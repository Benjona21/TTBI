% bayesian_ttbi_workflow.m
% 1) run TTBI baseline (A00_Run)
% 2) run UQLab Bayesian inversion to update Beam.Prop.E to match target freqs
% 3) run TTBI at posterior mean, display new E, and plot results

clearvars
rng(100,'twister');

% --- Ensure forward wrapper exists ---
if exist('uq_TTBI_forward','file') ~= 2
    error('bayesian_ttbi_workflow:MissingForward','uq_TTBI_forward.m not found on path. Put it in the current folder or add its folder to the path.');
end

% --- Run an initial TTBI to populate workspace variables (baseline) ---
fprintf('Running initial TTBI (A00_Run) to populate workspace variables...\n');
% preserve Beam if exists, then run A00_Run
if evalin('base','exist(''Beam'',''var'')')
    % keep Beam, clear others
    evalin('base','clearvars -except Beam');
else
    % clear base workspace to start fresh
    evalin('base','clearvars');
end

runPath = which('A00_Run');
if ~isempty(runPath)
    run(runPath);
else
    run('A00_Run');
end
fprintf('Initial TTBI run complete.\n');

% --- Initialize UQLab ---
uqlab

% Optional: show a header image if available
uq_figure
try
    [I,~] = imread('SimplySupportedBeam.png');
    image(I); axis equal; set(gca,'visible','off');
catch
    clf; text(0.1,0.5,'TTBI UQ Inversion (E only)','FontSize',18); axis off;
end

%% Create UQLab MODEL object that points to uq_TTBI_forward
ModelOpts.mFile = 'uq_TTBI_forward';   % UQLab will call this with numeric inputs (1xP row vectors)
ModelOpts.isVectorized = false;        % wrapper handles single-sample evaluation (script-style TTBI)
myForwardModel = uq_createModel(ModelOpts);

%% Define prior / input (only E)
PriorOpts.Marginals(1).Name = 'E';
PriorOpts.Marginals(1).Type = 'Lognormal';     % try 'Lognormal' (case used by many UQLab versions)
% Prior: mean and std (Pa). Adjust to reflect your prior belief.
PriorOpts.Marginals(1).Moments = [30 4.5]*1e9;   % mean 30e9 Pa, std 4.5e9 Pa

myPriorDist = uq_createInput(PriorOpts);

%% Experimental DATA: target frequencies (modes 1 & 2)
target_mode1 = 0.174;
target_mode2 = 0.864;
myData.Name = 'Mode frequencies (target)';
myData.y = [target_mode1; target_mode2];

% Measurement noise (std) for the two frequencies — adjust if you have better estimates
sigma_vec = [0.005; 0.01];            % std deviations (Hz)
myData.Sigma = diag(sigma_vec.^2);    % covariance matrix (required by UQLab likelihood)

%% Bayesian inversion options
BayesOpts.Type = 'Inversion';
BayesOpts.Data = myData;
BayesOpts.Model = myForwardModel;
BayesOpts.Prior = myPriorDist;

% MCMC settings (tune as needed). Keep these small for quick tests, larger for production.
BayesOpts.Solver.Type = 'MCMC';
BayesOpts.Solver.MCMC.Steps = 6000;
BayesOpts.Solver.MCMC.BurnIn = 2000;
BayesOpts.Solver.MCMC.NChains = 2;

% Proposal: for 1D E, scalar covariance is OK; if multiple params provide matrix.
BayesOpts.Solver.MCMC.Proposal.Cov = 0.2;

fprintf('Starting Bayesian inversion (this may take a while)...\n');
myBayesianAnalysis = uq_createAnalysis(BayesOpts);

%% Results & display
uq_print(myBayesianAnalysis)
uq_display(myBayesianAnalysis)

%% Extract posterior mean of E (robust attempts)
postE_mean = NaN;
R = myBayesianAnalysis.Results;

% Preferred: Posterior.Marginals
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

% fallback: MCMC Samples in PostProc
if isnan(postE_mean)
    try
        if isfield(R,'PostProc')
            % look for Samples across PostProc fields
            postFields = fieldnames(R.PostProc);
            for i=1:numel(postFields)
                fld = R.PostProc.(postFields{i});
                if isstruct(fld) && isfield(fld,'Samples')
                    S = fld.Samples;
                    if isnumeric(S) && size(S,2) >= 1
                        postE_mean = mean(S(:,1));
                        break;
                    end
                end
            end
        end
    catch
    end
end

% another fallback: scan Results top-level for any Samples field
if isnan(postE_mean)
    try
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

%% Assign posterior mean back into Beam.Prop.E and rerun TTBI to produce final outputs
if ~isnan(postE_mean)
    fprintf('Assigning posterior mean to Beam.Prop.E and re-running A00_Run to get final frequencies/modes...\n');

    % Get Beam if exists, otherwise create minimal Beam struct
    if evalin('base','exist(''Beam'',''var'')')
        Beam = evalin('base','Beam');
        if ~isfield(Beam,'Prop'), Beam.Prop = struct(); end
    else
        Beam = struct();
        Beam.Prop = struct();
    end

    Beam.Prop.E = postE_mean;
    % keep existing I if present, otherwise keep previous (or warn)
    if ~isfield(Beam.Prop,'I')
        % If you have a recommended default for I, set it here; otherwise keep missing
        warning('Beam.Prop.I not present in workspace; not modifying I.');
    end
    assignin('base','Beam',Beam);

    % Re-run A00_Run with updated Beam to get final freqs/modes
    runPath = which('A00_Run');
    if ~isempty(runPath)
        run(runPath);
    else
        run('A00_Run');
    end

    % Try to fetch expected output variables that you mentioned
    freqs_bridge = [];
    freqs_coupled = [];
    modes_bridge = [];
    modes_coupled = [];

    try
        if evalin('base','exist(''freqs_bridge'',''var'')')
            freqs_bridge = evalin('base','freqs_bridge');
        end
    catch
    end
    try
        if evalin('base','exist(''freqs_coupled'',''var'')')
            freqs_coupled = evalin('base','freqs_coupled');
        end
    catch
    end
    try
        if evalin('base','exist(''modes_bridge'',''var'')')
            modes_bridge = evalin('base','modes_bridge');
        end
    catch
    end
    try
        if evalin('base','exist(''modes_coupled'',''var'')')
            modes_coupled = evalin('base','modes_coupled');
        end
    catch
    end

    % Also try commonly-used container locations
    if isempty(freqs_bridge)
        try
            if evalin('base','exist(''Model'',''var'')') && evalin('base','isfield(Model,''Freqs'')')
                tmpf = evalin('base','Model.Freqs');
                freqs_bridge = tmpf(:);
            end
        catch
        end
    end
    if isempty(freqs_bridge)
        if evalin('base','exist(''Sol'',''var'')')
            try
                if isstruct(evalin('base','Sol')) && isfield(evalin('base','Sol'),'Model') && isfield(evalin('base','Sol').Model,'Freqs')
                    freqs_bridge = evalin('base','Sol.Model.Freqs');
                end
            catch
            end
        end
    end

    % Print extracted frequency info if available
    if ~isempty(freqs_bridge)
        fprintf('Final freqs_bridge (first two): %.6f, %.6f\n', freqs_bridge(1), freqs_bridge(2));
    else
        warning('Final freqs_bridge not found in workspace after final run.');
    end

    % Display final Beam.Prop.E
    try
        Beam_final = evalin('base','Beam');
        if isfield(Beam_final,'Prop') && isfield(Beam_final.Prop,'E')
            fprintf('Final Beam.Prop.E = %.4e Pa\n', Beam_final.Prop.E);
        end
    catch
    end

else
    warning('Skipping final TTBI run because posterior mean of E was not determined.');
end

%% Plotting: compare target vs final predicted and show posterior diagnostics
% 1) Target vs predicted frequencies (if freqs_bridge available)
figure;
hold on; box on;
plot(1:2, myData.y, 'ko', 'MarkerSize',10,'MarkerFaceColor','k');
if exist('freqs_bridge','var') && ~isempty(freqs_bridge)
    plot(1:2, freqs_bridge(1:2), 'bs-', 'LineWidth',1.5, 'MarkerFaceColor','b');
end
xlabel('Mode index'); ylabel('Frequency (Hz)');
legend('Target','Predicted (final)');
title('Target vs Predicted frequencies (modes 1 & 2)');
xticks([1 2]);
hold off;

% 2) Plot posterior samples if available (trace and histogram)
% Try to find samples in Results.PostProc.*.Samples
samples = [];
try
    if isfield(R,'PostProc')
        postFields = fieldnames(R.PostProc);
        for i=1:numel(postFields)
            fld = R.PostProc.(postFields{i});
            if isstruct(fld) && isfield(fld,'Samples')
                S = fld.Samples;
                if isnumeric(S)
                    samples = S(:,1); % first column is E
                    break;
                end
            end
        end
    end
end
if isempty(samples)
    % try top-level Samples
    try
        fn = fieldnames(R);
        for i=1:numel(fn)
            fld = R.(fn{i});
            if isstruct(fld) && isfield(fld,'Samples')
                S = fld.Samples;
                if isnumeric(S)
                    samples = S(:,1);
                    break;
                end
            end
        end
    catch
    end
end

if ~isempty(samples)
    figure;
    subplot(2,1,1);
    plot(samples,'-'); title('MCMC trace (E)'); ylabel('E (Pa)');
    subplot(2,1,2);
    histogram(samples, 40); title('Posterior histogram (E)'); xlabel('E (Pa)');
else
    warning('No MCMC samples found for plotting traces/histogram.');
end

% 3) If modes matrices are present, attempt a simple plot of first mode shape
if exist('modes_bridge','var') && ~isempty(modes_bridge)
    try
        figure;
        % modes_bridge assumed to be matrix: nodes x modeIndex (adjust indexing if transposed)
        mode1vec = modes_bridge(:,1);
        plot(mode1vec, 'LineWidth',1.5);
        title('Bridge mode 1 shape (final)'); xlabel('DOF / node index'); ylabel('Mode amplitude');
    catch
        warning('Could not plot modes_bridge — unexpected shape or contents.');
    end
end

if exist('modes_coupled','var') && ~isempty(modes_coupled)
    try
        figure;
        mode1c = modes_coupled(:,1);
        plot(mode1c, 'LineWidth',1.5);
        title('Coupled system mode 1 shape (final)'); xlabel('DOF / node index'); ylabel('Mode amplitude');
    catch
        warning('Could not plot modes_coupled — unexpected shape or contents.');
    end
end

fprintf('bayesian_ttbi_workflow.m completed.\n');
