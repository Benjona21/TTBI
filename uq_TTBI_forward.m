function Y = uq_TTBI_forward_multi(X)
% uq_TTBI_forward_multi - wrapper for TTBI to set [E,I,rho,damping.per],
% run A00_Run (and minimal setup if needed), and return freqs_bridge(1:2).
%
% Usage:
%   Y = uq_TTBI_forward_multi([E, I, rho, damping])
%   Y = uq_TTBI_forward_multi(Nx4_matrix)   % returns Nx2 matrix
%
% NOTE: This wrapper intentionally DOES NOT clear the base workspace so
% that precomputed variables like Coup/Calc/Model survive.

% Handle vectorized call (N rows)
if size(X,1) > 1
    n = size(X,1);
    Y = zeros(n,2);
    for ii = 1:n
        Y(ii,:) = uq_TTBI_forward_multi(X(ii,:));
    end
    return;
end

% Single sample
if numel(X) < 4
    error('uq_TTBI_forward_multi:BadInput', 'Input X must have 4 entries: [E,I,rho,damping]');
end
Eval = X(1); Ival = X(2); rhoval = X(3); dampval = X(4);

% Prepare Beam in base workspace
if evalin('base','exist(''Beam'',''var'')')
    B = evalin('base','Beam');
    if ~isstruct(B), B = struct(); end
    if ~isfield(B,'Prop'), B.Prop = struct(); end
else
    B = struct(); B.Prop = struct();
end

B.Prop.E   = Eval;
B.Prop.I   = Ival;
B.Prop.rho = rhoval;
if ~isfield(B,'Damping'), B.Damping = struct(); end
B.Damping.per = dampval;

assignin('base','Beam',B);

% If Coup (or other setup vars) missing, try to run likely setup scripts (safe checks)
% We do this only if the variables are missing and the corresponding script exists.
neededVars = {'Coup','Calc','Model'};
missing = cellfun(@(n) ~evalin('base',sprintf('exist(''%s'',''var'')', n)), neededVars);

if any(missing)
    % list of common setup scripts in typical TTBI workflows (safe: check with which)
    candidateScripts = {'B03_BeamMatrices','B10_Coupling','B20_Setup','B30_Prepare','B56_ModelFrq'};
    for s = 1:numel(candidateScripts)
        scriptName = candidateScripts{s};
        p = which(scriptName);
        if ~isempty(p)
            try
                run(p);
            catch
                % ignore failures; we'll try other scripts or proceed to A00_Run
            end
        end
    end
end

% Now run A00_Run (must remain in same folder or on MATLAB path)
runPath = which('A00_Run');
if ~isempty(runPath)
    run(runPath);
else
    % fallback attempt (will error if not on path)
    run('A00_Run');
end

% Attempt to extract freqs_bridge
try
    if evalin('base','exist(''freqs_bridge'',''var'')')
        f = evalin('base','freqs_bridge');
        if isnumeric(f) && numel(f) >= 2 && all(isfinite(f(1:2)))
            Y = [f(1), f(2)];
            return;
        end
    end
end

% Fallback to Model.Freqs
try
    if evalin('base','exist(''Model'',''var'')')
        mf = evalin('base','Model.Freqs');
        if isnumeric(mf) && numel(mf) >= 2 && all(isfinite(mf(1:2)))
            Y = [mf(1), mf(2)];
            return;
        end
    end
end

% Fallback to Sol.Model.Freqs
try
    if evalin('base','exist(''Sol'',''var'')')
        sf = evalin('base','Sol.Model.Freqs');
        if isnumeric(sf) && numel(sf) >= 2 && all(isfinite(sf(1:2)))
            Y = [sf(1), sf(2)];
            return;
        end
    end
end

% If not found, save debug and throw
try
    ts = datestr(now,'yyyymmdd_HHMMSS');
    fname = sprintf('uq_TTBI_forward_multi_debug_%s.mat', ts);
    save(fname, '-v7.3');
    warning('uq_TTBI_forward_multi:DebugSaved', 'Saved workspace debug to %s', fname);
catch
    % ignore save failure
end

error('uq_TTBI_forward_multi:NoFreqs', 'Could not find freqs_bridge or fallback frequency outputs.');
end
