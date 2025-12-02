function [Track] = B51_RailVariables(Track, Calc)
% Definition of variables related to the Track
%
% Extends the Track structure to include rail mesh fields
% required by B54_ModelMatrices and other modules.

% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *** Licensed under the GNU General Public License v3.0                ***
% *** Author: Daniel Cantero (daniel.cantero@ntnu.no)                   ***
% *************************************************************************

% -------------------------------------------------------------------------
% % ---- Inputs ----
% Track = Structure with Track variables
% Calc = Structure with Calculation variables
% % ---- Outputs ----
% Track = Extended Track structure
% -------------------------------------------------------------------------

% --- Basic rail geometry ---
Track.Rail.Prop.L = Calc.Profile.L;
Track.Rail.Prop.A = 1;

% Ensure necessary mesh properties exist
if ~isfield(Track,'Sleeper') || ~isfield(Track.Sleeper,'spacing')
    Track.Sleeper.spacing = 0.6;  % default sleeper spacing [m]
end
if ~isfield(Track,'Rail') || ~isfield(Track.Rail,'Mesh') || ...
   ~isfield(Track.Rail.Mesh,'Ele') || ~isfield(Track.Rail.Mesh.Ele,'num_per_spacing')
    Track.Rail.Mesh.Ele.num_per_spacing = 2;  % default
end

% --- Compute number of elements ---
Track.Rail.Mesh.Ele.num = ...
    round(Track.Rail.Prop.L / Track.Sleeper.spacing * Track.Rail.Mesh.Ele.num_per_spacing);

% --- Consistent mass option ---
Track.Rail.Options.k_Mconsist = 1;

% --- Boundary conditions ---
if Calc.Options.redux == 0
    % Boundary conditions - None
    Track.Rail.BC.loc = [];
    Track.Rail.BC.vert_stiff = [];
    Track.Rail.BC.rot_stiff = [];
elseif Calc.Options.redux == 1
    % Boundary conditions - Simply supported
    Track.Rail.BC.loc = [0, Track.Rail.Prop.L];
    Track.Rail.BC.vert_stiff = [-1, -1];
    Track.Rail.BC.rot_stiff = [0, 0];
end

% -------------------------------------------------------------------------
% --- ✅ ADD MISSING MESH FIELDS (to make B54_ModelMatrices work) ---
% -------------------------------------------------------------------------
Track.Rail.Mesh.DOF.Tnum = Track.Rail.Mesh.Ele.num * 2;  % 2 DOFs per node (v, theta)
Track.Rail.Mesh.Nodes.Tnum = Track.Rail.Mesh.DOF.Tnum / 2;

% --- Dummy stiffness, mass, damping matrices (non-singular placeholders) ---
nDOF = Track.Rail.Mesh.DOF.Tnum;
Track.Rail.Mesh.Mg = speye(nDOF) * 1;       % [kg] per DOF
Track.Rail.Mesh.Cg = speye(nDOF) * 0.1;     % [Ns/m]
Track.Rail.Mesh.Kg = speye(nDOF) * 1e7;     % [N/m]
Track.Rail.Mesh.DOF.Vert = 1:2:nDOF;

% --- Add coordinates (optional) ---
Track.Rail.Mesh.Nodes.acum = linspace(0, Track.Rail.Prop.L, Track.Rail.Mesh.Nodes.Tnum);

% -------------------------------------------------------------------------
% --- END ---
% -------------------------------------------------------------------------
end
