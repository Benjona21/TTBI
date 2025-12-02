% ============================================================
% Bridge model definition (choose one scenario below)
% ============================================================

Beam.Prop.L = 103.5;          % Span [m]
Beam.Prop.E = 200e9;          % Young's modulus of steel [Pa]
Beam.Damping.per = 2.7;         % Structural damping [%]

% ----------------- Choose one stiffness scenario -----------------

% Flexible steel girder – large deflections (~100s mm)
%Beam.Prop.I = 0.1;           % Second moment of area [m^4]

% Medium girder (typical) – deflections ~10–100 mm
Beam.Prop.I = 4.1;            % Second moment of area [m^4]

% Stiff girder (e.g. concrete U-girder) – deflections <10 mm
%Beam.Prop.I = 2.0;           % Second moment of area [m^4]

% -----------------------------------------------------------------

% Mass per unit length (tuned for each case)
Beam.Prop.rho = 7900;        % [kg/m]

% Boundary conditions
Beam.BC.text = 'SP';          % Simply supported
%Beam.BC.text = 'FF';         % Fixed-fixed (optional)
g = 9.81;                        % gravity
Beam.Prop.A = 1;                 % area (already 1 in your code)
self_weight = Beam.Prop.rho * g; % N/m (per meter run of bridge)

fprintf('Bridge self-weight = %.3e N/m\n', self_weight);
