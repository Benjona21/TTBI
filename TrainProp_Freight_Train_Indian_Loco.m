% ================================================================
% Vehicle 1 definition (Freight wagon with 3 wheels per bogie)
% ================================================================

Train.Veh(veh_num).Body.m  = 138000;                 % Main body mass [kg]
Train.Veh(veh_num).Body.I  = 673000;                 % Main body inertia [kg*m^2]
Train.Veh(veh_num).Body.L  = 12;                     % Distance between bogie centers [m]
Train.Veh(veh_num).Body.Le = [1,1]*(2.34+2.34);      % Front/rear overhang [m]

Train.Veh(veh_num).Bogie.num = 2;                    % Number of bogies (front + rear)
Train.Veh(veh_num).Bogie.m   = [1,1]*225;            % Bogie masses [kg]
Train.Veh(veh_num).Bogie.I   = [1,1]*312;            % Bogie inertia [kg*m^2]
Train.Veh(veh_num).Bogie.L   = [1,1]*3.7;            % Bogie length [m] (enough for 3 wheels)

% --- Wheels (3 per bogie, total 6) ---
Train.Veh(veh_num).Wheels.num = 6;                   
Train.Veh(veh_num).Wheels.m   = [600 600 600 600 600 600];   % Wheel masses [kg]

% --- Explicit wheel positions ---
% Place bogies at ±6 m (half of Body.L)
% Place 3 wheels per bogie, spaced at -1.85 m, 0 m, +1.85 m from bogie center
front_bogie_center = -Train.Veh(veh_num).Body.L/2;   % -6 m
rear_bogie_center  =  Train.Veh(veh_num).Body.L/2;   % +6 m

Train.Veh(veh_num).Wheels.Pos = [ ...
    front_bogie_center + [-1.85 0 1.85], ...
    rear_bogie_center  + [-1.85 0 1.85]];

% --- Suspension ---
Train.Veh(veh_num).Susp.Prim.k = [1,1,1,1,1,1]*1077e3*2;  % Primary stiffness [N/m]
Train.Veh(veh_num).Susp.Prim.c = [1,1,1,1,1,1]*82e3*2;    % Primary damping [Ns/m]

Train.Veh(veh_num).Susp.Sec.k  = [1,1]*1695e3*2;          % Secondary stiffness [N/m]
Train.Veh(veh_num).Susp.Sec.c  = [1,1]*118e3*2;           % Secondary damping [Ns/m]

% ================================================================
% End of Vehicle 1 definition
% ================================================================
