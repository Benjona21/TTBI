function [Veh] = B18_TrainVehEq(Veh)

% Generates the train vehicle equations for all the vehicles
% Supports both 4-wheel (4×4) and 6-wheel (6×6) vehicles
% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *************************************************************************

for veh_num = 1:Veh(1).Tnum

    % --- Basic parameters
    m   = Veh(veh_num).Body.m;
    I   = Veh(veh_num).Body.I;
    mB1 = Veh(veh_num).Bogie.m(1);
    mB2 = Veh(veh_num).Bogie.m(2);
    IB1 = Veh(veh_num).Bogie.I(1);
    IB2 = Veh(veh_num).Bogie.I(2);

    % Secondary suspension & geometry
    ks1 = Veh(veh_num).Susp.Sec.k(1);
    ks2 = Veh(veh_num).Susp.Sec.k(2);
    cs1 = Veh(veh_num).Susp.Sec.c(1);
    cs2 = Veh(veh_num).Susp.Sec.c(2);

    % Bogie geometry (front/back half-distances)
    dB1_F = Veh(veh_num).Bogie.L(1)/2;
    dB1_B = Veh(veh_num).Bogie.L(2)/2;
    dB2_F = Veh(veh_num).Bogie.L(1)/2;
    dB2_B = Veh(veh_num).Bogie.L(2)/2;

    % Optional center axle lever arms
    if isfield(Veh(veh_num).Bogie,'L_C')
        dB1_C = Veh(veh_num).Bogie.L_C(1);
        dB2_C = Veh(veh_num).Bogie.L_C(2);
    else
        dB1_C = 0;
        dB2_C = 0;
    end

    % Body geometry
    if isfield(Veh(veh_num).Body,'L_F') && ~isempty(Veh(veh_num).Body.L_F)
        d_F = Veh(veh_num).Body.L_F;
        d_B = Veh(veh_num).Body.L_B;
    else
        d_F = Veh(veh_num).Body.L/2;
        d_B = Veh(veh_num).Body.L/2;
    end

    nWheels = numel(Veh(veh_num).Wheels.m);

    % ==============================================================
    % --- CASE 1: 6-wheel vehicle (6×6 system)
    % ==============================================================
    if nWheels == 6
        k = Veh(veh_num).Susp.Prim.k(:).';
        c = Veh(veh_num).Susp.Prim.c(:).';

        if length(k) ~= 6 || length(c) ~= 6
            error('Veh(%d): 6-wheel vehicle must provide 6 primary k and c values', veh_num);
        end

        [k1,k2,k3,k4,k5,k6] = deal(k(1),k(2),k(3),k(4),k(5),k(6));
        [c1,c2,c3,c4,c5,c6] = deal(c(1),c(2),c(3),c(4),c(5),c(6));

        Veh(veh_num).Susp.Prim.k = [k1 k2 k3 k4 k5 k6];
        Veh(veh_num).Susp.Prim.c = [c1 c2 c3 c4 c5 c6];

        Veh(veh_num).SysM.M = ...
            [[   m,   0,   0,   0,   0,   0]; ...
             [   0, mB1,   0,   0,   0,   0]; ...
             [   0,   0, mB2,   0,   0,   0]; ...
             [   0,   0,   0,   I,   0,   0]; ...
             [   0,   0,   0,   0, IB1,   0]; ...
             [   0,   0,   0,   0,   0, IB2]];

        Veh(veh_num).SysM.C = ...
            [[cs1+cs2, -cs1, -cs2, cs1*d_F-cs2*d_B, 0, 0]; ...
             [-cs1, c1+c2+c3+cs1, 0, -cs1*d_F, c1*dB1_F - c2*dB1_B + c3*dB1_C, 0]; ...
             [-cs2, 0, c4+c5+c6+cs2, cs2*d_B, 0, c4*dB2_F - c5*dB2_B + c6*dB2_C]; ...
             [d_F*cs1-cs2*d_B, -d_F*cs1, cs2*d_B, cs1*d_F^2+cs2*d_B^2, 0, 0]; ...
             [0, dB1_F*c1 - dB1_B*c2 + dB1_C*c3, 0, 0, c1*dB1_F^2 + c2*dB1_B^2 + c3*dB1_C^2, 0]; ...
             [0, 0, dB2_F*c4 - dB2_B*c5 + dB2_C*c6, 0, 0, c4*dB2_F^2 + c5*dB2_B^2 + c6*dB2_C^2]];

        Veh(veh_num).SysM.K = ...
            [[ks1+ks2, -ks1, -ks2, d_F*ks1-d_B*ks2, 0, 0]; ...
             [-ks1, k1+k2+k3+ks1, 0, -d_F*ks1, dB1_F*k1 - dB1_B*k2 + dB1_C*k3, 0]; ...
             [-ks2, 0, k4+k5+k6+ks2, d_B*ks2, 0, dB2_F*k4 - dB2_B*k5 + dB2_C*k6]; ...
             [d_F*ks1-d_B*ks2, -d_F*ks1, d_B*ks2, d_F^2*ks1+d_B^2*ks2, 0, 0]; ...
             [0, dB1_F*k1 - dB1_B*k2 + dB1_C*k3, 0, 0, k1*dB1_F^2 + k2*dB1_B^2 + k3*dB1_C^2, 0]; ...
             [0, 0, dB2_F*k4 - dB2_B*k5 + dB2_C*k6, 0, 0, k4*dB2_F^2 + k5*dB2_B^2 + k6*dB2_C^2]];

        Veh(veh_num).Wheels.N2w = ...
            [0,1,0,0, dB1_F,0; ...
             0,1,0,0, dB1_C,0; ...
             0,1,0,0,-dB1_B,0; ...
             0,0,1,0, 0, dB2_F; ...
             0,0,1,0, 0, dB2_C; ...
             0,0,1,0, 0,-dB2_B];

        Veh(veh_num).ktn = Veh(veh_num).Susp.Prim.k(:);
        Veh(veh_num).ctn = Veh(veh_num).Susp.Prim.c(:);
        Veh(veh_num).mtn = Veh(veh_num).Wheels.m(:);

        Veh(veh_num).Tnum_DOF = 6;

    % ==============================================================
    % --- CASE 2: 4-wheel vehicle (4×4 system)
    % ==============================================================
    elseif nWheels == 4
        k = Veh(veh_num).Susp.Prim.k(:).';
        c = Veh(veh_num).Susp.Prim.c(:).';

        if length(k) ~= 4 || length(c) ~= 4
            error('Veh(%d): 4-wheel vehicle must provide 4 primary k and c values', veh_num);
        end

        [k1,k2,k3,k4] = deal(k(1),k(2),k(3),k(4));
        [c1,c2,c3,c4] = deal(c(1),c(2),c(3),c(4));

        Veh(veh_num).Susp.Prim.k = [k1 k2 k3 k4];
        Veh(veh_num).Susp.Prim.c = [c1 c2 c3 c4];

        Veh(veh_num).SysM.M = diag([m, mB1, mB2, I]);

        Veh(veh_num).SysM.C = ...
            [[cs1+cs2, -cs1, -cs2, cs1*d_F - cs2*d_B]; ...
             [-cs1, c1+c2+cs1, 0, -cs1*d_F]; ...
             [-cs2, 0, c3+c4+cs2, cs2*d_B]; ...
             [d_F*cs1-cs2*d_B, -d_F*cs1, cs2*d_B, cs1*d_F^2+cs2*d_B^2]];

        Veh(veh_num).SysM.K = ...
            [[ks1+ks2, -ks1, -ks2, d_F*ks1 - d_B*ks2]; ...
             [-ks1, k1+k2+ks1, 0, -d_F*ks1]; ...
             [-ks2, 0, k3+k4+ks2, d_B*ks2]; ...
             [d_F*ks1-d_B*ks2, -d_F*ks1, d_B*ks2, d_F^2*ks1+d_B^2*ks2]];

        % Correct wheel mapping including rotation lever arms
        Veh(veh_num).Wheels.N2w = [
            0, 1, 0,  dB1_F;   % bogie1 front
            0, 1, 0, -dB1_B;   % bogie1 back
            0, 0, 1,  dB2_F;   % bogie2 front
            0, 0, 1, -dB2_B    % bogie2 back
        ];

        Veh(veh_num).ktn = Veh(veh_num).Susp.Prim.k(:);
        Veh(veh_num).ctn = Veh(veh_num).Susp.Prim.c(:);
        Veh(veh_num).mtn = Veh(veh_num).Wheels.m(:);

        Veh(veh_num).Tnum_DOF = 4;

    else
        error('Veh(%d): unsupported number of wheels (%d)', veh_num, nWheels);
    end

    % --- Indices
    Veh(veh_num).local_ind = 1:Veh(veh_num).Tnum_DOF;
    if veh_num == 1
        Veh(veh_num).global_ind = Veh(veh_num).local_ind;
    else
        Veh(veh_num).global_ind = Veh(veh_num-1).global_ind(end) + Veh(veh_num).local_ind;
    end

    Veh(veh_num).DOF.vert = [ones(Veh(veh_num).Tnum_DOF-1,1);0];
    Veh(veh_num).DOF.rot  = [zeros(Veh(veh_num).Tnum_DOF-1,1);1];

end

end
