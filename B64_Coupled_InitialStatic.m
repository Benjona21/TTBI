function [Sol] = B64_Coupled_InitialStatic(Veh,Model,Calc,Track)
% B64_Coupled_InitialStatic
%
% Calculation of initial static deformation of vehicle and track.
% The coupled stiffness matrix is defined and solved for the external forces.
%
% Inputs:
%   Veh   - Vehicle structure
%   Model - Model structure
%   Calc  - Calculation structure
%   Track - Track structure
%
% Output:
%   Sol   - Solution structure with initial static deformations
%
% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *************************************************************************

% ---- Initialize variables ----
Coup.DOF.Tnum = Veh(end).global_ind(end) + Model.Mesh.DOF.Tnum;
Coup.Kg = sparse(Coup.DOF.Tnum,Coup.DOF.Tnum);
Coup.F  = zeros(Coup.DOF.Tnum,1);

% If not redux model
if Calc.Options.redux == 0

    % **** With VBI ***
    if Calc.Options.VBI == 1

        % Vehicles contributions
        for veh_num = 1:Veh(1).Tnum

            % Vehicle's diagonal block matrices
            Coup.Kg(Veh(veh_num).global_ind,Veh(veh_num).global_ind) = ...
                Veh(veh_num).SysM.K;

            % Loop over wheels
            for wheel = 1:Veh(veh_num).Wheels.num

                % Element to which each wheel belongs
                ele_num = Calc.Veh(veh_num).elexj(wheel,1);
                % Local coordinate of wheel inside element
                x = Calc.Veh(veh_num).xj(wheel,1);
                % Element length
                a = Track.Rail.Mesh.Ele.a(ele_num);
                % Shape functions at wheel position
                shape_fun_at_x = Track.Rail.Mesh.shape_fun(x,a);

                % Add primary suspension stiffness to Track
                eq_num = Veh(end).global_ind(end)+Track.Rail.Mesh.Ele.DOF(ele_num,:);
                NN = shape_fun_at_x*shape_fun_at_x';
                Coup.Kg(eq_num,eq_num) = Coup.Kg(eq_num,eq_num) + ...
                    NN*Veh(veh_num).Susp.Prim.k(wheel);

                % Off-diagonal block matrices
                N2w = Veh(veh_num).Wheels.N2w(wheel,:);
                OffDiagBlockMat = -(shape_fun_at_x*N2w)*Veh(veh_num).Susp.Prim.k(wheel);
                rows = Veh(veh_num).global_ind;
                cols = Veh(end).global_ind(end)+Track.Rail.Mesh.Ele.DOF(ele_num,:);
                Coup.Kg(rows,cols) = Coup.Kg(rows,cols) + OffDiagBlockMat';
                Coup.Kg(cols,rows) = Coup.Kg(cols,rows) + OffDiagBlockMat;

                % ✅ Apply static wheel load to beam DOFs
                wheel_force = Veh(veh_num).sta_loads(wheel);
                Coup.F(eq_num) = Coup.F(eq_num) + shape_fun_at_x * wheel_force;

            end % for wheel

            % Apply body and bogie self-weight to vehicle DOFs
            Coup.F(Veh(veh_num).global_ind) = Veh(veh_num).SysM.M * ...
                (Veh(veh_num).DOF.vert*Calc.Cte.grav);

        end % for veh_num

        % Track contribution
        Coup.Kg(Veh(end).global_ind(end)+1:end, Veh(end).global_ind(end)+1:end) = ...
            Coup.Kg(Veh(end).global_ind(end)+1:end, Veh(end).global_ind(end)+1:end) + ...
            Model.Mesh.Kg;

        % -------------------------------------------------------------
        % Add bridge self-weight as equivalent nodal forces
        % -------------------------------------------------------------
        g = Calc.Cte.grav;
        self_weight = Model.Prop.rho * g;   % N/m (uniform distributed load)
        nElem = length(Model.Mesh.Ele.a);

        for ele_num = 1:nElem
            a = Model.Mesh.Ele.a(ele_num);         % element length
            q = self_weight;                       % uniform load N/m

            % Equivalent nodal forces for uniform load on a beam element
            Fe = q * a / 2 * [1; a/6; 1; -a/6];    % [4x1]

            % Assemble into global force vector
            Coup.F(Model.Mesh.Ele.DOF(ele_num,:)) = ...
                Coup.F(Model.Mesh.Ele.DOF(ele_num,:)) + Fe;
        end

        % Boundary conditions
        Coup.BC.DOF_fixed = Veh(end).global_ind(end) + Model.BC.DOF_fixed;
        Coup.BC.num_DOF_fixed = length(Coup.BC.DOF_fixed);
        Coup.Kg(Coup.BC.DOF_fixed,:) = 0;
        Coup.Kg(:,Coup.BC.DOF_fixed) = 0;
        for i = 1:Coup.BC.num_DOF_fixed
            Coup.Kg(Coup.BC.DOF_fixed(i),Coup.BC.DOF_fixed(i)) = Model.BC.DOF_fixed_value;
        end
        Coup.F(Coup.BC.DOF_fixed) = 0;

    % **** Moving Force (no VBI) ****
    else
        for veh_num = 1:Veh(1).Tnum
            Coup.Kg(Veh(veh_num).global_ind,Veh(veh_num).global_ind) = Veh(veh_num).SysM.K;
            Coup.F(Veh(veh_num).global_ind) = Veh(veh_num).SysM.M * ...
                (Veh(veh_num).DOF.vert*Calc.Cte.grav);
        end
        Coup.Kg(Veh(end).global_ind(end)+1:end, Veh(end).global_ind(end)+1:end) = ...
            Model.Mesh.Kg;
    end

    % Coupled system static solution
    fprintf('\n--- Static analysis diagnostics ---\n');
    fprintf('Max stiffness entry in Kg = %.3e\n', full(max(max(Coup.Kg))));
    fprintf('Max load entry in F = %.3e\n', max(Coup.F));

    % ✅ Correct total load = vehicle weights + bridge self-weight
    veh_weight_sum = 0;
    for v = 1:Veh(1).Tnum
        veh_weight_sum = veh_weight_sum + ...
            sum([Veh(v).Body.m, Veh(v).Bogie.m, Veh(v).Wheels.m]) * Calc.Cte.grav;
    end
    bridge_weight = Model.Prop.rho * Calc.Cte.grav * Model.Prop.L;

    fprintf('Total vehicle weight = %.3e N\n', veh_weight_sum);
    fprintf('Bridge self-weight   = %.3e N\n', bridge_weight);
    fprintf('Sum of loads (corrected) = %.3e N\n', veh_weight_sum + bridge_weight);

    % Solve static system
    Coup.U0 = Coup.Kg \ Coup.F;

else
    % Redux model
    Coup.U0 = zeros(Coup.DOF.Tnum,1);
    for veh_num = 1:Veh(1).Tnum
        Coup.U0(Veh(veh_num).global_ind) = Veh(veh_num).U0;
    end
end

% Divide results into Sol.Veh and Sol.Model
for veh_num = 1:Veh(1).Tnum
    Sol.Veh(veh_num).U0 = Coup.U0(Veh(veh_num).global_ind);
    Sol.Veh(veh_num).V0 = Sol.Veh(veh_num).U0*0;
    Sol.Veh(veh_num).A0 = Sol.Veh(veh_num).U0*0;
end
Sol.Model.Nodal.U0 = Coup.U0(Veh(end).global_ind(end)+1:end);
Sol.Model.Nodal.V0 = Sol.Model.Nodal.U0*0;
Sol.Model.Nodal.A0 = Sol.Model.Nodal.U0*0;

% ----------------------------
% NEW: Assemble / store mass matrices
% ----------------------------
% Store bridge stiffness/mass into Model (so other functions can use Model.Kg / Model.Mg)
if isfield(Model,'Mesh') && isfield(Model.Mesh,'Kg')
    Model.Kg = Model.Mesh.Kg;
end

% If Model.Mesh.Mg already exists, use it. If not, assemble consistent beam mass.
if isfield(Model,'Mesh') && isfield(Model.Mesh,'Mg')
    Model.Mg = Model.Mesh.Mg;
else
    % Assemble consistent element mass matrix for each beam element (4x4 per elem)
    % Standard consistent mass for Euler-Bernoulli beam (2 nodes with w and theta):
    % Me = rho*A*a/420 * [156, 22a, 54, -13a; 22a, 4a^2, 13a, -3a^2; 54, 13a, 156, -22a; -13a, -3a^2, -22a, 4a^2]
    ne = length(Model.Mesh.Ele.a);
    ndof_total = Model.Mesh.DOF.Tnum;
    M_track = sparse(ndof_total, ndof_total);

    rhoA = Model.Prop.rho * Model.Prop.A; % mass per unit length
    for e = 1:ne
        a = Model.Mesh.Ele.a(e);
        Me = rhoA * a / 420 * [156, 22*a, 54, -13*a;
                                22*a, 4*a^2, 13*a, -3*a^2;
                                54, 13*a, 156, -22*a;
                                -13*a, -3*a^2, -22*a, 4*a^2];
        dofs = Model.Mesh.Ele.DOF(e,:);
        M_track(dofs,dofs) = M_track(dofs,dofs) + Me;
    end
    Model.Mesh.Mg = M_track;
    Model.Mg = M_track;
end

% Now assemble coupled mass matrix Coup.Mg
Coup.Mg = sparse(Coup.DOF.Tnum,Coup.DOF.Tnum);

% Place vehicle block masses
for veh_num = 1:Veh(1).Tnum
    indv = Veh(veh_num).global_ind;
    % SysM.M should be vehicle mass matrix
    if isfield(Veh(veh_num).SysM,'M') && ~isempty(Veh(veh_num).SysM.M)
        Coup.Mg(indv,indv) = Coup.Mg(indv,indv) + Veh(veh_num).SysM.M;
    else
        % fallback: diagonal mass from sum of masses on DOFs
        mdiag = sum([Veh(veh_num).Body.m, Veh(veh_num).Bogie.m, sum(Veh(veh_num).Wheels.m)]) / length(indv);
        Coup.Mg(indv,indv) = Coup.Mg(indv,indv) + speye(length(indv))*mdiag;
    end
end

% Place track mass matrix
track_dofs = (Veh(end).global_ind(end)+1:Coup.DOF.Tnum);
if ~isempty(track_dofs)
    if isfield(Model,'Mg')
        % Model.Mg corresponds to full track DOFs
        % Adjust if sizes differ
        if size(Model.Mg,1) == length(track_dofs)
            Coup.Mg(track_dofs,track_dofs) = Coup.Mg(track_dofs,track_dofs) + Model.Mg;
        elseif size(Model.Mesh.Mg,1) == length(track_dofs)
            Coup.Mg(track_dofs,track_dofs) = Coup.Mg(track_dofs,track_dofs) + Model.Mesh.Mg;
        else
            % If dimensions don't match, try to place at the tail
            nTrack = length(track_dofs);
            Mtmp = Model.Mesh.Mg;
            if size(Mtmp,1) == nTrack
                Coup.Mg(track_dofs,track_dofs) = Coup.Mg(track_dofs,track_dofs) + Mtmp;
            else
                % fallback: lumped mass
                total_track_mass = Model.Prop.rho * Model.Prop.A * Model.Prop.L;
                lump = total_track_mass / nTrack;
                Coup.Mg(track_dofs,track_dofs) = Coup.Mg(track_dofs,track_dofs) + speye(nTrack)*lump;
            end
        end
    else
        % fallback: lumped track mass
        nTrack = length(track_dofs);
        total_track_mass = Model.Prop.rho * Model.Prop.A * Model.Prop.L;
        lump = total_track_mass / nTrack;
        Coup.Mg(track_dofs,track_dofs) = Coup.Mg(track_dofs,track_dofs) + speye(nTrack)*lump;
    end
end

% -------------------------------------------------------------------------
% Export Model and Coup to base workspace so modal analysis can access them
% -------------------------------------------------------------------------
try
    assignin('base','Model',Model);
    assignin('base','Coup',Coup);
catch
    warning('Could not assign Model/Coup to base workspace. Modal analysis may require manual passing of variables.');
end

end
