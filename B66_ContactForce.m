function [Sol] = B66_ContactForce(Sol,Track,Calc,Train)
% -------------------------------------------------------------------------
% Contact force calculation between train wheels and bridge/track
% Supports vehicles with different DOFs
% Patched version:
%   - Consistent with B17_CalcUat
%   - Gravity ramp applied to prevent false contact loss
%   - Clips extreme values
% -------------------------------------------------------------------------

num_t = Calc.Solver.num_t;
t_ramp = 0.2; % [s] gravity ramp duration
g_ramp = Calc.Cte.grav * min(1, Calc.Solver.t / t_ramp);

if Calc.Options.VBI == 1
    % Compute deformation under wheels
    [Sol] = B17_CalcUat(Sol,Track,Calc,Train.Veh);

    for veh_num = 1:Train.Veh(1).Tnum
        nDOF_U  = size(Sol.Veh(veh_num).U,1);
        nWheels = length(Train.Veh(veh_num).Wheels.m);

        % Resample x_path
        x_path_orig = Calc.Veh(veh_num).x_path(:);
        orig_t = linspace(0,1,length(x_path_orig));
        new_t  = linspace(0,1,num_t);
        x_path = interp1(orig_t,x_path_orig,new_t,'linear','extrap');
        x_path = x_path(:)';

        ind = (x_path >= 0);
        ind_matrix = repmat(ind,nDOF_U,1);

        % Align wheel inputs
        def_under    = Sol.Veh(veh_num).def_under;
        vel_under    = Sol.Veh(veh_num).vel_under;
        def_under_p  = Sol.Veh(veh_num).def_under_p;
        def_under_pp = Sol.Veh(veh_num).def_under_pp;
        vel_under_p  = Sol.Veh(veh_num).vel_under_p;

        % Clip extreme uplift
        def_under   = max(def_under,   -0.05);
        vel_under   = max(vel_under,   -10);
        def_under_p = max(def_under_p, -0.05);
        def_under_pp= max(def_under_pp,-0.05);
        vel_under_p = max(vel_under_p, -10);

        % Apply gravity ramp
        ramp_vec = g_ramp(:)';
        mass_mat = Train.Veh(veh_num).Wheels.m' .* ones(1,num_t);

        % Contact force
        Sol.Veh(veh_num).F_onBeam = ...
            ((Train.Veh(veh_num).Wheels.N2w * Sol.Veh(veh_num).U) - def_under - Calc.Veh(veh_num).h_path .* ind_matrix) ...
              .* (Train.Veh(veh_num).Susp.Prim.k' .* ones(1,num_t)) ...
          + ((Train.Veh(veh_num).Wheels.N2w * Sol.Veh(veh_num).V) - vel_under - def_under_p .* Train.vel - Calc.Veh(veh_num).hd_path .* ind_matrix) ...
              .* (Train.Veh(veh_num).Susp.Prim.c' .* ones(1,num_t)) ...
          - (def_under_pp .* (Train.vel.^2) + 2 .* vel_under_p .* Train.vel) ...
              .* mass_mat ...
          + mass_mat .* ramp_vec;

        % Diagnostics
        Sol.Veh(veh_num).F_onBeam_max = max(Sol.Veh(veh_num).F_onBeam(:));
        Sol.Veh(veh_num).F_onBeam_min = min(Sol.Veh(veh_num).F_onBeam(:));

        L1 = Calc.Profile.L_Approach + Calc.Position.x_0 * Calc.Options.redux_factor;
        L2 = L1 + Calc.Profile.L_bridge;
        ind_bridge = and(Calc.Veh(veh_num).x_path >= L1, Calc.Veh(veh_num).x_path <= L2);

        if any(ind_bridge)
            Sol.Veh(veh_num).F_onBridge_max = max(max(Sol.Veh(veh_num).F_onBeam(:,ind_bridge)));
            Sol.Veh(veh_num).F_onBridge_min = min(min(Sol.Veh(veh_num).F_onBeam(:,ind_bridge)));
            Sol.Veh(veh_num).contactLost = Sol.Veh(veh_num).F_onBridge_min < 0;
        else
            Sol.Veh(veh_num).contactLost = false;
        end

        disp(['[Diagnostics] Vehicle ',num2str(veh_num), ...
              ' | nDOF_U=',num2str(nDOF_U), ...
              ' | wheels=',num2str(nWheels), ...
              ' | F_onBeam size=',mat2str(size(Sol.Veh(veh_num).F_onBeam))]);
    end

else
    % Moving force case (VBI=0)
    for veh_num = 1:Train.Veh(1).Tnum
        nDOF_U  = size(Sol.Veh(veh_num).U,1);
        nWheels = length(Train.Veh(veh_num).Wheels.m);

        ones_1_x_num_t = ones(1,num_t);
        N2w = Train.Veh(veh_num).Wheels.N2w;

        Sol.Veh(veh_num).F_onBeam = ...
            (N2w * Sol.Veh(veh_num).U) .* (Train.Veh(veh_num).Susp.Prim.k' .* ones_1_x_num_t) ...
          + (N2w * Sol.Veh(veh_num).V) .* (Train.Veh(veh_num).Susp.Prim.c' .* ones_1_x_num_t) ...
          + (Train.Veh(veh_num).Wheels.m' .* ones_1_x_num_t) .* g_ramp;

        Sol.Veh(veh_num).F_onBeam_max = max(Sol.Veh(veh_num).F_onBeam(:));
        Sol.Veh(veh_num).F_onBeam_min = min(Sol.Veh(veh_num).F_onBeam(:));

        L1 = Calc.Profile.L_Approach;
        L2 = L1 + Calc.Profile.L_bridge;
        ind_bridge = and(Calc.Veh(veh_num).x_path >= L1, Calc.Veh(veh_num).x_path <= L2);
        Sol.Veh(veh_num).contactLost = max(max(Sol.Veh(veh_num).F_onBeam .* ind_bridge)) < 0;

        disp(['[Diagnostics] Vehicle ',num2str(veh_num), ...
              ' | nDOF_U=',num2str(nDOF_U), ...
              ' | wheels=',num2str(nWheels), ...
              ' | F_onBeam size=',mat2str(size(Sol.Veh(veh_num).F_onBeam))]);
    end
end

% Overall flag
if any([Sol.Veh(:).contactLost])
    Sol.contactLost = 1;
    disp('⚠️ Some wheels experienced contact loss');
else
    Sol.contactLost = 0;
end

end
