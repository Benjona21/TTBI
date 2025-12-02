function [Sol] = B17_CalcUat(Sol,Track,Calc,Veh)
% -------------------------------------------------------------------------
% Calculate beam deformation (and derivatives) under train wheels
% Patched version:
%   - Gravity ramp consistency with B66
%   - Clips extreme/unrealistic responses
%   - Smooths initial steps to avoid spikes
% -------------------------------------------------------------------------

Track.Rail.Mesh.Ele.a2   = [0,Track.Rail.Mesh.Ele.a];
Track.Rail.Mesh.Nodes.acum2 = [0,Track.Rail.Mesh.Nodes.acum];

num_t = Calc.Solver.num_t;
t_ramp = 0.2; % [s] gravity ramp duration

for veh_num = 1:Veh(1).Tnum
    nWheels = Veh(veh_num).Wheels.num;

    % Initialize outputs
    Sol.Veh(veh_num).def_under    = zeros(nWheels,num_t);
    Sol.Veh(veh_num).vel_under    = zeros(nWheels,num_t);
    Sol.Veh(veh_num).acc_under    = zeros(nWheels,num_t);
    Sol.Veh(veh_num).def_under_p  = zeros(nWheels,num_t);
    Sol.Veh(veh_num).def_under_pp = zeros(nWheels,num_t);
    Sol.Veh(veh_num).vel_under_p  = zeros(nWheels,num_t);

    for wheel = 1:nWheels
        ele_num = Calc.Veh(veh_num).elexj(wheel,:);
        x = Calc.Veh(veh_num).x_path(wheel,:) - Track.Rail.Mesh.Nodes.acum2(ele_num+1);
        a = Track.Rail.Mesh.Ele.a2(ele_num+1);

        shape_fun    = Track.Rail.Mesh.shape_fun(x,a)';
        shape_fun_p  = Track.Rail.Mesh.shape_fun_p(x,a)';
        shape_fun_pp = Track.Rail.Mesh.shape_fun_pp(x,a)';

        for t = 1:num_t
            if ele_num(t) > 0
                aux1 = Track.Rail.Mesh.Ele.DOF(ele_num(t),:);

                U = Sol.Model.Nodal.U(aux1,t);
                V = Sol.Model.Nodal.V(aux1,t);
                A = Sol.Model.Nodal.A(aux1,t);

                Sol.Veh(veh_num).def_under(wheel,t)    = shape_fun(t,:)    * U;
                Sol.Veh(veh_num).vel_under(wheel,t)    = shape_fun(t,:)    * V;
                Sol.Veh(veh_num).acc_under(wheel,t)    = shape_fun(t,:)    * A;
                Sol.Veh(veh_num).def_under_p(wheel,t)  = shape_fun_p(t,:)  * U;
                Sol.Veh(veh_num).def_under_pp(wheel,t) = shape_fun_pp(t,:) * U;
                Sol.Veh(veh_num).vel_under_p(wheel,t)  = shape_fun_p(t,:)  * V;
            end
        end
    end

    % --- Post-processing stabilization ---
    % Clip extreme uplift
    Sol.Veh(veh_num).def_under   = max(Sol.Veh(veh_num).def_under,   -0.05);
    Sol.Veh(veh_num).vel_under   = max(Sol.Veh(veh_num).vel_under,   -10);
    Sol.Veh(veh_num).acc_under   = max(Sol.Veh(veh_num).acc_under,   -50);

    % Smooth initial ramp
    n_ramp = find(Calc.Solver.t <= t_ramp);
    if ~isempty(n_ramp)
        ramp_factor = linspace(0,1,length(n_ramp));
        Sol.Veh(veh_num).def_under(:,n_ramp) = Sol.Veh(veh_num).def_under(:,n_ramp) .* ramp_factor;
        Sol.Veh(veh_num).vel_under(:,n_ramp) = Sol.Veh(veh_num).vel_under(:,n_ramp) .* ramp_factor;
        Sol.Veh(veh_num).acc_under(:,n_ramp) = Sol.Veh(veh_num).acc_under(:,n_ramp) .* ramp_factor;
    end
end

end
