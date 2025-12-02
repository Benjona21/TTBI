function [Beam] = B03_BeamMatrices(Beam)
% Generates the FEM system matrices for the beam model

% *************************************************************************
% *** Script part of TTB-2D tool for Matlab environment.                ***
% *************************************************************************

% Initialize matrices
Beam.Mesh.Kg = sparse(Beam.Mesh.DOF.Tnum, Beam.Mesh.DOF.Tnum);
CMM = Beam.Mesh.Kg;

% Elemental matrices
B04_Beam_ele_M = @(r,A,L) double(r*A*L/420*[[156,22*L,54,-13*L];[22*L,4*L^2,13*L,-3*L^2];...
    [54,13*L,156,-22*L];[-13*L,-3*L^2,-22*L,4*L^2]]);
B05_Beam_ele_K = @(EI,L) double(EI/L^3*[[12,6*L,-12,6*L];[6*L,4*L^2,-6*L,2*L^2];...
    [-12,-6*L,12,-6*L];[6*L,2*L^2,-6*L,4*L^2]]);

% --- DIAG: sample element stiffness check ---
if isfield(Beam,'Mesh') && isfield(Beam.Mesh,'Ele') && Beam.Mesh.Ele.Tnum>=1
    L_sample = Beam.Mesh.Ele.a(1);
    if isfield(Beam.Prop,'E_n'), E_sample = Beam.Prop.E_n(1); else, E_sample = Beam.Prop.E; end
    if isfield(Beam.Prop,'I_n'), I_sample = Beam.Prop.I_n(1); else, I_sample = Beam.Prop.I; end
    EI_sample = E_sample * I_sample;
    Ke_sample = B05_Beam_ele_K(EI_sample, L_sample);
    fprintf('\n[Elem diag] L = %.3e m, EI = %.3e N*m^2\n', L_sample, EI_sample);
    fprintf('[Elem diag] Ke_sample abs max = %.3e\n', max(abs(Ke_sample),[],'all'));
end

% ---- Shape functions ----
Beam.Mesh.shape_fun = @(x,a) double([(a+2*x).*(a-x).^2./a.^3; x.*(a-x).^2./a.^2; x.^2.*(3*a-2*x)./a.^3; -x.^2.*(a-x)./a.^2]);
Beam.Mesh.shape_fun_p = @(x,a) double([-(6*x.*(a - x))./a.^3; 1 - (x.*(4*a - 3*x))./a.^2; (6*x).*(a-x)./a.^3; -(x.*(2*a - 3*x))./a.^2]);
Beam.Mesh.shape_fun_pp = @(x,a) double([(12*x)./a.^3 - 6./a.^2; (6*x)./a.^2 - 4./a; 6./a.^2 - (12*x)./a.^3; (6*x)./a.^2 - 2./a]);

% ---- Stiffness and Mass Assembly ----
for ele_num = 1:Beam.Mesh.Ele.Tnum
    Me = B04_Beam_ele_M(Beam.Prop.rho_n(ele_num), Beam.Prop.A_n(ele_num), Beam.Mesh.Ele.a(ele_num));
    Ke = B05_Beam_ele_K(Beam.Prop.E_n(ele_num)*Beam.Prop.I_n(ele_num), Beam.Mesh.Ele.a(ele_num));
    Beam.Mesh.Kg(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) = ...
        Beam.Mesh.Kg(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) + Ke;
    CMM(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) = ...
        CMM(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) + Me;
end

% --- DIAG: global stiffness summary (pre-BC) ---
fprintf('\n[Global diag] max abs entry in Kg = %.3e\n', full(max(abs(Beam.Mesh.Kg(:)))));
fprintf('[Global diag] max diag entry in Kg = %.3e\n', full(max(abs(diag(Beam.Mesh.Kg)))));

% ---- Optional additional masses ----
if isfield(Beam.Prop,'m2')
    for ele_num = [1, Beam.Mesh.Ele.Tnum]
        Me = B04_Beam_ele_M(Beam.Prop.m2/Beam.Mesh.Ele.a(ele_num), 1, Beam.Mesh.Ele.a(ele_num));
        CMM(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) = ...
            CMM(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) + Me;
    end
end

% ---- Mass matrix type ----
if Beam.Options.k_Mconsist ~= 1
    LMM = Beam.Mesh.Kg*0;
    for ele_num = 1:Beam.Mesh.Ele.Tnum
        Me = Beam.Prop.rho_n(ele_num)*Beam.Prop.A_n(ele_num)*Beam.Mesh.Ele.a(ele_num)*diag([1/2,0,1/2,0]);
        LMM(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) = ...
            LMM(Beam.Mesh.Ele.DOF(ele_num,:), Beam.Mesh.Ele.DOF(ele_num,:)) + Me;
    end
    Beam.Mesh.Mg = Beam.Options.k_Mconsist*CMM + (1-Beam.Options.k_Mconsist)*LMM;
else
    Beam.Mesh.Mg = CMM;
end

% ---- Apply boundary conditions ----
for i = 1:Beam.BC.num_DOF_with_values
    Beam.Mesh.Kg(Beam.BC.DOF_with_values(i), Beam.BC.DOF_with_values(i)) = ...
        Beam.Mesh.Kg(Beam.BC.DOF_with_values(i), Beam.BC.DOF_with_values(i)) + Beam.BC.DOF_stiff_values(i);
end

Beam.Mesh.Kg(Beam.BC.DOF_fixed,:) = 0;
Beam.Mesh.Kg(:,Beam.BC.DOF_fixed) = 0;
Beam.Mesh.Mg(Beam.BC.DOF_fixed,:) = 0;
Beam.Mesh.Mg(:,Beam.BC.DOF_fixed) = 0;
for i = 1:Beam.BC.num_DOF_fixed
    Beam.Mesh.Kg(Beam.BC.DOF_fixed(i), Beam.BC.DOF_fixed(i)) = Beam.BC.DOF_fixed_value;
    Beam.Mesh.Mg(Beam.BC.DOF_fixed(i), Beam.BC.DOF_fixed(i)) = Beam.BC.DOF_fixed_value;
end

end
