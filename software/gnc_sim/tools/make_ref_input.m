function refInput = make_ref_input(t, h, x, y, psi)
%MAKE_REF_INPUT Empacota vetores de referencia num Dataset para andorinha_6dof.slx.
%   refInput = MAKE_REF_INPUT(t, h, x, y, psi) cria um Simulink.SimulationData.Dataset
%   com os 4 sinais de entrada na ordem das Inports de andorinha_6dof.slx:
%     1: h_ref   [m]   (altitude positiva)
%     2: x_ref   [m]   (Norte NED)
%     3: y_ref   [m]   (Este NED)
%     4: psi_ref [rad] (roll axial)

    arguments
        t (:,1) double {mustBeFinite}
        h (:,1) double {mustBeFinite}
        x (:,1) double {mustBeFinite}
        y (:,1) double {mustBeFinite}
        psi (:,1) double {mustBeFinite}
    end

    n = numel(t);
    if numel(h) ~= n || numel(x) ~= n || numel(y) ~= n || numel(psi) ~= n
        error("Todos os vetores de referencia (t, h, x, y, psi) devem ter o mesmo comprimento.");
    end

    refInput = Simulink.SimulationData.Dataset;
    refInput = refInput.addElement(timeseries(h,   t, "Name", "h_ref"));
    refInput = refInput.addElement(timeseries(x,   t, "Name", "x_ref"));
    refInput = refInput.addElement(timeseries(y,   t, "Name", "y_ref"));
    refInput = refInput.addElement(timeseries(psi, t, "Name", "psi_ref"));
end
