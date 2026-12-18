function refInput = make_ref_input(t, posRefNed, velRefNed, accRefNed, psiRef, armCmd, launchCmd, abortCmd, gcsLinkOk)
%MAKE_REF_INPUT Empacota trajetória e comandos do operador num Dataset MissionCmdBus.
%   Cria um Simulink.SimulationData.Dataset com 1 elemento ("mission_cmd")
%   compatível com o contrato MissionCmdBus da entrada de andorinha_sim_top.slx.
%
%   Entradas (N = length(t)):
%     t          (N x 1) : vetor de tempo [s]
%     posRefNed  (N x 3) : posição alvo do CG [x_N, y_E, z_D] em NED [m]
%     velRefNed  (N x 3) : feedforward de velocidade em NED [m/s]
%     accRefNed  (N x 3) : feedforward de aceleração em NED [m/s^2]
%     psiRef     (N x 1) : referência de roll axial [rad]
%     armCmd     (N x 1) : comando lógico de arming (opcional, omissão true)
%     launchCmd  (N x 1) : gatilho lógico de lançamento (opcional, omissão true)
%     abortCmd   (N x 1) : comando de abortagem de emergência (opcional, omissão false)
%     gcsLinkOk  (N x 1) : estado lógico da ligação GCS (opcional, omissão true)

    t = t(:);
    n = numel(t);

    if nargin < 6 || isempty(armCmd),    armCmd    = true(n, 1);  end
    if nargin < 7 || isempty(launchCmd), launchCmd = true(n, 1);  end
    if nargin < 8 || isempty(abortCmd),  abortCmd  = false(n, 1); end
    if nargin < 9 || isempty(gcsLinkOk), gcsLinkOk = true(n, 1);  end

    % Timeseries de Bus para vetores coluna [3 1] usa arrays [3 x 1 x N]
    pos3 = reshape(posRefNed.', 3, 1, n);
    vel3 = reshape(velRefNed.', 3, 1, n);
    acc3 = reshape(accRefNed.', 3, 1, n);

    s.arm_cmd     = timeseries(logical(armCmd(:)),    t, "Name", "arm_cmd");
    s.launch_cmd  = timeseries(logical(launchCmd(:)), t, "Name", "launch_cmd");
    s.abort_cmd   = timeseries(logical(abortCmd(:)),  t, "Name", "abort_cmd");
    s.gcs_link_ok = timeseries(logical(gcsLinkOk(:)), t, "Name", "gcs_link_ok");
    s.ext_pos_ref = timeseries(double(pos3),          t, "Name", "ext_pos_ref");
    s.ext_vel_ref = timeseries(double(vel3),          t, "Name", "ext_vel_ref");
    s.ext_acc_ref = timeseries(double(acc3),          t, "Name", "ext_acc_ref");
    s.ext_psi_ref = timeseries(double(psiRef(:)),     t, "Name", "ext_psi_ref");

    refInput = Simulink.SimulationData.Dataset;
    refInput = addElement(refInput, s, "mission_cmd");
end
