function refInput = make_mission_ref(t, hAglRef, xRef, yRef, psiRef, P, options)
%MAKE_MISSION_REF Converte perfis (h_AGL, X, Y, psi) num Dataset MissionCmdBus.
%   Trata automaticamente da conversão AGL -> cota CG NED (z_ref = -(h_AGL + P.yCG)),
%   do feedforward de velocidade (gradient) e dos sinais lógicos de arming/lançamento.
%
%   Opções Name=Value:
%     ArmTime   (double)  : instante de arming e lançamento [s] (omissão = 0.0)
%     AbortCmd  (logical) : vetor lógico de abortagem (omissão = false)
%     GcsLinkOk (logical) : vetor lógico de estado do link GCS (omissão = true)
%     AccRefNed (N x 3)   : feedforward de aceleração em NED (omissão = zeros)

    arguments
        t (:,1) double {mustBeFinite}
        hAglRef (:,1) double {mustBeFinite}
        xRef (:,1) double {mustBeFinite}
        yRef (:,1) double {mustBeFinite}
        psiRef (:,1) double {mustBeFinite}
        P (1,1) struct
        options.ArmTime (1,1) double {mustBeFinite} = 0.0
        options.AbortCmd (:,1) logical = logical.empty(0, 1)
        options.GcsLinkOk (:,1) logical = logical.empty(0, 1)
        options.AccRefNed (:,3) double = double.empty(0, 3)
    end

    n  = numel(t);
    dt = t(2) - t(1);

    zCgRef    = -(hAglRef + P.yCG);
    posRefNed = [xRef, yRef, zCgRef];
    velRefNed = [gradient(xRef, dt), gradient(yRef, dt), gradient(zCgRef, dt)];

    if isempty(options.AccRefNed)
        accRefNed = zeros(n, 3);
    else
        accRefNed = options.AccRefNed;
    end

    armCmd    = (t >= options.ArmTime);
    launchCmd = (t >= options.ArmTime);

    if isempty(options.AbortCmd)
        abortCmd = false(n, 1);
    else
        abortCmd = options.AbortCmd;
    end

    if isempty(options.GcsLinkOk)
        gcsLinkOk = true(n, 1);
    else
        gcsLinkOk = options.GcsLinkOk;
    end

    refInput = make_ref_input(t, posRefNed, velRefNed, accRefNed, psiRef, ...
        armCmd, launchCmd, abortCmd, gcsLinkOk);
end
