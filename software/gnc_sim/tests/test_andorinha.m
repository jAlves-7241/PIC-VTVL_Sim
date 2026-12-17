classdef test_andorinha < matlab.unittest.TestCase
% Suite de testes automatizados.
%   Verifica:
%     1) Conectividade do modelo (blocos desligados)
%     2) Ensaio unificado de 4 fases (descolagem -> rajada + recuperacao ->
%        zigzag limpo -> zigzag com perturbacoes aleatorias + recuperacao)
%     3) Robustez real (planta P perturbada vs controlador C nominal fixo)
%     4) Recuperacao de inclinacao inicial + degrau lateral (X, Y)
%     5) Rotacao psi=90 deg em Posicao_XY + descida suave a partir do ar
%     6) Execucao direta ("Run" no Simulink) com refInput no Base Workspace

    methods (TestClassSetup)
        function addFolderToPath(testCase)
            thisDir = fileparts(mfilename("fullpath"));
            gncRoot = fileparts(thisDir);
            addpath(fullfile(gncRoot, "data"), fullfile(gncRoot, "models"), ...
                fullfile(gncRoot, "scenarios"), fullfile(gncRoot, "tools"), thisDir);
            workDir = fullfile(gncRoot, "work");
            if isfolder(workDir)
                Simulink.fileGenControl("set", CacheFolder=workDir, CodeGenFolder=workDir);
            end
            testCase.verifyTrue(isfile(fullfile(gncRoot, "data", "init_andorinha.m")));
        end
    end

    methods (Test)
        function testModelConnectivity(testCase)
            % Garante 0 linhas desligadas e 0 portas desligadas em andorinha_6dof.slx
            load_system("andorinha_6dof");

            unconnLines = find_system("andorinha_6dof", ...
                "FindAll", "on", "Type", "line", "Connected", "off");
            testCase.verifyEmpty(unconnLines);

            allBlks = find_system("andorinha_6dof", "Type", "block");
            unconnPorts = 0;
            for idx = 1:numel(allBlks)
                ph = get_param(allBlks{idx}, "PortHandles");
                for p = [ph.Inport, ph.Outport]
                    if get_param(p, "Line") == -1
                        unconnPorts = unconnPorts + 1;
                    end
                end
            end
            testCase.verifyEqual(unconnPorts, 0);
        end

        function testUnifiedFlightMissionNominal(testCase)
            % Ensaio completo de 4 fases (22 s) com semente deterministica
            [simOut, m] = run_flight_test(PlotResults=false, Enable3D=false, WindSeed=42);

            % Confirma out_ref (Outport 8) com a trajetoria externa injetada
            testCase.verifyGreaterThanOrEqual(simOut.yout.numElements, 8);
            refData = squeeze(simOut.yout{8}.Values.Data);
            if size(refData, 1) ~= 4, refData = refData.'; end
            testCase.verifyEqual(refData(2, 1), 0.0, "AbsTol", 1e-6);
            testCase.verifyEqual(refData(2, end), 1.2, "AbsTol", 1e-6);
            testCase.verifyGreaterThan(max(abs(refData(3, :))), 0.4);

            % Sanidade fisica e limites de atuadores
            testCase.verifyTrue(m.allFinite);
            testCase.verifyGreaterThanOrEqual(m.minAltM, -0.02);
            testCase.verifyGreaterThanOrEqual(m.minThrustN, -1e-6);
            testCase.verifyLessThan(m.maxThrustN, 0.95 * m.thrustMaxAvailN);
            testCase.verifyLessThan(m.maxTiltDeg, 12.0);
            testCase.verifyLessThan(m.maxRollAxialDeg, 3.0);
            testCase.verifyLessThanOrEqual(m.maxTvcDeflDeg, 5.05);
            testCase.verifyLessThanOrEqual(m.maxRollVaneDeg, 20.05);

            % [1] Hover pos-descolagem
            testCase.verifyLessThan(m.hoverAltErrM, 0.05);
            % [2] Rajada (ambos eixos TVC) + recuperacao
            testCase.verifyGreaterThan(m.maxPhiDeg, 0.5);
            testCase.verifyGreaterThan(m.maxThetaDeg, 0.5);
            testCase.verifyLessThan(m.gustRecovAltErrM, 0.05);
            testCase.verifyLessThan(m.gustRecovHorizErrM, 0.15);
            % [3] Zigzag limpo (sem perturbacoes)
            testCase.verifyLessThan(m.cleanMaxWindMS, 0.05);
            testCase.verifyLessThan(m.cleanTrackRmseM, 0.25);
            % [4] Zigzag perturbado + recuperacao final
            testCase.verifyGreaterThan(m.pertMaxWindMS, 1.5);
            testCase.verifyLessThan(m.pertTrackRmseM, 0.35);
            testCase.verifyLessThan(m.finalAltErrM, 0.10);
            testCase.verifyLessThan(m.finalHorizErrM, 0.30);
        end

        function testHeavyMassAndCgOffsetRobustness(testCase)
            % Robustez real na missao unificada: planta P perturbada vs controlador C fixo
            [Pheavy, ~, ~] = init_andorinha();
            Pheavy.mass = 1.30;
            Pheavy.weight = Pheavy.mass * Pheavy.g;
            Pheavy.yCG = Pheavy.yCG - 0.030;
            Pheavy.leverTVC = Pheavy.yCG - Pheavy.yTVC;
            Pheavy.cgOffsetXY = [0.003; -0.002];

            [~, m] = run_flight_test(PlotResults=false, Enable3D=false, ...
                WindSeed=42, VehicleParams=Pheavy);

            testCase.verifyTrue(m.allFinite);
            testCase.verifyGreaterThanOrEqual(m.minAltM, -0.02);
            testCase.verifyLessThan(m.maxThrustN, 0.95 * m.thrustMaxAvailN);
            testCase.verifyLessThan(m.hoverAltErrM, 0.10);
            testCase.verifyLessThan(m.cleanTrackRmseM, 0.30);
            testCase.verifyLessThan(m.pertTrackRmseM, 0.40);
            testCase.verifyLessThan(m.maxTiltDeg, 12.0);
            testCase.verifyLessThan(m.maxRollAxialDeg, 3.0);
            testCase.verifyLessThanOrEqual(m.maxTvcDeflDeg, 5.05);
            testCase.verifyLessThanOrEqual(m.maxRollVaneDeg, 20.05);
        end

        function testInitialTiltAndLateralStep(testCase)
            % Recuperacao de inclinacao inicial + seguimento de degrau lateral (X, Y)
            [~, ~, cfg] = init_andorinha();
            cfg.stopTime = 16.0;
            cfg.initEulerRad = deg2rad([5.0; -4.0; 0.0]);
            cfg.gustVecNed = [0.0; 0.0; 0.0];
            cfg.windTurbStd = [0.0; 0.0; 0.0];
            cfg.targetStepTime = 6.0;
            cfg.targetX = 0.8;
            cfg.targetY = -0.5;

            [~, m] = run_flight_test(PlotResults=false, Enable3D=false, ...
                Mode="hover", SimConfig=cfg);

            testCase.verifyTrue(m.allFinite);
            testCase.verifyLessThan(m.finalAltErrM, 0.05);
            testCase.verifyLessThan(m.finalHorizErrM, 0.15);
            testCase.verifyLessThan(m.maxTiltDeg, 12.0);
            testCase.verifyLessThanOrEqual(m.maxTvcDeflDeg, 5.05);
        end

        function testNonZeroHeadingAndMidAirDescent(testCase)
            % Valida rotacao psi=90 deg em Posicao_XY e descida suave a partir do ar (h0=4 m)
            [~, ~, cfg] = init_andorinha();
            cfg.stopTime = 16.0;
            cfg.initPosNed = [0.0; 0.0; -4.0];
            cfg.takeoffTime = 1.0;
            cfg.hoverAlt = 1.5;
            cfg.gustVecNed = [0.0; 0.0; 0.0];
            cfg.windTurbStd = [0.0; 0.0; 0.0];
            cfg.targetStepTime = 3.0;
            cfg.targetX = 0.8;
            cfg.targetY = -0.6;
            cfg.targetPsiRad = deg2rad(90.0);

            [~, m] = run_flight_test(PlotResults=false, Enable3D=false, ...
                Mode="hover", SimConfig=cfg);

            testCase.verifyTrue(m.allFinite);
            testCase.verifyGreaterThan(m.minAltM, 1.0);
            testCase.verifyLessThan(m.finalAltErrM, 0.05);
            testCase.verifyLessThan(m.finalHorizErrM, 0.15);
            testCase.verifyLessThan(m.maxTiltDeg, 12.0);
            testCase.verifyLessThanOrEqual(m.maxTvcDeflDeg, 5.05);
        end

        function testDirectSimRunUsesWorkspaceRefInput(testCase)
            % Garante que init_andorinha + botao "Run" no Simulink funciona via refInput
            [P, C, simCfg, refInput] = init_andorinha();
            assignin("base", "P", P);
            assignin("base", "C", C);
            assignin("base", "simCfg", simCfg);
            assignin("base", "refInput", refInput);

            simIn = Simulink.SimulationInput("andorinha_6dof");
            simIn = simIn.setBlockParameter("andorinha_6dof/Animacao_3D_6DoF", "u8", "off");
            simOut = sim(simIn);

            Xe = squeeze(simOut.yout{1}.Values.Data);
            if size(Xe, 1) ~= 3, Xe = Xe.'; end
            alt = -Xe(3, :);
            testCase.verifyEqual(alt(end), simCfg.hoverAlt, "AbsTol", 0.10);
        end
    end
end
