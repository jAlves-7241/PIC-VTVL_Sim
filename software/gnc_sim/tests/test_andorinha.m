classdef test_andorinha < matlab.unittest.TestCase
%TEST_ANDORINHA Suite de testes automatizados da arquitetura modular Andorinha VTVL.
%   Verifica:
%     1) Conectividade (0 linhas e 0 portas desligadas) em todos os modelos .slx
%     2) Ensaio completo de 4 fases (descolagem 3 pernas, rajada + CP, zigzag limpo e turbulento)
%     3) Robustez real (planta P perturbada vs. modelo nominal FSW.Nom fixo)
%     4) Compilacao isolada dos modulos da planta (actuators_propulsion, landing_gear, environment)

    methods (TestClassSetup)
        function setupEnvironment(testCase)
            thisDir = fileparts(mfilename("fullpath"));
            gncRoot = fileparts(thisDir);
            folders = [ ...
                fullfile(gncRoot, "data"), ...
                fullfile(gncRoot, "models"), ...
                fullfile(gncRoot, "models", "env"), ...
                fullfile(gncRoot, "models", "plant"), ...
                fullfile(gncRoot, "models", "sensors"), ...
                fullfile(gncRoot, "models", "fsw"), ...
                fullfile(gncRoot, "scenarios"), ...
                fullfile(gncRoot, "tools"), ...
                thisDir];
            for k = 1:numel(folders)
                if isfolder(folders(k))
                    addpath(folders(k));
                end
            end
            workDir = fullfile(gncRoot, "work");
            if isfolder(workDir)
                Simulink.fileGenControl("set", CacheFolder=workDir, CodeGenFolder=workDir);
            end
            testCase.verifyTrue(isfile(fullfile(gncRoot, "data", "andorinha_dict.sldd")));
        end
    end

    methods (Test)
        function testAllModelsConnectivity(testCase)
            % Garante 0 linhas desligadas e 0 portas desligadas em todos os 17 modelos .slx
            models = [ ...
                "andorinha_sim_top", ...
                "environment", ...
                "vehicle_plant", ...
                "actuators_propulsion", ...
                "aerodynamics", ...
                "landing_gear", ...
                "rigid_body_6dof", ...
                "sensors_suite", ...
                "sensor_imu", ...
                "sensor_mtf01p", ...
                "sensor_baro", ...
                "sensor_esc_telemetry", ...
                "fsw_gnc", ...
                "navigation", ...
                "guidance", ...
                "control", ...
                "mixer_tvc_roll"];

            for k = 1:numel(models)
                mdl = char(models(k));
                load_system(mdl);

                unconnLines = find_system(mdl, "FindAll", "on", ...
                    "MatchFilter", @Simulink.match.allVariants, ...
                    "LookUnderMasks", "all", "FollowLinks", "off", ...
                    "Type", "line", "Connected", "off");
                testCase.verifyEmpty(unconnLines, ...
                    sprintf("Modelo %s tem linhas desligadas.", mdl));

                allBlks = find_system(mdl, ...
                    "MatchFilter", @Simulink.match.allVariants, ...
                    "LookUnderMasks", "all", "FollowLinks", "off", ...
                    "Type", "block");
                unconnPorts = 0;
                for idx = 1:numel(allBlks)
                    blk = allBlks{idx};
                    parent = get_param(blk, "Parent");
                    % Blocos diretamente dentro de um Variant Subsystem ligam-se
                    % automaticamente por nome/indice sem linhas explicitas.
                    if ~isempty(parent) && ~strcmp(parent, mdl) && ...
                            strcmp(get_param(parent, "BlockType"), "SubSystem") && ...
                            strcmp(get_param(parent, "Variant"), "on")
                        continue;
                    end
                    ph = get_param(blk, "PortHandles");
                    for p = [ph.Inport, ph.Outport]
                        if get_param(p, "Line") == -1
                            unconnPorts = unconnPorts + 1;
                        end
                    end
                end
                testCase.verifyEqual(unconnPorts, 0, ...
                    sprintf("Modelo %s tem %d portas desligadas.", mdl, unconnPorts));
            end
        end

        function testUnifiedMissionNominal(testCase)
            % Ensaio completo de 4 fases (22.5 s) com semente deterministica
            [~, m] = run_flight_test(false, false, "mission", 42);

            testCase.verifyTrue(m.allFinite);
            % [0] Repouso nas 3 pernas
            testCase.verifyEqual(m.padTotalLegForceN, 1.20 * 9.80665, "AbsTol", 0.25);
            testCase.verifyGreaterThanOrEqual(m.minAltAglM, -0.02);
            % [1] Hover pos-descolagem
            testCase.verifyLessThan(m.hoverAltErrM, 0.05);
            % [2] Recuperacao pos-rajada
            testCase.verifyLessThan(m.gustRecovAltErrM, 0.05);
            testCase.verifyLessThan(m.gustRecovHorizErrM, 0.25);
            % [3] Zigzag limpo
            testCase.verifyLessThan(m.cleanTrackRmseM, 0.25);
            % [4] Zigzag com vento + recuperacao final
            testCase.verifyGreaterThan(m.maxWindSpeedMS, 2.5);
            testCase.verifyLessThan(m.pertTrackRmseM, 0.35);
            testCase.verifyLessThan(m.finalAltErrM, 0.05);
            testCase.verifyLessThan(m.finalHorizErrM, 0.25);
            % Limites fisicos de atitude e atuadores
            testCase.verifyLessThan(m.maxTiltDeg, 15.0);
            testCase.verifyLessThan(m.maxRollAxialDeg, 10.0);
            testCase.verifyLessThanOrEqual(m.maxTvcDeflDeg, 5.5);
            testCase.verifyLessThanOrEqual(m.maxRollVaneDeg, 20.5);
            testCase.verifyGreaterThanOrEqual(m.minThrustN, -1e-6);
            testCase.verifyLessThan(m.maxThrustN, 17.5);
        end

        function testPerturbedPlantRobustness(testCase)
            % Robustez real: planta P perturbada (+8% massa, CG -30 mm, excentricidade XY) vs FSW.Nom fixo
            [P, S, FSW, E, SimCfg] = init_andorinha();
            P.mass       = 1.30;
            P.weight     = P.mass * P.g;
            P.yCG        = P.yCG - 0.030;
            P.leverTVC   = P.yCG - P.yTVC;
            P.cgOffsetXY = [0.003; -0.002];
            P.footPosBody(3, :) = P.yCG;
            SimCfg.initPosNed   = [0.0; 0.0; -P.yCG];

            rs = RandStream("mt19937ar", "Seed", 42);
            E.windTurbSeed = randi(rs, [1000, 99999], 3, 1);

            refInput = build_flight_reference(SimCfg, P, FSW, "mission");
            [~, d] = run_sim(P, S, FSW, E, SimCfg, refInput, false);

            horizErr = hypot(d.Xe(1, :).' - d.xRef, d.Xe(2, :).' - d.yRef);
            altErr   = abs(d.altAgl - d.hAglRef);
            idxFinal = d.t >= (SimCfg.stopTime - 1.5);

            testCase.verifyTrue(d.allFinite);
            testCase.verifyGreaterThanOrEqual(min(d.altAgl), -0.025);
            testCase.verifyLessThan(max(altErr(idxFinal)), 0.10);
            testCase.verifyLessThan(max(horizErr(idxFinal)), 0.35);
            testCase.verifyLessThan(max(max(abs(d.eulerDeg(1:2, :)))), 16.0);
            testCase.verifyLessThan(max(d.tReal), 0.96 * P.thrustMax);
        end

        function testStandaloneModulesCompile(testCase)
            % Verifica que os submodelos da planta e sensores compilam isoladamente
            init_andorinha();
            standaloneMdls = [ ...
                "environment", "actuators_propulsion", "landing_gear", "vehicle_plant", ...
                "sensor_imu", "sensor_mtf01p", "sensor_baro", "sensor_esc_telemetry", "sensors_suite"];
            for k = 1:numel(standaloneMdls)
                mdl = char(standaloneMdls(k));
                load_system(mdl);
                feval(mdl, [], [], [], "compile");
                feval(mdl, [], [], [], "term");
                testCase.verifyTrue(true);
            end
        end

        function testAirDensityAndRollVaneDrag(testCase)
            % Verifica que a escala rho/rho_0 e a perda de thrust nas aletas de roll
            % produzem o comportamento fisico esperado em hover (T_cmd > T_real com rho < rho_0)
            [P, S, FSW, E, SimCfg] = init_andorinha();
            SimCfg.stopTime = 8.0;
            E.gustVecNed    = [0; 0; 0];
            E.windTurbStd   = [0; 0; 0];
            E.airDensity    = 1.10; % ~10% abaixo de rho_0 = 1.225 kg/m^3

            refInput = build_flight_reference(SimCfg, P, FSW, "hover");
            [~, d] = run_sim(P, S, FSW, E, SimCfg, refInput, false);

            idxHover = d.t >= 6.5;
            meanTreal = mean(d.tReal(idxHover));
            meanTcmd  = mean(d.tCmd(idxHover));
            meanDr    = mean(abs(deg2rad(d.deltasDeg(3, idxHover))));
            expectedRatio = (E.airDensity / P.airDensityRef) * ...
                (1 - P.rollVaneDrag0 - P.rollVaneDrag2 * sin(meanDr)^2);

            testCase.verifyTrue(d.allFinite);
            testCase.verifyLessThan(max(abs(d.altAgl(idxHover) - d.hAglRef(idxHover))), 0.10);
            testCase.verifyEqual(meanTreal / meanTcmd, expectedRatio, "RelTol", 0.02);
        end
    end
end
