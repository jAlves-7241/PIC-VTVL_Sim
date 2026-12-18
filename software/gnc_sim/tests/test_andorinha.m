classdef test_andorinha < matlab.unittest.TestCase
%TEST_ANDORINHA Suíte de testes automatizados da arquitetura modular Andorinha VTVL.
%   Reutiliza diretamente os cenários em scenarios/ e o cálculo de KPIs em tools/,
%   sem duplicar configuração de parâmetros ou lógica de avaliação.
%
%   Testes incluídos:
%     1) Conectividade (0 linhas e 0 portas desligadas) em todos os 17 modelos .slx
%     2) Compilação isolada dos submodelos da planta e sensores
%     3) Cenário flight_test nominal (4 fases, 22.5 s, semente determinística)
%     4) Robustez real (planta P perturbada vs. modelo nominal FSW.Nom fixo)
%     5) Efeito físico de densidade do ar (rho/rho_0) e arrasto das aletas de roll
%     6) Cenário hover calmo com degrau lateral (X, Y) e rotação axial psi = 90 deg

    methods (TestClassSetup)
        function setupEnvironment(testCase)
            thisDir = fileparts(mfilename("fullpath"));
            gncRoot = fileparts(thisDir);
            addpath(fullfile(gncRoot, "tools"));
            setup_paths();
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
                    % automaticamente por nome/índice sem linhas explícitas.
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

        function testStandaloneModulesCompile(testCase)
            % Verifica que os submodelos da planta e sensores compilam isoladamente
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

        function testFlightTestNominal(testCase)
            % Ensaio completo de 4 fases (22.5 s) com semente determinística
            [~, m, ~, cfg] = run_scenario("flight_test", ...
                WindSeed=42, PlotResults=false, Enable3D=false, PrintKpis=false);

            testCase.verifyTrue(m.allFinite);
            % [0] Repouso nas 3 pernas
            testCase.verifyEqual(m.padTotalLegForceN, cfg.P.weight, "AbsTol", 0.25);
            testCase.verifyGreaterThanOrEqual(m.minAltAglM, -0.02);
            % [1] Hover pós-descolagem
            testCase.verifyLessThan(m.hoverAltErrM, 0.05);
            % [2] Recuperação pós-rajada
            testCase.verifyLessThan(m.gustRecovAltErrM, 0.05);
            testCase.verifyLessThan(m.gustRecovHorizErrM, 0.25);
            % [3] Zigzag limpo
            testCase.verifyLessThan(m.cleanTrackRmseM, 0.25);
            % [4] Zigzag com vento + recuperação final
            testCase.verifyGreaterThan(m.maxWindSpeedMS, 2.5);
            testCase.verifyLessThan(m.pertTrackRmseM, 0.35);
            testCase.verifyLessThan(m.finalAltErrM, 0.05);
            testCase.verifyLessThan(m.finalHorizErrM, 0.25);
            % Limites físicos de atitude e atuadores
            testCase.verifyLessThan(m.maxTiltDeg, 15.0);
            testCase.verifyLessThan(m.maxRollAxialDeg, 10.0);
            testCase.verifyLessThanOrEqual(m.maxTvcDeflDeg, 5.5);
            testCase.verifyLessThanOrEqual(m.maxRollVaneDeg, 20.5);
            testCase.verifyGreaterThanOrEqual(m.minThrustN, -1e-6);
            testCase.verifyLessThan(m.maxThrustN, 17.5);
        end

        function testPerturbedPlantRobustness(testCase)
            % Robustez real: planta P perturbada (+8% massa, CG -30 mm, excentricidade XY)
            % enquanto FSW.Nom permanece fixo no veículo nominal (garantido por load_defaults).
            P_nom = params_vehicle();
            vehPert = struct( ...
                "mass",       1.30, ...
                "yCG",        P_nom.yCG - 0.030, ...
                "cgOffsetXY", [0.003; -0.002]);

            [~, m, ~, cfg] = run_scenario("flight_test", ...
                WindSeed=42, VehicleOverrides=vehPert, ...
                PlotResults=false, Enable3D=false, PrintKpis=false);

            testCase.verifyTrue(m.allFinite);
            testCase.verifyEqual(cfg.FSW.Nom.mass, P_nom.mass, "AbsTol", 1e-12);
            testCase.verifyGreaterThanOrEqual(m.minAltAglM, -0.025);
            testCase.verifyLessThan(m.finalAltErrM, 0.10);
            testCase.verifyLessThan(m.finalHorizErrM, 0.35);
            testCase.verifyLessThan(m.maxTiltDeg, 16.0);
            testCase.verifyLessThan(m.maxThrustN, 0.96 * cfg.P.thrustMax);
        end

        function testAirDensityAndRollVaneDrag(testCase)
            % Verifica fisicamente a escala rho/rho_0 e a perda de impulsão nas aletas de roll
            % em hover calmo (sem precisar zerar vento manualmente — scenario_hover já é calmo).
            [~, m, d, cfg] = run_scenario("hover", ...
                HoverArgs=struct("StopTime", 8.0), ...
                EnvOverrides=struct("airDensity", 1.10), ...
                PlotResults=false, Enable3D=false, PrintKpis=false);

            idxHover = d.t >= 6.5;
            meanTreal = mean(d.tReal(idxHover));
            meanTcmd  = mean(d.tCmd(idxHover));
            meanDr    = mean(abs(deg2rad(d.deltasDeg(3, idxHover))));
            expectedRatio = (cfg.E.airDensity / cfg.P.airDensityRef) * ...
                (1 - cfg.P.rollVaneDrag0 - cfg.P.rollVaneDrag2 * sin(meanDr)^2);

            testCase.verifyTrue(m.allFinite);
            testCase.verifyLessThan(m.finalAltErrM, 0.10);
            testCase.verifyEqual(meanTreal / meanTcmd, expectedRatio, "RelTol", 0.02);
        end

        function testHoverLateralStepAndHeading(testCase)
            % Verifica seguimento calmo de degrau lateral (X, Y) com rotação axial psi = 90 deg
            [~, m, d] = run_scenario("hover", ...
                HoverArgs=struct( ...
                    "StopTime",       14.0, ...
                    "TargetStepTime", 4.0, ...
                    "TargetX",        0.8, ...
                    "TargetY",        -0.5, ...
                    "TargetPsiDeg",   90.0), ...
                PlotResults=false, Enable3D=false, PrintKpis=false);

            testCase.verifyTrue(m.allFinite);
            testCase.verifyLessThan(m.finalAltErrM, 0.08);
            testCase.verifyLessThan(m.finalHorizErrM, 0.15);
            testCase.verifyEqual(d.eulerDeg(3, end), 90.0, "AbsTol", 3.0);
            testCase.verifyLessThan(m.maxTiltDeg, 15.0);
        end
    end
end
