function gncRoot = setup_paths()
%SETUP_PATHS Garante o path completo de gnc_sim e a pasta work/ de cache Simulink.
%   Fonte única de verdade para configuração de paths (evita duplicação entre
%   init_andorinha.m, run_sim.m, cenários e testes).

    toolsDir = fileparts(mfilename("fullpath"));
    gncRoot  = fileparts(toolsDir);

    folders = [ ...
        fullfile(gncRoot, "data"), ...
        fullfile(gncRoot, "models"), ...
        fullfile(gncRoot, "models", "env"), ...
        fullfile(gncRoot, "models", "plant"), ...
        fullfile(gncRoot, "models", "sensors"), ...
        fullfile(gncRoot, "models", "fsw"), ...
        fullfile(gncRoot, "scenarios"), ...
        fullfile(gncRoot, "tools"), ...
        fullfile(gncRoot, "tests")];

    currentPath = string(strsplit(path, pathsep));
    for k = 1:numel(folders)
        f = folders(k);
        if isfolder(f) && ~any(strcmpi(currentPath, f))
            addpath(f);
        end
    end

    workDir = fullfile(gncRoot, "work");
    if isfolder(workDir)
        cfg = Simulink.fileGenControl("getConfig");
        if ~strcmpi(string(cfg.CacheFolder), workDir) || ~strcmpi(string(cfg.CodeGenFolder), workDir)
            Simulink.fileGenControl("set", CacheFolder=workDir, CodeGenFolder=workDir);
        end
    end
end
