function style_dashboard(fig, axesList, options)
%STYLE_DASHBOARD Dimensiona, aplica margem nos eixos e adapta temas Claro/Escuro.
%   STYLE_DASHBOARD(fig, axesList) garante que a janela cabe no ecra atual,
%   da folga vertical nos graficos (incluindo ylines) e adapta todas as cores
%   automaticamente entre modo Claro e modo Escuro do MATLAB.

    arguments
        fig (1,1) matlab.ui.Figure
        axesList (1,:) matlab.graphics.axis.Axes
        options.RefLines = gobjects(0)
        options.LimitLines = gobjects(0)
        options.ShadeRegions = gobjects(0)
        options.EqualAxes = gobjects(0)
        options.PadFrac (1,1) double {mustBeNonnegative} = 0.14
    end

    % 1. Dimensao e posicao adaptadas ao ecra atual (mantem barra de titulo visivel)
    screenSize = get(groot, "ScreenSize");
    figW = min(1120, max(480, round(0.80 * screenSize(3))));
    figH = min(680, max(360, round(0.72 * screenSize(4))));
    figLeft = max(20, round((screenSize(3) - figW) / 2));
    figBottom = max(55, round((screenSize(4) - figH - 80) / 2));
    set(fig, "Units", "pixels", "Position", [figLeft, figBottom, figW, figH]);
    movegui(fig, "onscreen");

    % 2. Folga nos limites dos eixos para nenhuma curva/yline ficar cortada
    for k = 1:numel(axesList)
        ax = axesList(k);
        if ismember(ax, options.EqualAxes)
            expand_xy_equal(ax, options.PadFrac);
        else
            expand_y_limits(ax, options.PadFrac);
        end
    end

    % 3. Tema Claro/Escuro (inicial + atualizacao automatica em tempo real)
    apply_theme(fig, axesList, options.RefLines, options.LimitLines, options.ShadeRegions);
    if isprop(fig, "ThemeChangedFcn")
        fig.ThemeChangedFcn = @(src, ~) apply_theme( ...
            src, axesList, options.RefLines, options.LimitLines, options.ShadeRegions);
    end
end

function theme = create_theme(mode)
    arguments
        mode string {mustBeMember(mode, ["light", "dark"])} = "light"
    end
    theme.plotColors = [ ...
        0.00, 0.45, 0.74; ... % Azul (serie principal)
        0.85, 0.33, 0.10; ... % Laranja
        0.00, 0.60, 0.38; ... % Verde
        0.49, 0.18, 0.56];    % Roxo
    theme.reference = [0.20, 0.20, 0.20];
    theme.limit = [0.80, 0.16, 0.16];
    theme.shadeFaces = [ ...
        0.92, 0.75, 0.12; ... % Ambar (rajada)
        0.35, 0.65, 0.85];    % Azul suave (vento aleatorio)
    theme.shadeAlpha = 0.16;

    if mode == "dark"
        theme.plotColors = fliplightness(theme.plotColors);
        theme.reference = fliplightness(theme.reference);
        theme.limit = fliplightness(theme.limit);
        theme.shadeAlpha = 0.20;
    end
end

function apply_theme(fig, axesList, refLines, limitLines, shadeRegions)
    mode = "light";
    if isprop(fig, "Theme") && ~isempty(fig.Theme)
        mode = string(fig.Theme.BaseColorStyle);
    end
    theme = create_theme(mode);

    for k = 1:numel(axesList)
        if isvalid(axesList(k))
            colororder(axesList(k), theme.plotColors);
        end
    end
    for k = 1:numel(refLines)
        if isvalid(refLines(k))
            refLines(k).Color = theme.reference;
        end
    end
    for k = 1:numel(limitLines)
        if isvalid(limitLines(k))
            limitLines(k).Color = theme.limit;
        end
    end
    nShades = size(theme.shadeFaces, 1);
    for k = 1:numel(shadeRegions)
        if isvalid(shadeRegions(k))
            shadeRegions(k).FaceColor = theme.shadeFaces(mod(k - 1, nShades) + 1, :);
            shadeRegions(k).FaceAlpha = theme.shadeAlpha;
        end
    end
end

function expand_y_limits(ax, padFrac)
    [yMin, yMax] = data_bounds(ax, "y");
    if isfinite(yMin) && isfinite(yMax)
        margin = compute_margin(yMin, yMax, padFrac);
        ylim(ax, [yMin - margin, yMax + margin]);
    end
end

function expand_xy_equal(ax, padFrac)
    [xMin, xMax] = data_bounds(ax, "x");
    [yMin, yMax] = data_bounds(ax, "y");
    if isfinite(xMin) && isfinite(xMax) && isfinite(yMin) && isfinite(yMax)
        axis(ax, "equal");
        mX = compute_margin(xMin, xMax, padFrac);
        mY = compute_margin(yMin, yMax, padFrac);
        xlim(ax, [xMin - mX, xMax + mX]);
        ylim(ax, [yMin - mY, yMax + mY]);
    end
end

function [lo, hi] = data_bounds(ax, axisName)
    lo = inf;
    hi = -inf;
    propName = upper(axisName) + "Data";
    children = allchild(ax);
    for k = 1:numel(children)
        obj = children(k);
        if isprop(obj, propName) && ~isempty(obj.(propName))
            vals = obj.(propName);
            vals = vals(isfinite(vals));
            if ~isempty(vals)
                lo = min(lo, min(vals));
                hi = max(hi, max(vals));
            end
        elseif isa(obj, "matlab.graphics.chart.decoration.ConstantLine") ...
                && obj.InterceptAxis == axisName
            val = obj.Value;
            if isfinite(val)
                lo = min(lo, val);
                hi = max(hi, val);
            end
        end
    end
end

function margin = compute_margin(lo, hi, padFrac)
    span = hi - lo;
    if span <= 0
        margin = max(0.5, 0.1 * abs(hi));
    else
        margin = padFrac * span;
    end
end
