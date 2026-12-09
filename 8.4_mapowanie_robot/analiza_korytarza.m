function T = analiza_korytarza(pliki)
% ANALIZA_KORYTARZA  Szerokość i wygięcie korytarza na mapach z modelu mapowania.
%   T = analiza_korytarza(["mapa_terenu_20261208_100629.mat", "mapa_terenu_20261208_101716.mat"])
%   Dla każdej mapy: komórki ścian nad i pod punktem startu (y = 0) w każdej kolumnie mapy,
%   proste dopasowane do obu ścian, mediany położenia ścian w odcinkach co 1 m, szerokość
%   korytarza w odcinkach i odchylenie osi korytarza od prostej. Szum ściany: grubość ściany
%   w komórkach i odchylenie komórki ściany od mediany jej odcinka. Zapisuje rysunek każdej mapy.

if nargin < 1
    pliki = ["mapa_terenu_20261208_100629.mat", "mapa_terenu_20261208_101716.mat"];
end

PROG_ZAJETA = 0.6;      % prog_zajeta z modelu mapowania (log-odds)
PROG_WOLNA  = -0.35;    % prog_wolna z modelu mapowania (log-odds)
ZAKRES      = 2.0;      % [m] szukanie ściany w górę i w dół od y = 0
ODCINEK     = 1.0;      % [m] długość odcinka korytarza
MIN_PUNKTOW = 10;       % najmniej komórek ściany w odcinku (z 20 kolumn)

T = table();
for p = 1:numel(pliki)
    m = load(pliki(p));
    L = m.L;  res = double(m.res);  ox = double(m.ox);  oy = double(m.oy);
    zaj = L > PROG_ZAJETA;  wol = L < PROG_WOLNA;
    [ny, nx] = size(L);
    xs = ox + ((1:nx) - 0.5) * res;            % środki kolumn [m]
    ys = oy + ((1:ny) - 0.5) * res;            % środki wierszy [m]
    r0 = floor((0 - oy) / res) + 1;            % wiersz punktu startu
    n  = round(ZAKRES / res);

    % najbliższa komórka zajęta nad i pod y = 0 w każdej kolumnie z wolnymi komórkami
    % oraz grubość ściany: liczba kolejnych komórek zajętych od tej komórki na zewnątrz korytarza
    xg = []; yg = []; tg = []; xd = []; yd = []; td = [];
    for c = 1:nx
        if ~any(wol(:, c)), continue; end
        k = find(zaj(r0:r0+n, c), 1);
        if ~isempty(k)
            r = r0 + k - 1;  t = 0;
            while r + t <= ny && zaj(r + t, c), t = t + 1; end
            xg(end+1) = xs(c); yg(end+1) = ys(r); tg(end+1) = t; %#ok<AGROW>
        end
        k = find(zaj(r0:-1:r0-n, c), 1);
        if ~isempty(k)
            r = r0 - k + 1;  t = 0;
            while r - t >= 1 && zaj(r - t, c), t = t + 1; end
            xd(end+1) = xs(c); yd(end+1) = ys(r); td(end+1) = t; %#ok<AGROW>
        end
    end
    [ag, bg] = prosta(xg, yg);
    [ad, bd] = prosta(xd, yd);

    % mediany ścian w odcinkach co 1 m
    X = []; C = []; S = [];
    for x0 = ox : ODCINEK : (ox + nx*res - ODCINEK)
        sg = xg >= x0 & xg < x0 + ODCINEK & abs(yg - (ag*xg + bg)) < 0.6;
        sd = xd >= x0 & xd < x0 + ODCINEK & abs(yd - (ad*xd + bd)) < 0.6;
        if nnz(sg) >= MIN_PUNKTOW && nnz(sd) >= MIN_PUNKTOW
            g = median(yg(sg));  d = median(yd(sd));
            X(end+1) = x0 + ODCINEK/2;  C(end+1) = (g + d) / 2;  S(end+1) = g - d; %#ok<AGROW>
        end
    end
    wsp = polyfit(X, C, 1);
    odch = (C - polyval(wsp, X)) * 100;        % [cm]

    % szum ściany: odchylenie komórki ściany od mediany jej odcinka i grubość ściany
    rozrzut = [];  grubosc = [];
    for sciana = 1:2
        if sciana == 1, xw = xg; yw = yg; tw = tg; a = ag; b = bg;
        else,           xw = xd; yw = yd; tw = td; a = ad; b = bd; end
        for x0 = ox : ODCINEK : (ox + nx*res - ODCINEK)
            s = xw >= x0 & xw < x0 + ODCINEK & abs(yw - (a*xw + b)) < 0.6;
            if nnz(s) >= MIN_PUNKTOW
                rozrzut = [rozrzut, abs(yw(s) - median(yw(s)))]; %#ok<AGROW>
                grubosc = [grubosc, tw(s)];                      %#ok<AGROW>
            end
        end
    end
    r90 = kwantyl(rozrzut * 100, 0.9);  g90 = kwantyl(grubosc, 0.9);
    udzial = 100 * mean(rozrzut <= res + 1e-9);

    [~, nazwa] = fileparts(pliki(p));
    fprintf("%s: odcinków %d, x od %.0f do %.0f m\n", nazwa, numel(X), min(X) - ODCINEK/2, max(X) + ODCINEK/2);
    fprintf("  szerokość: mediana %.2f m, od %.2f do %.2f m\n", median(S), min(S), max(S));
    fprintf("  odchylenie osi od prostej: od %.1f do %.1f cm\n", min(odch), max(odch));
    fprintf("  ściany: %d komórek; odchylenie od mediany odcinka: 90%% do %.1f cm, %.0f%% do 1 komórki\n", ...
        numel(rozrzut), r90, udzial);
    fprintf("  grubość ściany [komórki]: mediana %.0f, 90%% do %.0f, największa %.0f\n", ...
        median(grubosc), g90, max(grubosc));
    T = [T; table(string(nazwa), numel(X), median(S), min(S), max(S), min(odch), max(odch), ...
        median(grubosc), g90, r90, udzial, ...
        'VariableNames', ["mapa" "odcinki" "szer_mediana_m" "szer_min_m" "szer_max_m" "os_min_cm" "os_max_cm" ...
        "grubosc_mediana" "grubosc_p90" "rozrzut_p90_cm" "udzial_1_komorka_proc"])]; %#ok<AGROW>

    % rysunek: mapa (zajęte czarne, nieznane szare, wolne białe), środki osi i prosta osi
    obraz = ones(ny, nx);  obraz(wol) = 2;  obraz(zaj) = 0;
    b = double(m.bb);
    f = figure('Color', 'w');
    imagesc(xs(b(3):b(4)), ys(b(1):b(2)), obraz(b(1):b(2), b(3):b(4)), [0 2]);
    colormap([0 0 0; 0.6 0.6 0.6; 1 1 1]);
    set(gca, 'YDir', 'normal');  axis equal tight;  hold on;
    xx = [min(X) - ODCINEK/2, max(X) + ODCINEK/2];
    h1 = plot(X, C, 'r.', 'MarkerSize', 12);
    h2 = plot(xx, polyval(wsp, xx), 'r--', 'LineWidth', 1.2);
    h3 = plot(0, 0, 'b^', 'MarkerFaceColor', 'b');
    legend([h1 h2 h3], ["środek korytarza w odcinku 1 m", "prosta dopasowana do środków", "start"], ...
        'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off');
    xlabel('x [m]');  ylabel('y [m]');
    exportgraphics(f, "rys_" + nazwa + ".png", 'Resolution', 200);
end
end

function q = kwantyl(v, p)
% kwantyl rzędu p: element posortowanego wektora o numerze ceil(p*n)
v = sort(v(:));
q = v(max(1, ceil(p * numel(v))));
end

function [a, b] = prosta(x, y)
% prosta y = a*x + b dopasowana metodą najmniejszych kwadratów z odrzucaniem punktów
% coraz bliżej prostej (komórki drzwi, wnęk i pomieszczeń obok korytarza)
w = true(size(x));
for prog = [1.0 0.5 0.25 0.10 0.10 0.10]
    q = polyfit(x(w), y(w), 1);
    w = abs(y - polyval(q, x)) < prog;
end
q = polyfit(x(w), y(w), 1);
a = q(1);  b = q(2);
end
