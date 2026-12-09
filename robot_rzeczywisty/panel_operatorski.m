function varargout = panel_operatorski(polecenie, varargin)
persistent stan_okna

switch polecenie
    case 'start'
        if ~isempty(stan_okna) && isfield(stan_okna, 'fig') && ishandle(stan_okna.fig), close(stan_okna.fig); end
        stan_okna = utworz_okno(varargin{1});
        varargout = {};

    case 'przyciski'
        przycisk = 0; nowy_cel = 0; cel = [0; 0];
        if ~isempty(stan_okna) && ishandle(stan_okna.fig)
            b = getappdata(stan_okna.fig, 'btn'); setappdata(stan_okna.fig, 'btn', '');
            k = find(strcmp(b, stan_okna.tagi));
            if ~isempty(k), przycisk = k; end

            kl = getappdata(stan_okna.fig, 'klik'); setappdata(stan_okna.fig, 'klik', zeros(0, 2));
            if ~isempty(kl) && stan_okna.stan_lokalizacji == 1
                nowy_cel = 1; cel = kl(end, :)';
            end
        end
        varargout = {przycisk, nowy_cel, cel};

    case 'rysuj'
        if isempty(stan_okna) || ~ishandle(stan_okna.fig), varargout = {}; return; end
        [tryb, stan_lokalizacji, x, pkt, sciezka, cel, mapa_zajetosci, v, w, przeszkoda, wynik, niepewnosc_xy] = varargin{:};
        stan_okna.stan_lokalizacji = stan_lokalizacji;

        % zapis mapy po zakonczeniu mapowania (tryb 6)
        if strcmp(stan_okna.typ, 'mapowanie') && tryb == 6 && ~stan_okna.zapisano
            stan_okna = zapisz_mape(stan_okna, mapa_zajetosci);
        end

        stan_okna = odswiez_okno(stan_okna, tryb, x, pkt, sciezka, cel, mapa_zajetosci, v, w, przeszkoda, wynik, niepewnosc_xy);
        varargout = {};
end
end

function stan_okna = utworz_okno(typ)
% tworzy glowne okno GUI: mapa, panele stanu/danych oraz przyciski
stan_okna.typ = typ; stan_okna.stan_lokalizacji = 0; stan_okna.zapisano = false; stan_okna.plik = '';
stan_okna.czas_rysowania = -inf; stan_okna.czas_mapy = -inf; stan_okna.slad = zeros(0, 2);

parametry = evalin('base', 'parametry');
stan_okna.parametry = parametry;

if strcmp(typ, 'mapowanie')
    rozmiar = parametry.rozmiar_mapy;
    stan_okna.mp = struct('rozdzielczosc', parametry.rozdzielczosc, 'ox', -rozmiar * parametry.rozdzielczosc / 2, 'oy', -rozmiar * parametry.rozdzielczosc / 2, 'ni', rozmiar, 'nj', rozmiar);
    nazwa = 'UGV Rover – tworzenie mapy';
    stan_okna.tagi = {'start', 'pauza', 'powrot', 'koniec'};
    napisy = {'START', 'PAUZA', 'Wróć na start', 'Zakończ i zapisz'};
    kolory = {[0.80, 0.93, 0.80], [0.98, 0.84, 0.84], [], []};
else
    stan_okna.mp = evalin('base', 'opis_mapy');
    nazwa = 'UGV Rover – jazda do celu';
    stan_okna.tagi = {'szukaj', 'jedz', 'stop', 'koniec'};
    napisy = {'Szukaj pozycji', 'Rozpocznij przejazd', 'STOP', 'Zakończ'};
    kolory = {[], [0.80, 0.93, 0.80], [0.98, 0.84, 0.84], []};
end

mp = stan_okna.mp;
stan_okna.fig = figure('Name', nazwa, 'NumberTitle', 'off', 'Position', [60, 60, 1200, 700], ...
                       'MenuBar', 'none', 'ToolBar', 'none');

% wykres mapy i elementow robota
stan_okna.ax = axes('Parent', stan_okna.fig, 'Position', [0.05, 0.19, 0.60, 0.72]); hold(stan_okna.ax, 'on'); box(stan_okna.ax, 'on');
stan_okna.uchwyt_mapy = imagesc(stan_okna.ax, mp.ox + ([1, mp.nj] - 0.5) * mp.rozdzielczosc, mp.oy + ([1, mp.ni] - 0.5) * mp.rozdzielczosc, 0.5 * ones(mp.ni, mp.nj));
set(stan_okna.uchwyt_mapy, 'HitTest', 'off');
colormap(stan_okna.ax, gray(256)); caxis(stan_okna.ax, [0, 1]); set(stan_okna.ax, 'YDir', 'normal');
axis(stan_okna.ax, 'equal'); grid(stan_okna.ax, 'on'); xlabel(stan_okna.ax, 'x [m]'); ylabel(stan_okna.ax, 'y [m]');

stan_okna.uchwyt_sladu = plot(stan_okna.ax, NaN, NaN, '-', 'Color', [0.30, 0.45, 0.90], 'LineWidth', 1);
stan_okna.uchwyt_trasy = plot(stan_okna.ax, NaN, NaN, '-', 'Color', [0.00, 0.60, 0.20], 'LineWidth', 2);
stan_okna.uchwyt_skanu = plot(stan_okna.ax, NaN, NaN, '.', 'Color', [0.90, 0.10, 0.10], 'MarkerSize', 5);
stan_okna.uchwyt_robota = plot(stan_okna.ax, NaN, NaN, '-', 'Color', [0.80, 0.00, 0.00], 'LineWidth', 2);
stan_okna.uchwyt_celu = plot(stan_okna.ax, NaN, NaN, 'o', 'Color', [0.00, 0.60, 0.20], 'MarkerSize', 10, 'LineWidth', 2);
for h = [stan_okna.uchwyt_sladu, stan_okna.uchwyt_trasy, stan_okna.uchwyt_skanu, stan_okna.uchwyt_robota, stan_okna.uchwyt_celu], set(h, 'HitTest', 'off'); end

legend(stan_okna.ax, [stan_okna.uchwyt_robota, stan_okna.uchwyt_skanu, stan_okna.uchwyt_trasy, stan_okna.uchwyt_sladu], {'robot', 'skan LiDAR', 'trasa A*', 'przejechana droga'}, ...
       'Location', 'northoutside', 'Orientation', 'horizontal', 'FontSize', 9);

% panele informacyjne po prawej
panel_stanu = uipanel(stan_okna.fig, 'Title', 'Stan', 'FontSize', 10, 'Position', [0.68, 0.80, 0.30, 0.16]);
stan_okna.uchwyt_tekstu = uicontrol(panel_stanu, 'Style', 'text', 'Units', 'normalized', 'Position', [0.03, 0.08, 0.94, 0.84], ...
                                    'FontSize', 12, 'FontWeight', 'bold', 'HorizontalAlignment', 'left', 'String', '');

panel_danych = uipanel(stan_okna.fig, 'Title', 'Dane', 'FontSize', 10, 'Position', [0.68, 0.55, 0.30, 0.23]);
stan_okna.uchwyt_danych = uicontrol(panel_danych, 'Style', 'text', 'Units', 'normalized', 'Position', [0.03, 0.05, 0.94, 0.90], ...
                                    'FontSize', 11, 'FontName', 'FixedWidth', 'HorizontalAlignment', 'left', 'String', '');

% przyciski sterujace na dole okna
for k = 1:4
    b = uicontrol(stan_okna.fig, 'Style', 'pushbutton', 'String', napisy{k}, 'Units', 'normalized', ...
                  'Position', [0.05 + 0.15 * (k - 1), 0.03, 0.14, 0.065], 'FontSize', 11, ...
                  'Callback', @(s, ~) setappdata(ancestor(s, 'figure'), 'btn', stan_okna.tagi{k}));
    if ~isempty(kolory{k}), set(b, 'BackgroundColor', kolory{k}, 'FontWeight', 'bold'); end
end

setappdata(stan_okna.fig, 'btn', ''); setappdata(stan_okna.fig, 'klik', zeros(0, 2));
set(stan_okna.fig, 'WindowButtonDownFcn', @(f, ~) obsluga_klikniecia(f, stan_okna.ax));

if strcmp(typ, 'nawigacja')
    set(stan_okna.uchwyt_mapy, 'CData', 1 ./ (1 + exp(evalin('base', 'mapa_zajetosci'))));
    set(stan_okna.ax, 'XLim', mp.ox + [0, mp.nj] * mp.rozdzielczosc, 'YLim', mp.oy + [0, mp.ni] * mp.rozdzielczosc);
end
drawnow;
end

function obsluga_klikniecia(fig, ax)
% zapisuje klikniety na mapie punkt jako cel jazdy
if ~strcmp(get(fig, 'SelectionType'), 'normal'), return; end
p = get(ax, 'CurrentPoint'); p = p(1, 1:2);
xl = get(ax, 'XLim'); yl = get(ax, 'YLim');
if p(1) < xl(1) || p(1) > xl(2) || p(2) < yl(1) || p(2) > yl(2), return; end
setappdata(fig, 'klik', [getappdata(fig, 'klik'); p]);
end

function stan_okna = odswiez_okno(stan_okna, tryb, x, pkt, sciezka, cel, mapa_zajetosci, v, w, przeszkoda, wynik, niepewnosc_xy)
% odswieza widok mapy, pozycje robota i dane (maks. 5 Hz)
t = now * 86400;
if isempty(stan_okna.slad) || hypot(x(1) - stan_okna.slad(end, 1), x(2) - stan_okna.slad(end, 2)) > 0.03
    stan_okna.slad(end + 1, :) = [x(1), x(2)];
end
if t - stan_okna.czas_rysowania < 0.2, return; end
stan_okna.czas_rysowania = t;

mp = stan_okna.mp; parametry = stan_okna.parametry;

% aktualizacja obrazu mapy co 1 s w trybie mapowania
if strcmp(stan_okna.typ, 'mapowanie') && t - stan_okna.czas_mapy >= 1.0
    stan_okna.czas_mapy = t;
    set(stan_okna.uchwyt_mapy, 'CData', 1 ./ (1 + exp(mapa_zajetosci)));
    w0 = find(any(mapa_zajetosci ~= 0, 2)); k0 = find(any(mapa_zajetosci ~= 0, 1));
    if ~isempty(w0)
        set(stan_okna.ax, 'XLim', mp.ox + ([k0(1) - 10, k0(end) + 10]) * mp.rozdzielczosc, 'YLim', mp.oy + ([w0(1) - 10, w0(end) + 10]) * mp.rozdzielczosc);
    end
end

% transformacja skanu i obrysu robota do ukladu mapy
c = cos(x(3)); s = sin(x(3));
if ~isempty(pkt)
    set(stan_okna.uchwyt_skanu, 'XData', x(1) + c * pkt(:, 1) - s * pkt(:, 2), 'YData', x(2) + s * pkt(:, 1) + c * pkt(:, 2));
else
    set(stan_okna.uchwyt_skanu, 'XData', NaN, 'YData', NaN);
end

a = parametry.dlugosc_robota / 2; b = parametry.szerokosc_robota / 2;
ox = [a, -a, -a, a, a, NaN, 0, a + 0.10]; oy = [b, b, -b, -b, b, NaN, 0, 0];
set(stan_okna.uchwyt_robota, 'XData', x(1) + c * ox - s * oy, 'YData', x(2) + s * ox + c * oy);
set(stan_okna.uchwyt_sladu, 'XData', stan_okna.slad(:, 1), 'YData', stan_okna.slad(:, 2));

if size(sciezka, 1) >= 1
    set(stan_okna.uchwyt_trasy, 'XData', sciezka(:, 1), 'YData', sciezka(:, 2));
    set(stan_okna.uchwyt_celu, 'XData', cel(1), 'YData', cel(2));
else
    set(stan_okna.uchwyt_trasy, 'XData', NaN, 'YData', NaN); set(stan_okna.uchwyt_celu, 'XData', NaN, 'YData', NaN);
end

[txt, kol] = tekst_stanu(stan_okna, tryb, przeszkoda);
set(stan_okna.uchwyt_tekstu, 'String', txt, 'BackgroundColor', kol);
set(get(stan_okna.uchwyt_tekstu, 'Parent'), 'BackgroundColor', kol);

set(stan_okna.uchwyt_danych, 'String', {sprintf('Pozycja:      x = %5.2f m   y = %5.2f m', x(1), x(2)), ...
                                        sprintf('Kurs:         %4.0f°', x(3) * 180 / pi), ...
                                        sprintf('Prędkość:     v = %4.2f m/s  ω = %5.2f rad/s', v, w), ...
                                        sprintf('Filtr Kalmana: σ = %.1f cm', 100 * niepewnosc_xy), ...
                                        sprintf('Dopasowanie:  %.2f', wynik)});
drawnow limitrate;
end

function [txt, kol] = tekst_stanu(stan_okna, tryb, przeszkoda)
% zwraca komunikat i kolor tla dla biezacego stanu automatu
zwykly = [1.00, 1.00, 1.00]; ruch = [0.85, 0.95, 0.85]; uwaga = [1.00, 0.95, 0.75]; blad = [1.00, 0.85, 0.85];
if strcmp(stan_okna.typ, 'mapowanie')
    t = {'Naciśnij START, aby rozpocząć mapowanie', 'Eksploracja – jadę do nieznanego miejsca', ...
         'Pauza – START, aby kontynuować', 'Skan nie pasuje do mapy – robot czeka', ...
         'Mapa gotowa – powrót na start', ['Koniec – mapa zapisana: ', stan_okna.plik]};
    k = {zwykly, ruch, uwaga, blad, ruch, zwykly};
else
    t = {'Szukam pozycji robota na mapie...', 'Pozycja znana – kliknij cel na mapie', ...
         'Trasa gotowa – naciśnij „Rozpocznij przejazd”', 'Jazda do celu', 'Cel osiągnięty – kliknij nowy cel'};
    k = {uwaga, zwykly, zwykly, ruch, zwykly};
end

txt = ''; kol = zwykly;
if tryb >= 1 && tryb <= numel(t), txt = t{tryb}; kol = k{tryb}; end
if przeszkoda > 0, txt = 'Przeszkoda na trasie – czekam, aż się zwolni'; kol = uwaga; end
end

function stan_okna = zapisz_mape(stan_okna, mapa_zajetosci)
% przycina mape do zbadanego obszaru i zapisuje do plikow .mat oraz .png
mp = stan_okna.mp; res = mp.rozdzielczosc; ox = mp.ox; oy = mp.oy; L = mapa_zajetosci; %#ok<NASGU>
w0 = find(any(mapa_zajetosci ~= 0, 2)); k0 = find(any(mapa_zajetosci ~= 0, 1));
if isempty(w0), stan_okna.zapisano = true; return; end

bb = [w0(1), w0(end), k0(1), k0(end)];
prob = 1 - 1 ./ (1 + exp(mapa_zajetosci(bb(1):bb(2), bb(3):bb(4))));
poczatek_xy = [ox + (bb(3) - 1) * res, oy + (bb(1) - 1) * res]; %#ok<NASGU>

stan_okna.plik = sprintf('mapa_terenu_%s.mat', datestr(now, 'yyyymmdd_HHMMSS'));
save(stan_okna.plik, 'L', 'res', 'ox', 'oy', 'bb', 'prob', 'poczatek_xy');
try
    imwrite(uint8(255 * (1 - flipud(prob))), strrep(stan_okna.plik, '.mat', '.png'));
catch
end

fprintf('>>> Zapisano mape: %s\n', fullfile(pwd, stan_okna.plik));
stan_okna.zapisano = true;
end