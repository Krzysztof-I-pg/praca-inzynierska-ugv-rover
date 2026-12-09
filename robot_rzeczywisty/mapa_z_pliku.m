function [opis_mapy, plik, mapa_zajetosci] = mapa_z_pliku(plik)
% wczytuje i przycina mape zajetosci z pliku dla modelu nawigacji

% 1. wybor pliku
tu = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(plik)
    plik = '';
    for folder = unique({pwd, tu}, 'stable')
        d = dir(fullfile(folder{1}, 'mapa_terenu_*.mat'));
        if ~isempty(d)
            [~, o] = max([d.datenum]); plik = fullfile(folder{1}, d(o).name);
            break;
        end
    end
    if isempty(plik)
        error('Brak pliku mapy mapa_terenu_....mat w folderze %s (ani w %s) - skopiuj tam mape z eksploracji.', pwd, tu);
    end
end

% 2. wczytanie i sprawdzenie pliku
plik = char(plik);
if ~exist(plik, 'file') && exist(fullfile(tu, plik), 'file'), plik = fullfile(tu, plik); end
s = load(plik);
if ~isfield(s, 'L'), error('Plik %s nie zawiera mapy (brak zmiennej L).', plik); end

% 3. geometria mapy
n = size(s.L, 1);
rozdzielczosc = 0.05; if isfield(s, 'res'), rozdzielczosc = s.res; end
ox = -n * rozdzielczosc / 2; oy = -n * rozdzielczosc / 2;
if isfield(s, 'ox'), ox = s.ox; oy = s.oy; end

if isfield(s, 'bb')
    bb = s.bb;
else
    [wiersze_znane, kolumny_znane] = find(s.L ~= 0);
    bb = [min(wiersze_znane), max(wiersze_znane), min(kolumny_znane), max(kolumny_znane)];
end

% 4. przyciecie mapy do zbadanego obszaru z marginesem 20 komorek
m = 20;
i0 = max(1, bb(1) - m); i1 = min(size(s.L, 1), bb(2) + m);
j0 = max(1, bb(3) - m); j1 = min(size(s.L, 2), bb(4) + m);
mapa_zajetosci = double(s.L(i0:i1, j0:j1));

opis_mapy = struct();
opis_mapy.rozdzielczosc = rozdzielczosc;
opis_mapy.ox = ox + (j0 - 1) * rozdzielczosc; opis_mapy.oy = oy + (i0 - 1) * rozdzielczosc;
opis_mapy.ni = size(mapa_zajetosci, 1); opis_mapy.nj = size(mapa_zajetosci, 2);

[~, nazwa_pliku, rozszerzenie] = fileparts(plik);
fprintf('>>> Mapa: %s (%.1f x %.1f m, %d x %d komorek)\n', [nazwa_pliku, rozszerzenie], opis_mapy.nj * rozdzielczosc, opis_mapy.ni * rozdzielczosc, opis_mapy.ni, opis_mapy.nj);
end