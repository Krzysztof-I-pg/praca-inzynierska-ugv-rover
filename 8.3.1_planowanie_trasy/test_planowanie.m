function wyniki = test_planowanie(promienie)
% Test planowania trasy bez symulatora: A* (plannerAStarGrid) i wygładzanie LoS
% takie jak w planowanie_trasy.m, dla stałych punktów startu i celu.
% promienie - promienie inflacji przeszkód [m], domyślnie [0.2 0]
% Trasa przypadku 1 z pierwszym promieniem trafia do przestrzeni roboczej
% (pathForRobot, punkt_startowy, map) jako trasa testu Pure Pursuit.
if nargin < 1, promienie = [0.2 0]; end

ROZDZIELCZOSC = 100;   % [px/m], test.png -> 5,26 x 4,27 m
% mapa, start [x y] [m], cel [x y] [m]
przypadki = {
    "test.png", [0.4 0.4], [4.9 3.9]
    "test.png", [0.4 3.9], [4.9 0.4]
    "mapa.png", [0.6 2.0], [3.4 2.0]
};

wyniki = table();
sciezki = cell(0, 4);
for r = promienie
    for k = 1:size(przypadki, 1)
        plik = przypadki{k,1}; start = przypadki{k,2}; cel = przypadki{k,3};
        bw = rgb2gray(imread(plik)) < 200;
        mapa0 = binaryOccupancyMap(bw, ROZDZIELCZOSC);   % przeszkody bez inflacji
        mapa = binaryOccupancyMap(bw, ROZDZIELCZOSC);
        if r > 0, inflate(mapa, r); end

        planer = plannerAStarGrid(mapa);
        tic;
        sciezka_siatka = plan(planer, world2grid(mapa, start), world2grid(mapa, cel));
        czas_astar = toc;
        sciezka_astar = grid2world(mapa, sciezka_siatka);
        tic;
        sciezka_los = wygladz_los(mapa, sciezka_astar);
        czas_los = toc;

        [dl_a, zm_a] = miary(sciezka_astar);
        [dl_l, zm_l] = miary(sciezka_los);
        wiersz = table(k, plik, r, ...
            size(sciezka_astar,1), dl_a, zm_a, odstep(mapa0, zageszczenie(sciezka_astar)), 1000*czas_astar, ...
            size(sciezka_los,1),   dl_l, zm_l, odstep(mapa0, zageszczenie(sciezka_los)),   1000*czas_los, ...
            'VariableNames', ["przypadek" "mapa" "inflacja_m" ...
            "astar_pkt" "astar_dl_m" "astar_zmiana_st" "astar_odstep_m" "astar_czas_ms" ...
            "los_pkt" "los_dl_m" "los_zmiana_st" "los_odstep_m" "los_czas_ms"]);
        wyniki = [wyniki; wiersz]; %#ok<AGROW>
        sciezki(end+1,:) = {k, r, sciezka_astar, sciezka_los}; %#ok<AGROW>

        figure;
        show(mapa); hold on;
        h1 = plot(sciezka_astar(:,1), sciezka_astar(:,2), 'r--', 'LineWidth', 1.5);
        h2 = plot(sciezka_los(:,1), sciezka_los(:,2), 'b-o', 'LineWidth', 2, 'MarkerSize', 4, 'MarkerFaceColor', 'b');
        h3 = plot(start(1), start(2), 'go', 'LineWidth', 3, 'MarkerSize', 10);
        h4 = plot(cel(1), cel(2), 'rx', 'LineWidth', 3, 'MarkerSize', 10);
        legend([h1 h2 h3 h4], {'A*', 'LoS', 'start', 'cel'}, 'Location', 'bestoutside');
        title(sprintf("%s, przypadek %d, inflacja %.1f m", plik, k, r));
        hold off;
        exportgraphics(gcf, sprintf("test_planowanie_%d_r%02d.png", k, round(100*r)));

        if r == promienie(1) && k == 1
            assignin('base', 'pathForRobot', sciezka_los - sciezka_los(1,:));
            assignin('base', 'punkt_startowy', sciezka_los(1,:));
            assignin('base', 'map', mapa0);
        end
    end
end

disp(wyniki);
save("test_planowanie_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".mat", "wyniki", "sciezki");
fprintf("Trasa przypadku 1 (inflacja %.1f m) jest w przestrzeni roboczej jako pathForRobot.\n", promienie(1));
end

function wygladzona = wygladz_los(mapa, sciezka)
% wygładzanie LoS jak w planowanie_trasy.m
wygladzona = sciezka(1,:);
i = 1;
while i < size(sciezka, 1)
    ostatni = i + 1;
    for j = i+2 : size(sciezka, 1)
        p1 = sciezka(i,:); p2 = sciezka(j,:);
        n = max(ceil(norm(p2 - p1) * mapa.Resolution * 2), 5);
        punkty = [linspace(p1(1), p2(1), n)', linspace(p1(2), p2(2), n)'];
        if any(checkOccupancy(mapa, punkty) == 1)
            break;
        end
        ostatni = j;
    end
    wygladzona = [wygladzona; sciezka(ostatni,:)]; %#ok<AGROW>
    i = ostatni;
end
end

function [dlugosc, zmiana_st] = miary(p)
% długość trasy i suma bezwzględnych zmian kierunku między odcinkami
d = diff(p);
dlugosc = sum(vecnorm(d, 2, 2));
kurs = atan2(d(:,2), d(:,1));
dk = atan2(sin(diff(kurs)), cos(diff(kurs)));
zmiana_st = sum(abs(dk)) * 180/pi;
end

function g = zageszczenie(p)
% punkty co 1 cm wzdłuż trasy (jak w wizualizacja.m)
g = p(1,:);
for i = 1:size(p,1)-1
    n = max(2, ceil(norm(p(i+1,:) - p(i,:)) / 0.01));
    g = [g; linspace(p(i,1), p(i+1,1), n)', linspace(p(i,2), p(i+1,2), n)']; %#ok<AGROW>
end
end

function d_min = odstep(mapa0, punkty)
% najmniejsza odległość punktów od środka zajętej komórki mapy bez inflacji
[w, k] = find(getOccupancy(mapa0));
przeszkody = grid2world(mapa0, [w k]);
d_min = inf;
for i = 1:size(punkty, 1)
    d_min = min(d_min, min(vecnorm(przeszkody - punkty(i,:), 2, 2)));
end
end
