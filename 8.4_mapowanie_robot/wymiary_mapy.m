function [d, kat] = wymiary_mapy(plik, okna, plik_png)
% WYMIARY_MAPY  Odległości między ścianami na mapie zapisanej przez model mapowania.
%   Mapę obraca się o kąt (co 0,25 st. od -15 do 15 st.), przy którym komórki zajęte
%   układają się w najwyraźniejsze linie poziome i pionowe. Położenie ściany to mediana
%   położenia komórek zajętych w zadanym prostokącie obróconej mapy.
%   okna: tablica komórek {nazwa, os, [x0 x1 y0 y1] ściany 1, [x0 x1 y0 y1] ściany 2};
%   os = "x" dla ścian pionowych, "y" dla poziomych; d = położenie ściany 2 - ściany 1 [m].
%
%   pokój:  okna = {"A","y",[0.3 1.3 -1.0 -0.55],[0.3 1.3 0.9 1.4];
%                   "B","x",[1.5 2.1 2.9 3.7],[3.8 4.3 2.9 3.7];
%                   "C","y",[0.3 1.3 0.9 1.4],[1.9 3.3 4.0 4.6]};
%           wymiary_mapy("mapa_terenu_20261208_121624.mat", okna, "rys_test_mapa_pokoj.png")
%   korytarz i klatka schodowa (mapa z przejazdu 1 korytarza):
%           okna = {"D","y",[1.8 2.8 -1.7 -1.0],[1.8 2.8 6.6 7.3]};
%           wymiary_mapy("mapa_terenu_20261208_100629.mat", okna)

m = load(plik);
res = double(m.res);  ox = double(m.ox);  oy = double(m.oy);
[iy, ix] = find(m.L > 0.6);
X = ox + (ix - 0.5) * res;  Y = oy + (iy - 0.5) * res;

% kąt ścian: największa suma kwadratów histogramów współrzędnych po obrocie
krawedzie = -12:0.05:12;  najlepszy = -1;  kat = 0;
for a = -15:0.25:15
    t = deg2rad(a);
    xr = X * cos(t) + Y * sin(t);  yr = -X * sin(t) + Y * cos(t);
    s = sum(histcounts(xr, krawedzie).^2) + sum(histcounts(yr, krawedzie).^2);
    if s > najlepszy, najlepszy = s; kat = a; end
end
t = deg2rad(kat);
xr = X * cos(t) + Y * sin(t);  yr = -X * sin(t) + Y * cos(t);
fprintf("kąt obrotu mapy: %.2f st.\n", kat);

d = zeros(size(okna, 1), 1);  sciany = zeros(size(okna, 1), 2);
for k = 1:size(okna, 1)
    for w = 1:2
        o = okna{k, 2 + w};
        maska = xr > o(1) & xr < o(2) & yr > o(3) & yr < o(4);
        if okna{k, 2} == "x", sciany(k, w) = median(xr(maska)); else, sciany(k, w) = median(yr(maska)); end
    end
    d(k) = sciany(k, 2) - sciany(k, 1);
    fprintf("%s: %.2f m\n", okna{k, 1}, d(k));
end

if nargin < 3, return; end
% rysunek obróconej mapy z zaznaczonymi odległościami
obraz = ones(size(m.L));  obraz(m.L < -0.35) = 2;  obraz(m.L > 0.6) = 0;
xs = min(xr) - 0.3 : res / 4 : max(xr) + 0.3;  ys = min(yr) - 0.3 : res / 4 : max(yr) + 0.3;
[XR, YR] = meshgrid(xs, ys);
j = floor((XR * cos(t) - YR * sin(t) - ox) / res) + 1;  i = floor((XR * sin(t) + YR * cos(t) - oy) / res) + 1;
ok = i >= 1 & i <= size(m.L, 1) & j >= 1 & j <= size(m.L, 2);
R = ones(size(XR));  R(ok) = obraz(sub2ind(size(m.L), i(ok), j(ok)));
f = figure('Color', 'w');
imagesc(xs, ys, R, [0 2]);  colormap([0 0 0; 0.7 0.7 0.7; 1 1 1]);
set(gca, 'YDir', 'normal');  axis equal tight;  hold on;
for k = 1:size(okna, 1)
    o1 = okna{k, 3};  o2 = okna{k, 4};
    if okna{k, 2} == "x"
        yy = mean([max(o1(3), o2(3)), min(o1(4), o2(4))]);  p = [sciany(k, 1) yy; sciany(k, 2) yy];
    else
        xx = mean([max(o1(1), o2(1)), min(o1(2), o2(2))]);
        if o1(2) < o2(1) || o2(2) < o1(1), xx = (o1(2) + o2(1)) / 2; end
        p = [xx sciany(k, 1); xx sciany(k, 2)];
    end
    plot(p(:, 1), p(:, 2), 'r-', 'LineWidth', 1.8);  plot(p(:, 1), p(:, 2), 'r.', 'MarkerSize', 14);
    text(mean(p(:, 1)), mean(p(:, 2)), strrep(sprintf(" %s = %.2f m", okna{k, 1}, d(k)), ".", ","), 'Color', 'r', ...
        'FontWeight', 'bold', 'BackgroundColor', 'w');
end
plot(0, 0, 'b^', 'MarkerFaceColor', 'b');
xlabel(sprintf("x' [m] (mapa obrócona o %.1f st.)", kat));  ylabel("y' [m]");
exportgraphics(f, plik_png, 'Resolution', 200);
end
