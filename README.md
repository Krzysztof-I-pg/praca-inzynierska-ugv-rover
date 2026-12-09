# Mapowanie i nawigacja robota Waveshare UGV Rover w MATLAB/Simulink i ROS 2

Modele Simulinka, skrypty MATLAB-a, model robota w formacie URDF i wyniki testów
do pracy inżynierskiej wykonanej na Politechnice Gdańskiej (2026).

Autorzy: Krzysztof Ignatowski, Krzysztof Bugaj

Numery rozdziałów i podrozdziałów w tym pliku odnoszą się do tekstu pracy.

## Wymagania

- MATLAB R2024b z Simulinkiem, Stateflow, ROS Toolbox, Navigation Toolbox
  i Robotics System Toolbox
- ROS 2 Humble: na robocie obraz systemu producenta, w symulacji Gazebo Classic 11
  z pakietem `ugv_gazebo` producenta, uruchamiane w kontenerze Dockera
- w ustawieniach ROS Toolbox limit odczytów w wiadomości `LaserScan` zwiększony
  do 1000 (podrozdział 4.5)

## Zawartość

### `robot_rzeczywisty/` - modele dla robota rzeczywistego

| Plik | Opis |
|---|---|
| `mapowanie.slx` | model mapowania (rozdział 6) |
| `nawigacja.slx` | model nawigacji (rozdział 7) |
| `parametry_robota.m` | parametry obu modeli, wczytywane przy uruchomieniu modelu (podrozdział 4.5) |
| `panel_operatorski.m` | okno operatora obu modeli (podrozdziały 4.7, 6.8 i 7.7) |
| `mapa_z_pliku.m` | wczytanie mapy w modelu nawigacji (podrozdział 7.2) |

Sterowniki robota uruchamia się przed startem modeli, w terminalu JupyterLab
na robocie (podrozdział 4.2):

```
docker start ugv_rpi_ros_humble
docker exec -it ugv_rpi_ros_humble bash
ros2 launch ugv_bringup bringup_lidar.launch.py use_rviz:=false
```

Model mapowania zapisuje mapę w folderze roboczym MATLAB-a jako
`mapa_terenu_<data>_<godzina>.mat`. Model nawigacji wczytuje plik wskazany
w zmiennej `plik_mapy`, a bez niej najnowszy plik `mapa_terenu_*.mat`.

### `symulacja/` - modele dla symulatora Gazebo

| Plik | Opis |
|---|---|
| `mapa.png`, `test.png`, `labirynt.png`, `labirynt2.png` | mapy do planowania trasy (podrozdział 5.3) |
| `planowanie_trasy.m` | planowanie trasy algorytmem A* z wygładzaniem LoS; plik mapy i rozdzielczość ustawia się na początku skryptu; trasa trafia do przestrzeni roboczej (`pathForRobot`, `punkt_startowy`) |
| `nawigacja_symulacja.slx` | jazda po trasie z `planowanie_trasy.m` (podrozdział 5.4) |
| `wizualizacja.m` | po zatrzymaniu symulacji rysuje mapę, trasę zaplanowaną i przejechaną |
| `mapowanie_symulacja.slx` | autonomiczna eksploracja z polami potencjałowymi (podrozdział 5.5) |
| `model_urdf/moje.urdf` | własny model robota w formacie URDF (podrozdział 5.1) |
| `model_urdf/ugv_rover_sim.launch.py` | uruchomienie modelu URDF w Gazebo i RViz2 |
| `eksperymenty_wstepne/proby_wstepne.slx` | eksperymenty wstępne (podrozdział 5.6) |
| `eksperymenty_wstepne/kamera_sledzenie_i_filtr_kalmana_wstepne_zapoznanie.slx` | śledzenie obiektu kamerą z filtrem Kalmana (podrozdział 5.6) |

Model producenta uruchamia się w kontenerze poleceniem
`ros2 launch ugv_gazebo bringup.launch.py`, a własny model URDF poleceniem
`ros2 launch ./ugv_rover_sim.launch.py` w folderze `model_urdf`.

### `testy/` - skrypty i wyniki testów z rozdziałów 8 i 9

Opis folderów i sposób uruchamiania skryptów są w pliku `testy/README.txt`.

## Nagrania

Nagrania przejazdów robota rzeczywistego i badań symulacyjnych są na Dysku Google:
[nagrania](https://drive.google.com/drive/folders/1Kpvh_zaef5ijtttiTmi-O75tCajRDMSG?usp=drive_link)
