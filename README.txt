Skrypty i wyniki testów z rozdziałów 8 i 9 pracy
=================================================

Skrypty są funkcjami MATLAB-a. Uruchamia się je w folderze z plikami
wyników, bo zapisują i wczytują pliki .mat z bieżącego folderu. Skrypty,
które łączą się z robotem, korzystają z ROS 2 tak jak modele Simulinka
(podrozdział 4.3). Nie należy ich uruchamiać razem z modelami mapowania
i nawigacji, bo wysyłają polecenia na ten sam temat /cmd_vel.


8.2_odometria - weryfikacja modelu robota i odometrii (podrozdział 8.2)
  test_odom_imu.m        test_odom_imu("obrot") - obrót w miejscu,
                         test_odom_imu("prosto") - jazda na wprost,
                         test_odom_imu("obrot", "/imu") - model producenta w Gazebo
  wyniki_sdf_symulacja_czas_symulacji, wyniki_urdf_symulacja_czas_symulacji
                         wyniki modelu producenta (SDF) i modelu URDF w Gazebo,
                         czas liczony w czasie symulacji
  wyniki_sdf_symulacja, wyniki_urdf_symulacja
                         wyniki modeli w Gazebo z czasem liczonym zegarem
                         komputera
  robot_rzeczywisty/     robot rzeczywisty (Tab. 8.3 i 8.4):
    obrot_N_wynik.png, obrot_1_wykres.png    obrót w miejscu, próby 1-3
    prosto_N_wynik.png, prosto_N_wykres.png  jazda na wprost, próby 1-3;
                         droga zmierzona miarką: 0,95, 0,96 i 0,92 m
    prosto_zdjecie_*.jpg zdjęcia robota przy miarce w teście jazdy na wprost
    test_obrot_20261208_230458.mat  obrót w miejscu, z którego porównano
                         kurs z /odom i z /imu/data (podrozdziały 6.3 i 9.1)

8.3.1_planowanie_trasy - planowanie trasy w symulatorze (podrozdział 8.3.1)
  test_planowanie.m      A* i wygładzanie LoS jak w planowanie_trasy.m;
                         wymaga map test.png i mapa.png, z których korzysta
                         planowanie_trasy.m, na ścieżce MATLAB-a; trasa przypadku 1 trafia do
                         przestrzeni roboczej jako trasa testu Pure Pursuit
  test_planowanie_*.mat  wyniki testu

8.3.2_sledzenie_trasy - śledzenie trasy metodą Pure Pursuit (podrozdział 8.3.2)
  pure_pursuit.slx       model sterujący ruchem; odległość wyprzedzenia
                         ustawia się przed przejazdem zmienną Ld
                         w przestrzeni roboczej
  ocena_pure_pursuit.m   ocena_pure_pursuit(Ld) po zatrzymaniu symulacji
  test_pp_Ld02_*.mat     trzy przejazdy dla Ld = 0,2 m
  test_pp_Ld04_*.mat     trzy przejazdy dla Ld = 0,4 m
  test_pp_Ld06_*.mat     trzy przejazdy dla Ld = 0,6 m

8.3.3_eksploracja - eksploracja z polami potencjałowymi (podrozdział 8.3.3)
  robot_zwiadowca.slx    model mapowanie_symulacja.slx z blokami To Workspace;
                         wzmocnienie siły wirowej k_wir ustawia się w kodzie
                         bloku mozg_potencjalny (w pliku k_wir = 1, jak
                         w rozdziale 5); świat ugv_world z pakietu ugv_gazebo
  ocena_eksploracji.m    ocena_eksploracji(k_wir) po zatrzymaniu symulacji
  porownanie_ze_swiatem.m  porównanie wszystkich plików test_eksploracja_*.mat
                         z bieżącego folderu ze światem Gazebo
  test_eksploracja_wir1_*.mat    trzy przejazdy, k_wir = 1
  test_eksploracja_wir0_*.mat    trzy przejazdy, k_wir = 0
  test_eksploracja_wir0_5_*.mat  dwa przejazdy, k_wir = 0,5
  test_eksploracja_wir0_3_*.mat  dwa przejazdy, k_wir = 0,3

8.4_mapowanie_robot - mapowanie na robocie rzeczywistym (podrozdział 8.4)
  analiza_korytarza.m    szerokość i wygięcie korytarza, rysunki map korytarza
  wymiary_mapy.m         odległości między ścianami (okna pomiarowe pokoju
                         i korytarza podano w komentarzu na początku pliku)
  rysuj_mape.m           rysunek mapy i pole komórek wolnych
  mapa_terenu_20261208_121624.mat  pokój
  mapa_terenu_20261208_100629.mat  korytarz, przejazd 1
  mapa_terenu_20261208_101716.mat  korytarz, przejazd 2

9_problemy_rzeczywistosci - testy z rozdziału 9
  test_dryf_imu.m        dryf żyroskopu, robot stoi (podrozdział 9.2);
                         test_dryf_imu(czas_w_sekundach)
  test_skan.m            błędne odczyty dalmierza (podrozdział 9.3);
                         test_skan(liczba_skanow), wymaga parametry_robota.m
                         na ścieżce MATLAB-a
  test_skan_*.mat        dwa skany z korytarza
  test_strefa_martwa.m   najmniejsze prędkości ruchu (podrozdział 9.5)
  test_strefa_martwa_*.mat  wyniki dwóch pomiarów
