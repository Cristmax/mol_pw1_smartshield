# SmartShield

ROS 2 alapú projekt az Autonóm járművek és robotok programozása tantárgy nagybeadandójához.

## Jelenlegi működés

A kisbeadandóból átvett, tesztelt alap két node-ból áll:

- `virtual_lidar`: virtuális LIDAR-méréseket publikál a `/scan` topicra.
- `obstacle_detector`: a robot előtti mérésekből meghatározza a legközelebbi akadály távolságát, és kiírja az állapotot.

| Távolság | Állapot |
| --- | --- |
| 1,0 m alatt | AKADÁLY |
| 1,0 m-től 2,0 m alatt | FIGYELEM |
| 2,0 m-től | SZABAD |

## Környezet

Windows 10, WSL2, Ubuntu 26.04, ROS 2 Lyrical, Python 3 és colcon.

## Fordítás

```bash
source /opt/ros/lyrical/setup.bash
cd ~/smartshield_ws
colcon build --symlink-install --packages-select virtual_obstacle_detector
source install/setup.bash
```

## Indítás

Az első WSL terminálban:

```bash
source /opt/ros/lyrical/setup.bash
source ~/smartshield_ws/install/setup.bash
ros2 run virtual_obstacle_detector obstacle_detector
```

A második WSL terminálban:

```bash
source /opt/ros/lyrical/setup.bash
source ~/smartshield_ws/install/setup.bash
ros2 run virtual_obstacle_detector virtual_lidar --ros-args -p obstacle_distance:=0.5
```

A LIDAR leállítása: Ctrl+C. Újraindításkor az `obstacle_distance` értéke módosítható.

## Elvégzett működési tesztek

| Beállított távolság | Megfigyelt állapot | Eredmény |
| --- | --- | --- |
| 0,5 m | AKADÁLY | Sikeres |
| 1,5 m | FIGYELEM | Sikeres |
| 5,0 m | SZABAD | Sikeres |


## 2D szimuláció

A smartshield_sim csomag egy 10 x 10 méteres pályán
szimulálja a robot mozgását. A robot kezdőpozíciója
(1, 1), sugara 0,2 méter.

A robot a `/cmd_vel` topicon kapja a mozgásparancsokat,
az `/odom` topicon pedig publikálja a pozícióját
és sebességét.

## A szimuláció indítása

Az első WSL terminálban:

```bash
source /opt/ros/lyrical/setup.bash
source ~/smartshield_ws/install/setup.bash
ros2 run smartshield_sim simulator_2d
```

A második WSL terminálban a robot mozgatása:

```bash
source /opt/ros/lyrical/setup.bash
source ~/smartshield_ws/install/setup.bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}}"
```

A robot megállítása:

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"
```

A robot pozíciójának lekérdezése:

```bash
ros2 topic echo /odom --once
```

## Akadályok és ütközéskezelés

A 2D szimulációs pályán három téglalap alakú akadály került
elhelyezésre. A szimulátor a robot sugarának figyelembevételével
ellenőrzi a következő pozíciót, és ütközésveszély esetén
leállítja a robot lineáris mozgását.

## Elvégzett ütközéskezelési teszt

| Vizsgált paraméter | Mért érték |
| --- | --- |
| Kezdőpozíció | (1,0; 1,0) m |
| Haladási sebesség | 0,5 m/s |
| Megállási pozíció | (2,779; 2,019) m |
| Robot és akadály közötti rés | 0,021 m |
| Megállás utáni sebesség | 0,0 m/s |
| Teszt eredménye | Sikeres |

A robot megállt az akadály előtt, behatolás nélkül.
A szimuláció a megállást követően is működött.
Az ütközéskezelést 0,5 m/s sebességnél ellenőriztük.

```bash
source ~/smartshield_ws/install/setup.bash
ros2 run smartshield_sim visualizer_2d
```

## Elvégzett vizualizációs tesztek

| Vizsgált funkció | Eredmény |
| --- | --- |
| Grafikus ablak megjelenítése | Sikeres |
| Robot pozíciójának követése | Sikeres |
| Robot irányának megjelenítése | Sikeres |
| Megtett útvonal megjelenítése | Sikeres |
| Megállás az akadály előtt | Sikeres |
| Folyamatos grafikus működés | Sikeres |

## Geometriai alapú virtuális LIDAR

A szimulátor, a grafikus megjelenítés és a geometriai
LIDAR közös pályakonfigurációt használ.

A ray_casting.py a robot pozíciója, iránya, a pályahatárok
és az akadályok geometriája alapján számítja ki a
LIDAR mérési távolságait.

A geometric_lidar node az /odom topic alapján számítja
ki a távolságértékeket, majd a /scan topicra publikálja
azokat LaserScan üzenetek formájában.

## A geometriai LIDAR paraméterei

| Paraméter | Érték |
| --- | --- |
| Látómező | 360 fok |
| Szögfelbontás | 1 fok |
| Mérési pontok száma | 361 |
| Minimális mérési távolság | 0,1 m |
| Maximális mérési távolság | 5,0 m |
| Publikálási frekvencia | 10 Hz |

## Mérési zaj és adatkiesés

A LIDAR Gauss-eloszlású mérési zaj és véletlenszerű
adatkiesés szimulálására is alkalmas.

A noise_std paraméter a mérési zaj szórását,
a dropout_probability paraméter pedig az adatkiesés
valószínűségét határozza meg.

A hiányzó méréseket NaN értékek jelölik.

## A geometriai LIDAR indítása

```bash
source ~/smartshield_ws/install/setup.bash
ros2 run smartshield_sim geometric_lidar
```

Indítás mérési zajjal és adatkieséssel:

```bash
ros2 run smartshield_sim geometric_lidar --ros-args -p noise_std:=0.05 -p dropout_probability:=0.05
```

## LIDAR grafikus megjelenítése

A visualizer_2d node az /odom és /scan topicok alapján
jeleníti meg a robot pozícióját, irányát, útvonalát,
a LIDAR sugarait és a mérési végpontokat.

## Elvégzett geometriai LIDAR tesztek

| Mérési irány | Elvárt érték | Mért érték | Eredmény |
| --- | --- | --- | --- |
| Előre | 5,0 m | 5,0 m | Sikeres |
| Balra | 5,0 m | 5,0 m | Sikeres |
| Hátra | 1,0 m | 1,0 m | Sikeres |
| Jobbra | 1,0 m | 1,0 m | Sikeres |
| Átlósan | 2,8284 m | 2,8284 m | Sikeres |

A publikálási frekvencia mért értéke 10,017 Hz.
A LaserScan üzenet 361 mérési értéket tartalmazott.

## Mérési zaj és adatkiesés tesztelése

A tesztprogram indítása:

```bash
python3 ~/smartshield_ws/tests/test_lidar.py
```

## Kockázat- és bizonytalanságbecslés

A risk_estimator node a geometriai LIDAR mérési
adatai alapján számítja ki a robot környezetének
kockázati értékeit.

A kockázatbecslés figyelembe veszi az akadályok
távolságát, a hiányzó mérések arányát és a mérések
időbeli ingadozását.

A robot környezete öt mérési szektorra van osztva:
első, bal, jobb, bal hátsó és jobb hátsó szektor.

## Kockázati állapotok

| Kockázati érték | Állapot |
| --- | --- |
| 0,00 - 0,25 alatt | BIZTONSÁGOS |
| 0,25 - 0,50 alatt | FIGYELEM |
| 0,50 - 0,75 alatt | VESZÉLY |
| 0,75 - 1,00 | KRITIKUS |

Teljes mérési adatkiesés vagy a LIDAR adatfolyam
megszakadása esetén a kockázati érték 1,0.

## A kockázatbecslő indítása

```bash
source ~/smartshield_ws/install/setup.bash
ros2 run smartshield_sim risk_estimator
```

## Kockázatbecslési topicok

| Topic | Tartalom |
| --- | --- |
| /risk_assessment | Részletes szektoronkénti adatok |
| /risk_level | Az első szektor kockázati értéke |

## Grafikus kockázatmegjelenítés

A grafikus felület megjeleníti a robot aktuális
kockázati állapotát, a mérési bizonytalanságot
és az öt mérési szektor kockázati értékeit.

A robot színe az első szektor kockázatától függ.

## A kockázatbecslés tesztelése

Az automatikus tesztprogram indítása:

```bash
source ~/smartshield_ws/install/setup.bash
python3 ~/smartshield_ws/tests/test_risk_model.py
```

A tesztprogram ellenőrzi a távolságalapú kockázatot,
a mérési bizonytalanságot, a kockázati állapotokat,
a részleges és teljes adatkiesés kezelését.

## Kockázattudatos autonóm navigáció

Az autonomous_navigator node a robot önálló
navigációját valósítja meg.

A globális útvonaltervezés A* algoritmussal történik.
Az útvonaltervezés figyelembe veszi a pályahatárokat,
az akadályokat, a robot sugarát és a biztonsági
távolságot.

A lokális navigáció a geometriai LIDAR és a
kockázatbecslő adatai alapján választ haladási
irányt és sebességet.

A robot a kockázat és a mérési bizonytalanság
növekedése esetén csökkenti a sebességét.

Nagyfokú adatkiesés vagy az érzékelési adatfolyam
megszakadása esetén a navigátor megállási
parancsot ad.

## Navigációs paraméterek

| Paraméter | Érték |
| --- | --- |
| Kezdőpozíció | (1; 1) m |
| Alapértelmezett célpozíció | (9; 9) m |
| A* rácsfelbontás | 0,25 m |
| Biztonsági távolság | 0,25 m |
| Maximális lineáris sebesség | 0,4 m/s |
| Maximális szögsebesség | 0,8 rad/s |
| Célpozíció toleranciája | 0,15 m |

## Az autonóm navigáció indítása

A szimulátor, a geometriai LIDAR és a
kockázatbecslő mellett külön terminálban:

```bash
source ~/smartshield_ws/install/setup.bash
ros2 run smartshield_sim autonomous_navigator
```

Másik célpozíció megadása:

```bash
ros2 run smartshield_sim autonomous_navigator --ros-args -p goal_x:=8.5 -p goal_y:=1.5
```

## Navigációs topicok

| Topic | Tartalom |
| --- | --- |
| /odom | Robot pozíciója |
| /scan | LIDAR mérési adatok |
| /risk_assessment | Kockázati adatok |
| /cmd_vel | Mozgásvezérlési parancsok |
| /planned_path | Tervezett útvonal |
| /navigation_status | Navigációs állapot |

## Az autonóm navigáció tesztelése

Az automatikus tesztprogram indítása:

```bash
source ~/smartshield_ws/install/setup.bash
python3 ~/smartshield_ws/tests/test_navigation.py
```

## Mozgásvezérlés és biztonsági felügyelet

A motion_controller node a navigátor által küldött
sebességparancsokat ellenőrzi, és figyelembe veszi
a geometriai LIDAR és a kockázatbecslő adatait.

A navigátor a /cmd_vel_raw topicra publikál.
A mozgásvezérlő az ellenőrzött sebességparancsokat
a /cmd_vel topicra továbbítja.

A biztonsági rendszer sebességkorlátozást,
gyorsuláskorlátozást, akadálytávolság-függő
lassítást és vészmegállást valósít meg.

Hiányzó érzékelési adatok vagy megszakadó
navigációs adatfolyam esetén megállási
parancsot ad.

## Biztonsági paraméterek

| Paraméter | Érték |
| --- | --- |
| Maximális lineáris sebesség | 0,5 m/s |
| Maximális szögsebesség | 1,0 rad/s |
| Maximális gyorsulás | 0,4 m/s2 |
| Névleges lassulás | 0,8 m/s2 |
| Modellezett reakcióidő | 0,3 s |
| Minimális szabad távolság | 0,12 m |
| Parancsidőtúllépés | 0,5 s |
| Érzékelési időtúllépés | 0,5 s |

## A biztonsági mozgásvezérlő indítása

```bash
source ~/smartshield_ws/install/setup.bash
ros2 run smartshield_sim motion_controller
```

## Vészmegállás

A vészmegállás aktiválása:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"
```

A vészmegállás feloldása:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: false}"
```

## Biztonsági topicok

| Topic | Tartalom |
| --- | --- |
| /cmd_vel_raw | Navigációs sebességjavaslat |
| /cmd_vel | Ellenőrzött sebességparancs |
| /emergency_stop | Vészmegállás |
| /safety_status | Biztonsági állapot |
| /collision_detected | Megakadályozott ütközési esemény |

## Szimulátoroldali biztonság

A szimulátor parancsidőtúllépést alkalmaz,
így megszakadó sebességparancsok esetén
automatikusan megállítja a robotot.

Az ütközésvizsgálat kisebb mozgási
részlépésekben történik.

Az ütközési kísérletek külön ROS 2 topicon
kerülnek publikálásra.

## Biztonsági tesztprogram

```bash
source ~/smartshield_ws/install/setup.bash
python3 ~/smartshield_ws/tests/test_safety.py
```

## Teljes rendszerindítás

A SmartShield rendszer ROS 2 launch fájl segítségével
egyetlen paranccsal elindítható.

```bash
source ~/smartshield_ws/install/setup.bash
ros2 launch smartshield_sim smartshield.launch.py
```

A launch fájl elindítja a szimulátort, a geometriai
LIDAR-t, a kockázatbecslőt, az autonóm navigátort,
a biztonsági mozgásvezérlőt, a grafikus felületet
és a teljesítményértékelő node-ot.

## Végleges grafikus megjelenítés

A grafikus felület megjeleníti a robot pozícióját,
irányát, sebességét, a LIDAR sugarait, a tervezett
útvonalat, a ténylegesen megtett utat és a célpozíciót.

A felület a navigációs állapotot, a biztonsági
állapotot, a kockázati értéket és a mérési
bizonytalanságot is megjeleníti.

## Kvantitatív teljesítményértékelés

Az evaluation_node automatikusan gyűjti a navigációs
és biztonsági adatokat.

A mérés során rögzítésre kerül a menetidő, a megtett
út hossza, a robot sebessége, a kockázat, a mérési
bizonytalanság, a minimális geometriai szabad távolság
és a megakadályozott ütközési események száma.

Az eredmények CSV fájlokba kerülnek mentésre.

## Navigációs üzemmódok

A rendszer referencia és kockázattudatos
üzemmódban is futtatható.

A referenciaüzemmód nem alkalmaz kockázatalapú
irányválasztást és folyamatos kockázatfüggő
sebességcsökkentést.

Mindkét üzemmódban működik a geometriai
akadályelkerülés és a biztonsági felügyelet.

## Tesztkörnyezetek

| Környezet | Mérési zaj | Adatkiesés |
| --- | --- | --- |
| Ideális | 0,0 m | 0% |
| Enyhén bizonytalan | 0,05 m | 5% |
| Erősen bizonytalan | 0,1 m | 25% |

## Automatikus tesztsorozat

```bash
~/smartshield_ws/scripts/run_benchmark.sh 3
```

A script mindkét navigációs üzemmódot három
különböző érzékelési környezetben vizsgálja.

## Az eredmények kiértékelése

```bash
python3 ~/smartshield_ws/scripts/evaluate_results.py
```

Az összesített mérési eredményeket a results
könyvtár tartalmazza.

Az összehasonlító diagramok a results/diagrams
könyvtárban találhatók.

## Eredeti projekt

A kiinduló kisbeadandó: https://github.com/Cristmax/mol_pw1_lidar

