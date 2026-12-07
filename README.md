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


## Eredeti projekt

A kiinduló kisbeadandó: https://github.com/Cristmax/mol_pw1_lidar

