# SmartShield

## Kockázattudatos autonóm robot 2D szimulációban

Széchenyi István Egyetem
Autonóm járművek és robotok programozása
Nagybeadandó

## A projekt célja

A SmartShield projekt célja egy olyan autonóm robot
megvalósítása 2D szimulációs környezetben, amely
az akadályok távolsága mellett az érzékelési
bizonytalanságot is figyelembe veszi a navigáció
és a mozgásvezérlés során.

A rendszer ROS 2 alapú, moduláris felépítésű,
és fizikai robot nélkül is futtatható.

## Fejlesztési környezet

- Windows 10
- WSL2
- Ubuntu 26.04
- ROS 2 Lyrical
- Python 3
- Matplotlib
- Git és GitHub

## A rendszer fő funkciói

- Virtuális 2D robot szimuláció
- Geometriai akadálykezelés
- Geometriai alapú virtuális LIDAR
- Mérési zaj és adatkiesés szimulálása
- Kockázat- és bizonytalanságbecslés
- A* globális útvonaltervezés
- Kockázattudatos lokális navigáció
- Adaptív sebességszabályozás
- Biztonsági mozgásvezérlés
- Szoftveres vészmegállás
- Parancs- és érzékelési időtúllépés kezelése
- Valós idejű grafikus megjelenítés
- Automatikus teljesítményértékelés
- CSV alapú eredménymentés
- Összehasonlító diagramok generálása

## A rendszer felépítése

| Node | Feladat |
| --- | --- |
| simulator_2d | A robot mozgásának szimulációja |
| geometric_lidar | Geometriai távolságmérés |
| risk_estimator | Kockázat- és bizonytalanságbecslés |
| autonomous_navigator | Autonóm útvonaltervezés |
| motion_controller | Biztonsági mozgásvezérlés |
| visualizer_2d | Grafikus megjelenítés |
| evaluation_node | Teljesítményértékelés |

## ROS 2 kommunikáció

| Topic | Üzenettípus | Funkció |
| --- | --- | --- |
| /odom | Odometry | Robot pozíciója és sebessége |
| /scan | LaserScan | LIDAR mérési adatok |
| /risk_assessment | String | Részletes kockázati adatok |
| /risk_level | Float32 | Első szektor kockázata |
| /cmd_vel_raw | Twist | Navigációs sebességjavaslat |
| /cmd_vel | Twist | Ellenőrzött sebességparancs |
| /planned_path | Path | Tervezett útvonal |
| /navigation_status | String | Navigációs állapot |
| /safety_status | String | Biztonsági állapot |
| /emergency_stop | Bool | Szoftveres vészmegállás |
| /collision_detected | Bool | Megakadályozott ütközés |

## Szimulációs környezet

A szimulációs pálya mérete 10 x 10 méter.
A robot kör alakú, sugara 0,2 méter.

A pálya három téglalap alakú akadályt tartalmaz.

| Akadály | X | Y | Szélesség | Magasság |
| --- | --- | --- | --- | --- |
| A1 | 3,0 | 2,0 | 2,0 | 2,0 |
| A2 | 6,0 | 3,0 | 2,0 | 3,0 |
| A3 | 2,0 | 7,0 | 3,0 | 1,0 |

Az értékek méterben értendők.

A pálya konfigurációját a world_config.py
fájl tartalmazza.

A robot alapértelmezett kezdőpozíciója (1; 1),
a célpozíciója (9; 9).

## Geometriai LIDAR

A virtuális LIDAR sugárkövetési algoritmussal
számítja ki a pályahatárok és az akadályok
távolságát.

A ray_casting.py a robot pozíciója és iránya
alapján meghatározza a LIDAR sugarak és az
akadályok közötti metszéspontokat.

A geometric_lidar node az /odom topic alapján
számítja ki a távolságértékeket, majd a /scan
topicra publikálja azokat LaserScan üzenetek
formájában.

| Paraméter | Érték |
| --- | --- |
| Látómező | 360 fok |
| Szögfelbontás | 1 fok |
| Mérési pontok száma | 361 |
| Minimális távolság | 0,1 m |
| Maximális távolság | 5,0 m |
| Publikálási frekvencia | 10 Hz |

## Mérési zaj és adatkiesés

A geometriai LIDAR Gauss-eloszlású mérési zaj
és véletlenszerű adatkiesés szimulálására alkalmas.

| Paraméter | Alapérték | Jelentés |
| --- | --- | --- |
| noise_std | 0,0 | Mérési zaj szórása méterben |
| dropout_probability | 0,0 | Adatkiesés valószínűsége |

A hiányzó mérési értékeket NaN jelöli.

A mérési paraméterek futás közben is
módosíthatók.

Példa mérési zaj beállítására:

```bash
ros2 param set /geometric_lidar noise_std 0.05
```

Példa adatkiesés beállítására:

```bash
ros2 param set /geometric_lidar dropout_probability 0.05
```

## Kockázat- és bizonytalanságbecslés

A risk_estimator node öt mérési szektorra
osztja a robot környezetét:

- Első szektor
- Bal szektor
- Jobb szektor
- Bal hátsó szektor
- Jobb hátsó szektor

A kockázat számításánál figyelembe veszi
az akadályok távolságát, a hiányzó mérések
arányát és a mérések időbeli ingadozását.

A távolságalapú kockázat a robot külső
felületétől számított szabad távolságon alapul.

A kritikus szabad távolság 0,3 méter,
a biztonságos szabad távolság 2,0 méter.

A két határérték között a távolságalapú
kockázat lineárisan változik.

A bizonytalanság számítása:

U = 0,7 * M + 0,3 * N

M: hiányzó mérések aránya
N: normalizált időbeli mérési ingadozás
U: mérési bizonytalanság

A mérési ingadozás normalizálásához használt
referenciaérték 0,2 méter.

Az alkalmazott kockázati függvény:

R = D + 0,8 * U * (1 - D)

D: távolságalapú kockázat
U: mérési bizonytalanság
R: összesített kockázat

A kockázat és a bizonytalanság értéke
0 és 1 közötti.

| Kockázati tartomány | Állapot |
| --- | --- |
| 0,00 - 0,25 alatt | BIZTONSÁGOS |
| 0,25 - 0,50 alatt | FIGYELEM |
| 0,50 - 0,75 alatt | VESZÉLY |
| 0,75 - 1,00 | KRITIKUS |

Teljes adatkiesés esetén a kockázati érték
és a bizonytalanság értéke 1,0.

A LIDAR adatfolyam megszakadása esetén
a kockázatbecslő kritikus állapotot jelez.

## Autonóm navigáció

Az autonomous_navigator node a robot
önálló navigációját valósítja meg.

A globális útvonaltervezés A* algoritmussal
történik, 0,25 méteres rácsfelbontással.

Az útvonaltervezés figyelembe veszi a
pályahatárokat, az akadályokat, a robot
sugarát és a kiegészítő biztonsági távolságot.

A lokális navigáció a célirány, az akadályok,
a kockázat és a mérési bizonytalanság alapján
választ haladási irányt.

Az alkalmazott lokális költségfüggvény:

J = 3 * G + 1,5 * R + 0,5 * U + 0,2 * T

G: céliránytól való eltérés
R: kockázat
U: bizonytalanság
T: szükséges irányváltoztatás

A navigátor a kedvezőbb költségű irányt
részesíti előnyben.

A robot a kockázat és a mérési bizonytalanság
növekedése esetén csökkenti a sebességét.

| Navigációs paraméter | Érték |
| --- | --- |
| Kezdőpozíció | (1; 1) m |
| Alapértelmezett célpozíció | (9; 9) m |
| A* rácsfelbontás | 0,25 m |
| Robot sugara | 0,2 m |
| Kiegészítő biztonsági távolság | 0,25 m |
| Maximális navigációs sebesség | 0,4 m/s |
| Maximális navigációs szögsebesség | 0,8 rad/s |
| Célpozíció toleranciája | 0,15 m |
| Útvonalpont toleranciája | 0,10 m |

Érvénytelen vagy akadályon belüli
célpozíció esetén a navigátor nem
indítja el a robotot.

## Biztonsági mozgásvezérlés

A navigátor sebességjavaslatait különálló
biztonsági mozgásvezérlő ellenőrzi.

Az autonomous_navigator a /cmd_vel_raw
topicra publikálja a sebességjavaslatokat.

A motion_controller az ellenőrzött
sebességparancsokat a /cmd_vel topicra
továbbítja.

A biztonsági rendszer feladatai:

- Lineáris sebesség korlátozása
- Szögsebesség korlátozása
- Gyorsulás korlátozása
- Akadálytávolság-függő lassítás
- Kockázatfüggő sebességkorlátozás
- Bizonytalan érzékelés kezelése
- Érzékelési adatfolyam ellenőrzése
- Navigációs parancsok ellenőrzése
- Szoftveres vészmegállás

| Biztonsági paraméter | Érték |
| --- | --- |
| Maximális lineáris sebesség | 0,5 m/s |
| Maximális szögsebesség | 1,0 rad/s |
| Maximális gyorsulás | 0,4 m/s2 |
| Névleges lassulás | 0,8 m/s2 |
| Maximális szöggyorsulás | 1,5 rad/s2 |
| Modellezett reakcióidő | 0,3 s |
| Minimális szabad távolság | 0,12 m |
| Parancsidőtúllépés | 0,5 s |
| Érzékelési időtúllépés | 0,5 s |

A szükséges megállási távolság számítása:

d = v * tr + v^2 / (2 * a) + db

v: sebesség
tr: reakcióidő
a: lassulás
db: biztonsági távolság

A rendszer hiányzó érzékelési adatok,
megszakadó navigációs parancsok vagy
aktivált vészmegállás esetén nulla
sebességparancsot ad.

A szimulátor saját ütközésvédelmet és
parancsidőtúllépést is alkalmaz.

A szimulációs időlépés 0,1 másodperc,
amely öt kisebb mozgási részlépésre
van felosztva.

A megakadályozott ütközési események
a /collision_detected topicra kerülnek
publikálásra.

## Telepítés

A repository klónozása:

```bash
git clone https://github.com/Cristmax/mol_pw1_smartshield.git ~/smartshield_ws
cd ~/smartshield_ws
```

A ROS 2 környezet betöltése:

```bash
source /opt/ros/lyrical/setup.bash
```

A szükséges függőségek telepítése:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

A munkaterület fordítása:

```bash
colcon build --symlink-install
source install/setup.bash
```

## A teljes rendszer indítása

A SmartShield rendszer ROS 2 launch fájl
segítségével egyetlen paranccsal elindítható.

```bash
source /opt/ros/lyrical/setup.bash
source ~/smartshield_ws/install/setup.bash
ros2 launch smartshield_sim smartshield.launch.py
```

A launch fájl automatikusan elindítja
a rendszer hét fő ROS 2 node-ját.

A teljesítménymérés befejezésekor vagy
az időkorlát elérésekor az eredmények
mentésre kerülnek, majd a rendszer leáll.

## Indítási paraméterek

| Paraméter | Alapérték |
| --- | --- |
| risk_aware | true |
| mode | risk_aware |
| scenario | ideal |
| noise_std | 0,0 |
| dropout_probability | 0,0 |
| goal_x | 9,0 |
| goal_y | 9,0 |
| gui | true |
| timeout | 240,0 |

Indítás mérési zajjal és adatkieséssel:

```bash
ros2 launch smartshield_sim smartshield.launch.py noise_std:=0.05 dropout_probability:=0.05 scenario:=moderate
```

Másik célpozíció megadása:

```bash
ros2 launch smartshield_sim smartshield.launch.py goal_x:=8.5 goal_y:=1.5
```

Grafikus megjelenítés nélküli futtatás:

```bash
ros2 launch smartshield_sim smartshield.launch.py gui:=false
```

## A node-ok külön indítása

A szimulátor indítása:

```bash
ros2 run smartshield_sim simulator_2d
```

A geometriai LIDAR indítása:

```bash
ros2 run smartshield_sim geometric_lidar
```

A kockázatbecslő indítása:

```bash
ros2 run smartshield_sim risk_estimator
```

A biztonsági mozgásvezérlő indítása:

```bash
ros2 run smartshield_sim motion_controller
```

Az autonóm navigátor indítása:

```bash
ros2 run smartshield_sim autonomous_navigator
```

A grafikus megjelenítés indítása:

```bash
ros2 run smartshield_sim visualizer_2d
```

A teljesítményértékelő indítása:

```bash
ros2 run smartshield_sim evaluation_node
```

Minden külön terminálban szükséges
a ROS 2 munkaterület betöltése.

```bash
source ~/smartshield_ws/install/setup.bash
```

A korábbi virtual_lidar node és a geometric_lidar
node egyidejű indítása nem ajánlott, mivel mindkettő
a /scan topicra publikál.

## Vészmegállás

A vészmegállás aktiválása:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: true}"
```

A vészmegállás feloldása:

```bash
ros2 topic pub --once /emergency_stop std_msgs/msg/Bool "{data: false}"
```

A vészmegállás feloldása után a robot
friss navigációs parancs és megfelelő
érzékelési adatok esetén folytathatja
a mozgását.

## Kézi mozgásvezérlés

A kézi mozgásvezérléshez az autonóm
navigátort le kell állítani.

A sebességparancsot a biztonsági
mozgásvezérlő bemenetére kell küldeni.

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{linear: {x: 0.3}}"
```

Helyben fordulás:

```bash
ros2 topic pub -r 10 /cmd_vel_raw geometry_msgs/msg/Twist "{angular: {z: 0.5}}"
```

A parancs megszakítása után a
parancsidőtúllépési mechanizmus
automatikusan megállítja a robotot.

## Grafikus megjelenítés

A grafikus felület Matplotlib segítségével
jeleníti meg a szimulációs környezetet.

A felületen megjelenő információk:

- Robot aktuális pozíciója
- Robot haladási iránya
- Akadályok és pályahatárok
- LIDAR sugarak és mérési végpontok
- Tervezett útvonal
- Ténylegesen megtett útvonal
- Célpozíció
- Aktuális sebesség
- Kockázati érték
- Mérési bizonytalanság
- Navigációs állapot
- Biztonsági állapot
- Céltávolság
- Megakadályozott ütközési események száma

A robot színe az első mérési szektor
kockázati értékétől függ.

| Szín | Kockázati állapot |
| --- | --- |
| Zöld | BIZTONSÁGOS |
| Sárga | FIGYELEM |
| Narancssárga | VESZÉLY |
| Piros | KRITIKUS |

A tervezett útvonal narancssárga szaggatott
vonallal, a ténylegesen megtett útvonal
kék vonallal jelenik meg.

## Navigációs üzemmódok

A rendszer két üzemmódban működtethető.

A referenciaüzemmód A* útvonaltervezést
és alapvető biztonsági felügyeletet alkalmaz.

A kockázattudatos üzemmód ezen felül
a kockázat és a bizonytalanság alapján
módosítja a haladási irányt és sebességet.

| Funkció | Referencia | SmartShield |
| --- | --- | --- |
| A* útvonaltervezés | Igen | Igen |
| Geometriai akadályelkerülés | Igen | Igen |
| Kockázatbecslés | Igen | Igen |
| Kockázatalapú irányválasztás | Nem | Igen |
| Kockázatfüggő lassítás | Nem | Igen |
| Bizonytalanságfüggő lassítás | Nem | Igen |
| Vészmegállás | Igen | Igen |
| Parancsidőtúllépés | Igen | Igen |

Referenciaüzemmód indítása:

```bash
ros2 launch smartshield_sim smartshield.launch.py risk_aware:=false mode:=baseline
```

Kockázattudatos üzemmód indítása:

```bash
ros2 launch smartshield_sim smartshield.launch.py risk_aware:=true mode:=risk_aware
```

## Automatikus egységtesztek

A rendszer matematikai algoritmusaihoz
automatikus egységtesztek készültek.

| Tesztprogram | Tesztek száma |
| --- | --- |
| test_risk_model.py | 14 |
| test_navigation.py | 18 |
| test_safety.py | 21 |
| Összesen | 53 |

Az összes egységteszt futtatása:

```bash
cd ~/smartshield_ws
source install/setup.bash
python3 -m unittest discover -s tests -p "test_*.py" -v
```

A kockázatbecslési tesztek futtatása:

```bash
python3 tests/test_risk_model.py
```

A navigációs tesztek futtatása:

```bash
python3 tests/test_navigation.py
```

A biztonsági tesztek futtatása:

```bash
python3 tests/test_safety.py
```

A geometriai LIDAR integrációs tesztje
külön futtatható működő szimulátor és
geometriai LIDAR mellett.

```bash
python3 tests/test_lidar.py
```

## Elvégzett működési tesztek

### Geometriai LIDAR ellenőrzése

| Mérési irány | Elvárt érték | Mért érték | Eredmény |
| --- | --- | --- | --- |
| Előre | 5,0 m | 5,0 m | Sikeres |
| Balra | 5,0 m | 5,0 m | Sikeres |
| Hátra | 1,0 m | 1,0 m | Sikeres |
| Jobbra | 1,0 m | 1,0 m | Sikeres |
| Átlósan | 2,8284 m | 2,8284 m | Sikeres |

A LIDAR mért publikálási frekvenciája
az egyik mérés során 10,017 Hz volt.

A LaserScan üzenet 361 mérési értéket
tartalmazott.

### Ütközéskezelési teszt

A szimulátor fejlesztése során a robot
0,5 m/s sebességgel közelítette meg
az első akadályt.

A szimulátor érzékelte az ütközésveszélyt,
és megállította a robotot.

A megállási pozíció (2,779; 2,019) m volt.

A robot és az akadály között megközelítőleg
0,021 m szabad távolság maradt.

A teszt a végleges biztonsági mozgásvezérlő
bevezetése előtt történt.

A geometriai ütközéskezelési teszt sikeres.

### Parancsidőtúllépési teszt

A mozgásvezérlő váratlan leállítását
mozgó roboton teszteltük.

A szimulátor érzékelte a sebességparancsok
megszakadását, figyelmeztető üzenetet írt ki,
és automatikusan megállította a robotot.

A parancsidőtúllépési teszt sikeres.

## Kvantitatív teljesítményértékelés

Az evaluation_node automatikusan gyűjti
a navigációs és biztonsági adatokat.

A vizsgált mutatók:

- Sikeres célba érkezés
- Menetidő
- Megtett út hossza
- Átlagsebesség
- Maximális sebesség
- Minimális geometriai szabad távolság
- Átlagos kockázat
- Átlagos mérési bizonytalanság
- Kritikus kockázati állapot aránya
- Megakadályozott ütközési események száma
- Végső céltávolság

A mérési eredmények CSV fájlokba
kerülnek mentésre.

| Fájl | Tartalom |
| --- | --- |
| summary.csv | Futtatások összesített eredményei |
| run_*.csv | Futtatásonkénti részletes mérési adatok |
| comparison.csv | Üzemmódonkénti összehasonlítás |
| diagrams/*.png | Összehasonlító diagramok |

Az eredményfájlok a results könyvtárban
találhatók.

## Tesztkörnyezetek

A referencia és a kockázattudatos navigáció
három különböző érzékelési környezetben
került összehasonlításra.

| Környezet | Mérési zaj | Adatkiesés |
| --- | --- | --- |
| Ideális | 0,0 m | 0% |
| Enyhén bizonytalan | 0,05 m | 5% |
| Erősen bizonytalan | 0,1 m | 25% |

Mindkét üzemmód minden tesztkörnyezetben
három alkalommal került futtatásra.

A futtatások azonos pályán, azonos
kezdőpozícióval és célpozícióval történtek.

A futtatásonkénti időkorlát 240 másodperc.

A végleges tesztsorozat összesen
18 futtatást tartalmazott.

## Automatikus tesztsorozat

A teljes összehasonlító tesztsorozat
Bash script segítségével futtatható.

```bash
bash ~/smartshield_ws/scripts/run_benchmark.sh 3
```

A paraméter a tesztesetenkénti
ismétlések számát határozza meg.

Három ismétlés esetén összesen
18 navigációs teszt történik.

## Az eredmények kiértékelése

A mérési eredmények automatikus
kiértékelése:

```bash
python3 ~/smartshield_ws/scripts/evaluate_results.py
```

A kiértékelő script összehasonlító
táblázatot és diagramokat készít
a CSV eredményfájlok alapján.

A diagramok a results/diagrams
könyvtárba kerülnek.

## Összehasonlító mérési eredmények

Az alábbi összesítés a végleges
18 összehasonlító futtatás korábbi
kiértékelésén alapul.

A három korábbi próbamérés nem része
a végleges összehasonlításnak.

Mind a 18 futtatás sikeres célba
érkezéssel fejeződött be.

A célba érkezési arány 100% volt.

Megakadályozott ütközési esemény
egyik futtatás során sem történt.

| Mérőszám | Eredmény |
| --- | --- |
| Összes futtatás | 18 |
| Sikeres futtatás | 18 |
| Sikertelen futtatás | 0 |
| Célba érkezési arány | 100% |
| Megakadályozott ütközési események | 0 |
| Legkisebb geometriai szabad távolság | 0,2666 m |
| Legnagyobb végső céltávolság | 0,1485 m |

### Átlagos menetidő és megtett út

| Környezet | Üzemmód | Menetidő (s) | Úthossz (m) | Sikeresség |
| --- | --- | --- | --- | --- |
| Ideális | Referencia | 32,97 | 11,486 | 100% |
| Ideális | SmartShield | 42,54 | 11,478 | 100% |
| Enyhe zaj | Referencia | 33,08 | 11,483 | 100% |
| Enyhe zaj | SmartShield | 46,72 | 11,484 | 100% |
| Erős zaj | Referencia | 33,44 | 11,479 | 100% |
| Erős zaj | SmartShield | 64,51 | 11,474 | 100% |

A referenciaüzemmód menetideje közel
azonos maradt mindhárom környezetben.

A SmartShield menetideje a mérési
bizonytalanság növekedésével emelkedett.

| Környezet | Menetidő növekedése |
| --- | --- |
| Ideális | 29,0% |
| Enyhe zaj | 41,2% |
| Erős zaj | 92,9% |

A megtett út hossza egyik környezetben
sem változott számottevően.

### Átlagsebesség

| Környezet | Referencia (m/s) | SmartShield (m/s) |
| --- | --- | --- |
| Ideális | 0,348 | 0,270 |
| Enyhe zaj | 0,347 | 0,246 |
| Erős zaj | 0,343 | 0,178 |

A SmartShield átlagsebessége ideális
környezetben 22,6%-kal, enyhén bizonytalan
környezetben 29,2%-kal, erősen bizonytalan
környezetben pedig 48,2%-kal volt alacsonyabb
a referenciaüzemmódhoz képest.

A mérési eredmények az adaptív
sebességszabályozás működését mutatják.

### Átlagos mérési bizonytalanság

| Környezet | Referencia | SmartShield |
| --- | --- | --- |
| Ideális | 0,1029 | 0,0799 |
| Enyhe zaj | 0,1552 | 0,1296 |
| Erős zaj | 0,3236 | 0,2929 |

| Környezet | Becsült bizonytalanság csökkenése |
| --- | --- |
| Ideális | 22,4% |
| Enyhe zaj | 16,5% |
| Erős zaj | 9,5% |

A kockázattudatos navigáció mindhárom
vizsgált környezetben kisebb átlagos
becsült mérési bizonytalansággal működött.

Ennek egyik lehetséges oka a lassabb
mozgás következtében kialakuló kisebb
időbeli mérési ingadozás.

### Átlagos kockázati érték

| Környezet | Referencia | SmartShield |
| --- | --- | --- |
| Ideális | 0,2233 | 0,2535 |
| Enyhe zaj | 0,2685 | 0,3033 |
| Erős zaj | 0,3892 | 0,4213 |

A SmartShield átlagos kockázati értéke
mindhárom vizsgált környezetben magasabb
volt a referenciaüzemmódhoz képest.

Ennek egyik lehetséges oka, hogy a
csökkentett haladási sebesség miatt
a robot hosszabb időt töltött az
akadályok közelében.

Az átlagos kockázati érték csökkenése
a mérések alapján nem igazolható.

### Kritikus kockázati állapot aránya

| Környezet | Referencia | SmartShield |
| --- | --- | --- |
| Ideális | 0,303% | 0,000% |
| Enyhe zaj | 1,010% | 0,856% |
| Erős zaj | 4,487% | 6,352% |

Ideális és enyhén bizonytalan környezetben
a SmartShield esetében kisebb volt a
kritikus kockázati állapot aránya.

Erősen bizonytalan környezetben azonban
a kritikus kockázati állapot aránya
magasabb lett.

### Minimális geometriai szabad távolság

A futtatásonkénti minimális szabad
távolságok átlagai:

| Környezet | Referencia (m) | SmartShield (m) |
| --- | --- | --- |
| Ideális | 0,2701 | 0,2679 |
| Enyhe zaj | 0,2723 | 0,2686 |
| Erős zaj | 0,2701 | 0,2678 |

A két üzemmód között a minimális
geometriai szabad távolság tekintetében
csak kis eltérés figyelhető meg.

Mindkét üzemmód sikeresen elkerülte
az akadályokat.

### Biztonsági eredmények

A végleges tesztsorozat során egyik
üzemmódban sem történt megakadályozott
ütközési esemény.

A legkisebb mért geometriai szabad
távolság 0,2666 méter volt.

A legnagyobb végső céltávolság
0,1485 méter volt, amely megfelel
a megadott 0,15 méteres célpozíciós
toleranciának.

## Összehasonlító diagramok

Az automatikus kiértékelés során
az alábbi diagramok készíthetők el.

| Fájl | Tartalom |
| --- | --- |
| success_rate.png | Sikeres célba érkezések aránya |
| duration.png | Átlagos menetidő |
| path_length.png | Megtett út hossza |
| speed.png | Átlagsebesség |
| clearance.png | Minimális szabad távolság |
| risk.png | Átlagos kockázat |
| uncertainty.png | Átlagos bizonytalanság |
| critical_risk.png | Kritikus állapot aránya |
| collisions.png | Megakadályozott ütközési események |

A diagramok elérési útvonala:

results/diagrams/

## Projektstruktúra

```text
smartshield_ws/
├── src/
│   ├── virtual_obstacle_detector/
│   └── smartshield_sim/
│       ├── launch/
│       │   └── smartshield.launch.py
│       ├── smartshield_sim/
│       │   ├── __init__.py
│       │   ├── world_config.py
│       │   ├── simulator_2d.py
│       │   ├── ray_casting.py
│       │   ├── geometric_lidar.py
│       │   ├── risk_model.py
│       │   ├── risk_estimator.py
│       │   ├── navigation_model.py
│       │   ├── autonomous_navigator.py
│       │   ├── safety_model.py
│       │   ├── motion_controller.py
│       │   ├── visualizer_2d.py
│       │   └── evaluation_node.py
│       ├── resource/
│       ├── package.xml
│       ├── setup.cfg
│       └── setup.py
├── tests/
│   ├── test_lidar.py
│   ├── test_risk_model.py
│   ├── test_navigation.py
│   └── test_safety.py
├── scripts/
│   ├── run_benchmark.sh
│   └── evaluate_results.py
├── results/
│   ├── summary.csv
│   ├── comparison.csv
│   ├── run_*.csv
│   └── diagrams/
├── .gitignore
└── README.md
```

## A működő rendszer bemutatása

![SmartShield szimuláció](docs/images/simulation.png)

## Teljesítménymérési diagramok

### Sikeres célba érkezések aránya

![Sikeresség](results/diagrams/success_rate.png)

### Átlagos menetidő

![Menetidő](results/diagrams/duration.png)

### Megtett út hossza

![Úthossz](results/diagrams/path_length.png)

### Átlagsebesség

![Átlagsebesség](results/diagrams/speed.png)

### Minimális geometriai szabad távolság

![Szabad távolság](results/diagrams/clearance.png)

### Átlagos kockázati érték

![Kockázat](results/diagrams/risk.png)

### Átlagos mérési bizonytalanság

![Bizonytalanság](results/diagrams/uncertainty.png)

### Kritikus kockázati állapot aránya

![Kritikus kockázat](results/diagrams/critical_risk.png)

### Megakadályozott ütközési események

![Ütközési események](results/diagrams/collisions.png)


## Kiinduló projekt

A nagybeadandó alapját a korábban elkészített
virtuális LIDAR és akadályérzékelő csomag adja.

Kisbeadandó:

https://github.com/Cristmax/mol_pw1_lidar

## Licenc

A smartshield_sim ROS 2 csomag licence:
Apache-2.0.

## AI-/LLM-eszközök használata

A projekt tervezése, a Python forráskódok elkészítése,
a hibakeresés, a tesztelés és a dokumentáció megírása
az OpenAI ChatGPT (GPT-6.2 modell) segítségével történt.

A program futtatását és működésének ellenőrzését,
valamint a teljesítményméréseket saját fejlesztési
környezetemben végeztem el.