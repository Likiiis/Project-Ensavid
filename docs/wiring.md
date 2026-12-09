# Połączenia sprzętowe: lista przewód po przewodzie

Źródła: strony produktowe Matek (F405-Wing, M10Q-5883, ASPD-4525), strona ArduPilota o płytce, `hwdef.dat`.
Opis padów FC pochodzi ze strony **F405-Wing** (nie V2): przed lutowaniem porównaj z nadrukiem na swojej płytce
i z instrukcją V2. Kolumna „Źródło” mówi, skąd wzięto dany wiersz.

Oznaczenia padów FC: `VBAT`, `GND`, `5V`, `Vx` (BEC serw), `DA1/CL1`, `DA2/CL2` (I²C = SDA/SCL), `R1/T1` … `R6/T6` (UART),
`M1`, `M2`, `S3` … `S8` (wyjścia), `S9`, `LED`, `BUZ`. **Wszystkie masy (GND) są wspólne.**

## 1. Zasilanie

| # | Od | Do | Uwagi | Źródło |
|---|---|---|---|---|
| Z1 | Akumulator 3S (z nowymi silnikami 4S), **+** | FC `VBAT` (wejście PDB, 9–30 V) | przekrój i złącze dobierz do prądu szczytowego, patrz sekcja 8 | Matek |
| Z2 | Akumulator 3S (4S), **−** | FC `GND` | | Matek |
| Z3 | FC pad zasilania ESC nr 1 (**+**/**−**) | ESC #1 (silnik lewy) | cały prąd silników płynie przez czujnik płytki: patrz sekcja 8 | Matek, decyzja |
| Z4 | FC pad zasilania ESC nr 2 (**+**/**−**) | ESC #2 (silnik prawy) | j.w. | Matek, decyzja |
| Z5 | FC `5V` (BEC 5 V, 2 A ciągłe) | GPS M10Q-5883 `5V`, pitot ASPD-4525 `5V`, odbiornik RP1 V2 `5V` | pady `5V` dostają zasilanie tylko z akumulatora, nie z USB | ArduPilot, Matek |
| Z6 | FC `Vx` (BEC serw, 5 A ciągłe) | zasilanie obu serw DM 8120MG (przewód czerwony) | serwa na **5 V**, czyli domyślne ustawienie `Vx`: zworek 6 V / 7,2 V nie ruszać | Matek, decyzja |
| Z7 | ESC #1 i #2, kabel sygnałowy | tylko sygnał + masa do FC | Jupiter 35A nie ma BEC (wg sklepu), więc nie ma czerwonego przewodu 5 V do odłączania; jeśli jest, nie podłączaj go | sklep, dobra praktyka |

## 2. Sygnały

### 2.1 Czujniki i odbiornik

| # | Od (urządzenie · pin) | Do (FC · pad) | Sygnał | Parametry w baseline | Źródło |
|---|---|---|---|---|---|
| S1 | M10Q-5883 `TX` | `R3` | UART3 RX FC | `SERIAL3_PROTOCOL=5`, `SERIAL3_BAUD=115` | Matek |
| S2 | M10Q-5883 `RX` | `T3` | UART3 TX FC | `GPS1_TYPE=1` (auto) | Matek |
| S3 | M10Q-5883 `DA` | `DA2` | I²C SDA, kompas QMC5883L | kompas wykrywa się sam, `COMPASS_ORIENT=0` | Matek |
| S4 | M10Q-5883 `CL` | `CL2` | I²C SCL, kompas QMC5883L | | Matek |
| S5 | ASPD-4525 `SDA` | `DA2` (złącze I2C płytki) | I²C2 SDA, pitot MS4525 | `ARSPD_TYPE=1`, `ARSPD_USE=1` | jak podłączone |
| S6 | ASPD-4525 `SCL` | `CL2` (złącze I2C płytki) | I²C2 SCL, pitot MS4525 | `ARSPD_BUS=1` (I2C2) | hwdef, jak podłączone |
| S7 | RP1 V2 `TX` | `R1` | odbiornik → FC (CRSF albo MAVLink) | zależnie od profilu: `SERIAL1_PROTOCOL=23` (pilot) lub `=2` (laptop) | ELRS |
| S8 | RP1 V2 `RX` | `T1` | FC → odbiornik (telemetria) | | ELRS |

Złącza producenta: M10Q-5883 ma JST-GH-6P (`5V`, `RX`, `TX`, `CL`, `DA`, `G`), ASPD-4525 ma JST-GH-4P (`5V`, `SCL`, `SDA`, `GND`).
Kompas i pitot są oba na I2C2 (`DA2/CL2`): pitot przez złącze I2C płytki. Usterka jednego przewodu może zablokować
magistralę obu; `DA1/CL1` (I2C1, razem z barometrem płytki) zostają wolne jako zapasowe.
Odbiornik jest na UART1, bo ma DMA na odbiorze: tryb MAVLink w ELRS pracuje z prędkością 460800 i ELRS zaleca port z DMA.
To samo okablowanie służy obu trybom sterowania (`docs/control-modes.md`).

Adresy: I2C2 – kompas QMC5883L `0x0D` i pitot MS4525 `0x28`; I2C1 – barometr na płytce `0x76`. Żadne się nie kolidują.
Numer magistrali w ArduPilocie wynika z `I2C_ORDER I2C1 I2C2` w hwdef: bus 0 = I2C1 (`DA1/CL1`), bus 1 = I2C2 (`DA2/CL2`).

### 2.2 Wyjścia: regulatory i serwa

| # | Od (FC · pad) | Do | Sygnał | Parametry w baseline | Źródło |
|---|---|---|---|---|---|
| O1 | `M1` (wyjście 1) + `GND` | ESC #1 (silnik lewy), kabel sygnałowy | DShot300 | `SERVO1_FUNCTION=73` (ThrottleLeft) | założenie |
| O2 | `M2` (wyjście 2) + `GND` | ESC #2 (silnik prawy) | DShot300 | `SERVO2_FUNCTION=74` (ThrottleRight) | założenie |
| – | `S3`, `S4` (wyjścia 3, 4) | nic | – | `SERVO3_FUNCTION=0`, `SERVO4_FUNCTION=0` (domyślnie wyjście 3 byłoby gazem) | decyzja |
| O5 | `S5` (wyjście 5) | serwo DM #1, przewód sygnałowy (żółty/biały) | PWM, oś pitch | `SERVO5_FUNCTION=19` (Elevator) | założenie |
| O6 | `S6` (wyjście 6) | serwo DM #2, przewód sygnałowy | PWM, oś yaw | `SERVO6_FUNCTION=21` (Rudder) | założenie |

Dla silników: `SERVO_BLH_MASK=3` (wyjścia 1–2) i `SERVO_BLH_OTYPE=5` (DShot300). Wyjścia 1–2, 3–4 i 5–6 to osobne grupy timerów:
silniki (DShot) i serwa (PWM) się nie wykluczają. Masa serw: z szyny serw, wspólna z `GND` FC.

### 2.3 Pomiar baterii (na płytce, bez przewodów)

`BATT_MONITOR=4`, `BATT_VOLT_PIN=10`, `BATT_CURR_PIN=11`, `BATT_VOLT_MULT=11`, `BATT_AMP_PERVLT=31.7`. Wartości zgodne ze specyfikacją Matek
(dzielnik napięcia 1:10, czujnik prądu skala 317, czyli 31.7 A/V).

## 3. Regulator → silnik (3 fazy)

| # | Od | Do | Rola | Uwagi |
|---|---|---|---|---|
| M1 | ESC #1 (3 przewody fazowe) | A2212 #1 | lewa strona, ciągnący, wał do przodu | |
| M2 | ESC #2 | A2212 #2 | prawa strona, ciągnący, wał do przodu | |

Oba silniki muszą dawać **ciąg do przodu**. Śmigła przeciwbieżne w ustalonym układzie: patrząc od tyłu lewy przeciwnie do
wskazówek zegara, prawy zgodnie (uzasadnienie w sekcji 7). Przy równym gazie momenty reakcyjne się wtedy znoszą.
Kierunek obrotu zmienia się zamianą dowolnych dwóch faz albo bez lutowania: bit danego wyjścia w `SERVO_BLH_RVMASK`
(komenda DShot do AM32: 1 = wyjście 1, 2 = wyjście 2). Śmigło musi pasować do kierunku obrotu (oznaczenie R/CCW na śmigle).

## 4. Połączenia mechaniczne

| # | Od | Do | Uwagi |
|---|---|---|---|
| K1 | serwo DM #1 (z O5) | oś pitch ogona | serwo 270°; `SERVO5_TRIM` = położenie, w którym ster stoi prosto, `MIN/MAX` = TRIM ∓149 µs (±20°); firmware nie wypuści więcej niż ±185 µs (±25°) |
| K2 | serwo DM #2 (z O6) | oś yaw ogona | j.w. (`SERVO6_MIN/MAX`) |

## 5. Piny wolne

`R4/T4` (UART4, domyślnie GPS2), `R5/T5` (UART5), `R6/T6` (UART6, w baseline wyłączony), `R2`/`SBUS` (wejście RC SBUS/PPM, w baseline nieużywane, bo odbiornik jest na UART1),
`S3`, `S4` (wyjścia 3–4, grupa timerów 3/4), `S7`, `S8`, `S9` (pad), `LED` (wyjście 10), `BUZ` (buzzer), pad RSSI, `3V3` (BEC 3,3 V, 500 mA).

## 6. Ostatnia kontrola przed pierwszym zasileniem

- [ ] Polaryzacja akumulatora i padów ESC sprawdzona omomierzem/multimetrem, zwarcia `VBAT`–`GND` brak.
- [ ] Zworka `Vx` w pozycji domyślnej (5 V), zmierz napięcie na szynie serw przed podłączeniem serw.
- [ ] Silniki **bez śmigieł**.
- [ ] Wszystkie masy wspólne, żaden czerwony przewód BEC z ESC nie trafia do FC.
- [ ] GPS/kompas strzałką do przodu (w ArduPilocie rotacja kompasu „None”, przy strzałce FC też do przodu).

## 7. Rozmieszczenie w płatowcu (model CAD `Drone_assembly_hullA_v2`)

Wymiary z modelu: kadłub to rura Ø80 mm (w środku ok. 74 mm), skrzydło 900 × 180 mm z rurką węglową 16 mm na ok. 30 % cięciwy,
silniki 152 mm od osi kadłuba na wysokości jego osi, ogon (stożek z usterzeniem H) na przegubie ok. 30 cm za skrzydłem.

| Element | Gdzie | Dlaczego |
|---|---|---|
| FC, odbiornik | w kadłubie, przy skrzydle | krótko do padów ESC i do serwa w kadłubie |
| ESC | w kadłubie przy FC (zalecane): przewody zasilania z padów krótkie, do silników idą 3 fazy (~17 cm, skręcone) przez skrzydło. Albo w gondolach silników: wtedy zasilanie ma ~20 cm, dodaj na wejściu każdego ESC kondensator low-ESR 220–470 µF / 25 V | długie przewody zasilania ESC dają szpilki napięcia przy DShot i szybkich zmianach gazu |
| GPS z kompasem | na grzbiecie kadłuba nad skrzydłem albo tuż za nim, strzałką do przodu | ≥10 cm od serwa w kadłubie (tył kadłuba) i od przewodów zasilania silników |
| antena RP1 | z dala od rurki węglowej dźwigara, najlepiej pionowo w tylnej części kadłuba | węgiel ekranuje 2,4 GHz; obudowa z tworzywa nie |
| pitot | w czubku nosa, w osi kadłuba; rurki silikonowe do ASPD-4525, I²C (złącze I2C, `DA2/CL2`) ~20 cm | nos jest w czystym powietrzu, śmigła są na skrzydłach |
| przewód serwa ogona | przez przegub z luźną pętlą i odciążeniem, przedłużka ~40 cm skręcona | ogon się porusza; przy 1–2 A spadek na 0,4 m przewodu 26 AWG to ok. 0,2 V |

**Kierunki obrotu silników (ważne dla sterowania).** Patrząc od tyłu: **lewy silnik przeciwnie do wskazówek zegara, prawy zgodnie**
(prawy ze zwykłym śmigłem, lewy ze śmigłem odwrotnym „R”). Przy różnicy ciągu (lewy szybciej przy skręcie w prawo) moment
reakcyjny śmigieł przechyla wtedy samolot w tę samą stronę, w którą skręca. Przy odwrotnych kierunkach działałby przeciwko.
Ustawia się to w AM32 albo bitami `SERVO_BLH_RVMASK` (1 = wyjście 1, 2 = wyjście 2); sprawdź `ensavid groundtest` i patrząc na śmigła.

Śmigła maksymalnie 8" (od osi silnika do burty kadłuba jest 112 mm). Symulacja liczy z 8" (`sim/airframe.json`).

## 8. Uwagi i ryzyka

- **Prąd przez płytkę.** Oba ESC są zasilane z padów płytki, więc cały prąd silników płynie przez jej czujnik, który ma wg Matek
  **60 A ciągłe, 104 A szczyt**. Dwa A2212 1400KV na 3S biorą typowo po 10–20 A przy pełnym gazie (zależy od śmigła), czyli razem
  wyraźnie poniżej 60 A; dwa AT2312 KV1150 na 4S z 8×6 ok. 2 × 22–24 A (ok. 48 A na świeżym pakiecie). Zmierz pobór wattomierzem przy pełnym gazie obu silników i nie przekraczaj 35 A na regulator.
  Plus: odczyt prądu i mAh z FC obejmuje cały napęd.
- **Kompas blisko mocy.** Producent zaleca ≥10 cm od przewodów zasilających, ESC, silników i żelaza. Przy silnikach na skrzydłach i przewodach mocy w kadłubie montuj moduł GPS daleko od okablowania mocy.
- **BEC serw.** `Vx` daje do 5 A ciągłych przy 5 V. Prąd chwilowy dwóch serw 20 kg (DM 8120MG) pod obciążeniem sprawdź w karcie producenta.
- **I²C.** Pitot jest na tej samej magistrali co kompas (I2C2): zwarcie albo silne zakłócenia na jednym przewodzie mogą wyłączyć
  oba. Przewody prowadź krótko i z dala od przewodów mocy. Jeśli pitot się nie wykrywa (`MS4525[n]: no sensor found`),
  sprawdź, czy `ARSPD_BUS` pasuje do padów (bus 0 = `DA1/CL1`, bus 1 = `DA2/CL2` i złącze I2C), potem zasilanie 5 V
  przy starcie (tylko z akumulatora) i zamianę SDA/SCL.
- **Zasilanie z USB.** Pady `5V` nie dostają zasilania z USB, więc GPS, pitot i odbiornik działają dopiero po podłączeniu akumulatora (z ArduPilota).
