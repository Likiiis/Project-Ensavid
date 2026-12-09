## Lista części i podłączenie

| Część | Rola | Podłączenie |
|---|---|---|
| Matek F405-Wing V2 | kontroler lotu | zasilanie 9–30 V; pakiet 3S, z nowymi silnikami 4S. Progi baterii są w pliku płatowca (`params/airframes/`): 3S 10,5 / 9,9 V, 4S 14,0 / 13,2 V (ostrzeżenie / krytyczne) |
| Matek M10Q-5883 | GPS (u-blox M10) + kompas QMC5883L | TX/RX → R3/T3 (`SERIAL3`); SDA/SCL → `DA2/CL2` (I2C2); 5 V i GND z płytki |
| Matek ASPD-4525 | pitot, czujnik MS4525 | wtyczka w złącze I2C płytki: `DA2/CL2` (I2C2, razem z kompasem), `ARSPD_BUS=1`; 5 V i GND z płytki |
| RadioMaster RP1 V2 ELRS 2.4 GHz | odbiornik ELRS (CRSF albo MAVLink) | TX odbiornika → R1, RX odbiornika → T1 (`SERIAL1`), 5 V i GND |
| 2× Skystars Jupiter 35A | regulatory | sygnał → wyjście 1 (lewy) i 2 (prawy), zasilanie z padów ESC na FC |
| 2× A2212 1400KV | silniki (do wymiany) | po jednym na stronę, ciągnące: wały i ciąg skierowane do przodu. **Za słabe do pionowego startu**: katalogowo ok. 0,7 kgf na 3S ze śmigłem 8"; pianka (1,25 kg) nie oderwała się przez 40 s `motortest both 100`, czyli realnie poniżej ok. 0,62 kgf na silnik. Następcy w sekcji niżej |
| 2× DIYmore DM 8120MG (20 kg, 270° na 500–2500 µs, cyfrowe) | serwa ogona | wyjście 5 (oś pitch) i 6 (oś yaw), napęd gimbala bezpośrednio. Zakres pracy `SERVOn_TRIM` ±149 µs = ±20° (na tym strojono regulatory), **twardy limit ±25° (±185 µs) w firmware** (łatka `0005`) |

## Silniki do pionowego startu: 4S

Zmienić można tylko silniki i pakiet: śmigła zostają 8" (od osi silnika do burty kadłuba jest 112 mm), ESC Jupiter 35 A
(3–6S, ≤ 30 A na silnik z zapasem), czujnik prądu FC 60 A ciągłe. Na 3S w klasie ok. 60 g ze śmigłem 8" nie ma
wymaganego ciągu przy ≤ 30 A (AT2312 KV1400: 1,05 kgf przy 23 A), na 6S silniki 2807/2808 z 8" biorą 45–75 A. Wybór: **4S**,
pakiet 2200 mAh o niskim oporze (60–75C), ok. +70 g względem 3S.

### Jak liczony jest ciąg (`tools/thrust.py`)

1. Punkt z tabeli producenta przy 100 % gazu na 4S: ciąg T₀, prąd z pakietu I₀, napięcie V₀. Dla silników FPV (tabele
   na 6S) wiersz z ok. 14,9 V na silniku (wypełnienie × napięcie, ok. 60 % na 6S), prąd = moc / 14,9 V.
2. Ciąg i prąd rosną z kwadratem napięcia na silniku (śmigło: T ~ n², P ~ n³; silnik: n ~ V):
   T = T₀·(V/V₀)², I = I₀·(V/V₀)².
3. Oba silniki ciągną z jednego pakietu przez opór R (pakiet z przewodami, 40 mΩ):
   V = V_spocz − 2·R·I₀·(V/V₀)², rozwiązane jako równanie kwadratowe.
4. **Straty zabudowy ×0,90**: tabela producenta zawiera sprawność śmigła, silnika i ESC, ale nie to, czego na hamowni nie
   ma: strumień zaśmigłowy opływa skrzydło i gondolę (−3…6 %), inny ESC (±2–3 %), gęstość powietrza (±3–5 %,
   producenci mierzą zwykle w 25 °C), nagrzany silnik (−1…3 %), rozrzut śmigieł (±3–5 %).
5. Wymóg autopilota: wyuczony gaz zawisu jest obcięty do 0,6875 (`AP_MOTORS_THST_HOVER_MAX`), a `Q_M_SPIN_MAX` 0,95
   przy `Q_M_THST_EXPO` 0,65 daje 91,9 % pełnego ciągu, więc ciąg do ciężaru przy 100 % gazu ≥ 1/(0,6875·0,919) =
   **1,58**. Absolutne minimum do oderwania z odrobiną sterowania to ok. 1,3.

Przykład (AT2312, połowa pakietu, 3,85 V/celę = 15,4 V): V = 13,78 V, T = 1222·(13,78/14,53)²·0,90 = 990 g, aero 1,52 kg:
2·0,990/1,52 = 1,30.

### Kandydaci (zabudowany ciąg, oba silniki na 100 %, pakiet 40 mΩ)

Masy z pakietem 4S szacowane: pianka ok. 1,34 kg (1,25 kg zważone z A2212 i 3S), aero ok. 1,52 kg (model 1,45 kg + pakiet).
Ciąg do ciężaru pełny / połowa / koniec pakietu (4,20 / 3,85 / 3,60 V na celę spoczynkowo):

| Silnik, śmigło | Masa | Ciąg/silnik, prąd (pełny pakiet) | Pianka | Aero | Zawis | Źródło danych |
|---|---|---|---|---|---|---|
| A2212 1400KV, 8×4, **3S** (obecne) | ok. 50 g | 658 g, 15,7 A | 1,05 / 0,90 / 0,79 | 0,91 / 0,77 / 0,68 | — | katalog; pianka nie oderwała się przez 40 s `motortest both 100` |
| T-Motor AT2312 KV1150, APC 8×6 | 60 g | 1158 g, 23,6 A | 1,73 / 1,48 / 1,31 | 1,52 / 1,30 / 1,15 | ok. 4,9 g/W | tabela T-Motora, 100 % na 4S |
| iFlight XING2 2809 1250KV, HQ 8×4×3 | 61 g | 1251 g, 24,7 A | 1,87 / 1,60 / 1,41 | 1,65 / 1,41 / 1,25 | ok. 4,5 g/W | tabela iFlight 6S, interpolowana |
| T-Motor Velox V2808 1300KV, Gemfan 8040-3 | 61 g | 1300 g, 30,4 A | 1,94 / 1,67 / 1,48 | 1,71 / 1,47 / 1,30 | ok. 3,7 g/W | tabela T-Motora 6S, wiersz 60 % |
| SunnySky X2216 KV1100, APC 8×6 | 69 g | 1053 g, 27,3 A | 1,57 / 1,35 / 1,19 | 1,39 / 1,19 / 1,05 | — | tabela SunnySky, 14,8 V |

- **Pianka** spełnia 1,58 z każdym z trzech pierwszych do ok. połowy pakietu.
- **Aero** spełnia 1,58 tylko na pełnym pakiecie, z XING2 albo V2808. Zasady: start pionowy na pakiecie ≥ 4,0 V/celę, wczesne
  przejście do lotu poziomego, lądowanie pionowe przed ok. 3,8 V/celę spoczynkowo. Zapas poprawiają `Q_M_SPIN_MAX` 1,0
  przy DShot (wymóg spada do 1,45) i lżejszy płatowiec (każde 100 g to ok. 0,1 ciągu do ciężaru).
- **V2808**: ok. 30 A na silnik przy pełnym gazie (granica ESC 35 A z zapasem, razem 60 A = limit ciągły czujnika FC);
  śmigło trójłopatowe skraca zawis o ok. 25 % względem AT2312. **XING2** to kompromis ciąg/prąd. **AT2312** najdłuższy zawis,
  najmniejszy zapas.
- Silniki FPV (XING2, V2808) mają zwykle mocowanie 16×16 mm M3 i wał M5 (śmigła z otworem 5 mm, pary CW/CCW), AT2312 wał
  4 mm: sprawdź pasowanie do mocowań na skrzydle przed zakupem.

Zawis aero z AT2312: ok. 65 % gazu, ok. 10,5 A na silnik; pakiet 2200 mAh to ok. 5 min samego zawisu.

**Po montażu zmierz, zamiast szacować**: samolot stoi na ogonie na wadze (śmigła do góry, dociążony i przypięty),
`motortest both 100 --time 5` poda napięcie pod obciążeniem, prąd i opór pakietu. Ciąg z wagi podzielony przez ciąg z tabeli
przy tym napięciu to prawdziwy współczynnik zabudowy; wpisz go i opór do `tools/thrust.py --install … --mohm …` (oraz
zważoną masę `--mass`). Przy przejściu na 4S zmień progi baterii w pliku płatowca (komentarz w `params/airframes/*.param`).
Symulacja (`sim/airframe.json`) liczy z 1,15 kgf na 3S przy 1,45 kg, bez strat zabudowy.

## Sensory na płytce FC

| Element | Szczegóły |
|---|---|
| MCU | STM32F405, 1 MB flash (64 KB zarezerwowane: bootloader, OSD, storage) |
| IMU (SPI1) | MPU6000 **lub** ICM42688 (zależnie od rewizji do weryfikacji po dostaniu fizycznego modelu), auto-detekcja, rotacja YAW_180 jest w hwdef |
| Barometr (I2C) | BMP280 **lub** DPS310, adres 0x76 |
| OSD | analogowe (SPI2), domyślnie włączone - brak potrzeby nie posiadamy kamer |
| Karta SD | SPI3, logi pokładowe - BlackBox NIE bedzie softowo zaimpelemntowany - ogarniczenia FC |
| Pozostałe | buzzer, 2 LED, brak przełącznika bezpieczeństwa, brak kompasu |

## Porty szeregowe

| Piny | UART | `SERIALn` | Użycie w baseline | Uwagi |
|---|---|---|---|---|
| USB | OTG1 | 0 | konfiguracja | |
| R1/T1 | USART1 | 1 | odbiornik RP1 V2: CRSF (profil pilot) lub MAVLink2 460800 (profil laptop) | DMA RX+TX, wymagane przy 460800 |
| – | – | 2 | – | pusty w hwdef |
| R3/T3 | USART3 | 3 | GPS M10Q (115200, auto-config) | DMA RX+TX |
| R4/T4 | UART4 | 4 | wolny (domyślnie GPS2) | brak DMA na RX |
| R5/T5 | UART5 | 5 | wolny | brak DMA na RX |
| R6/T6 | USART6 | 6 | wolny (`SERIAL6_PROTOCOL=-1`) | brak DMA na RX |
| R2 | USART2 | 7 | nieużywany | `SERIAL7` istnieje tylko przy `BRD_ALT_CONFIG=1`; domyślnie R2 to wejście timerowe dla SBUS/PPM, a CRSF/ELRS wymaga prawdziwego UART |

## Wyjścia servo/silniki

Wyjścia 1–10 obsługują PWM i DShot. W jednej grupie wszystkie wyjścia muszą mieć ten sam tryb
(PWM albo DShot): **1/2, 3/4, 5/6, 7/8/9, 10**. Na płytce opisane są M1, M2, S3–S8; S9 to pad lutowniczy,
S10 to pin „LED”.

| Wyjście | Grupa | Funkcja w baseline |
|---|---|---|
| 1 | 1/2 | silnik lewy (`ThrottleLeft`, 73), DShot300 |
| 2 | 1/2 | silnik prawy (`ThrottleRight`, 74), DShot300 |
| 3, 4 | 3/4 | niepodłączone, wyłączone jawnie (`SERVO3/4_FUNCTION=0`): domyślnie w ArduPlane wyjście 3 to gaz |
| 5 | 5/6 | ogon, oś pitch (`Elevator`, 19), PWM |
| 6 | 5/6 | ogon, oś yaw (`Rudder`, 21), PWM |
| 7, 8, 9, 10 | – | wolne |

Silniki (DShot) i serwa (PWM) są w osobnych grupach, więc nic się nie wyklucza.

Regulatory Jupiter 35A: firmware AM32 (decyzja; wg opisu sklepu Rotorama fabrycznie).
Baseline: DShot300 i `SERVO_DSHOT_ESC=1` (AM32). Płytka nie ma dwukierunkowego DShot, więc nie ma telemetrii RPM z ESC.
Kierunek obrotu: `SERVO_BLH_RVMASK` (bez zamiany faz). Zalecane śmigła przeciwbieżne (lewy i prawy silnik w przeciwnych
kierunkach), żeby momenty reakcyjne się znosiły; szczegóły w `docs/wiring.md`, sekcja 3.


## Sterowanie bez lotek - zalozenia z softu

- `RUDDER_ONLY=1`: stabilizację przechyłu (FBWA, RTL…) wykonuje ster kierunku, czyli oś yaw ogona (wyjście 6).
  Drążek **roll musi trafiać na CH4** (`RCMAP_YAW`), robi to miks w nadajniku; drążek yaw jest wtedy ignorowany.
- `RUDD_DT_GAIN` (domyślnie 20 % w baseline): różnica ciągu lewy/prawy proporcjonalna do wychylenia steru,
  przy pełnym wychyleniu ±(0,5 × gain) gazu. To jedyny natywny różnicowy ciąg w ArduPlane i działa tylko od steru.
- Fizyka: różnica ciągu lewy/prawy i ogon w osi yaw dają moment **yaw**, nie roll. Przechył powstaje wtórnie:
  odchylenie nosa daje ślizg (wiatr od boku), a ślizg przez **wznios skrzydła** (współczynnik `cl_beta`) daje przechył
  w stronę skrętu. Dochodzi do tego mniejszy efekt: szybsze skrzydło zewnętrzne w skręcie ma więcej nośności (`cl_r`).
  Bez wzniosu samolot tylko by się ślizgał płasko i FBWA nie utrzymałby przechyłu. Tak samo działa to w modelu symulacji
  (`docs/simulation.md`, „Charakterystyki aerodynamiczne”): przy szacunkowym `cl_beta` FBWA trzyma przechył do 30°.
  Wniosek dla płatowca: skrzydło musi mieć wyraźny wznios (typowo 5–10° na stronę w modelach bez lotek), a ogon
  wystarczająco dużą powierzchnię pionową. Ile dokładnie, policzy AVL z prawdziwej geometrii.
- Pitch: oś pitch ogona jako `Elevator`

## Zasilanie i pomiar
- Pomiar prądu: ADC `PC1`, pin `11`. Strona ArduPilota pisze, że `BATT_AMP_PERVLT` trzeba ustawić ręcznie. Baseline ustawia
  go jawnie na 31,7 (skala czujnika wg Matek, to samo co `HAL_BATT_CURR_SCALE` w hwdef 4.7.1), więc po wgraniu baseline
  wartość jest właściwa. Mimo to skalibruj go pomiarem pod obciążeniem (`docs/bring-up.md` sekcja 3), bo od niego zależy
  failsafe baterii z kompensacją spadku napięcia.
- Serwa (dane z czasu, gdy w projekcie były JX PDI-6221MG; DM 8120MG sprawdź w karcie producenta): producent nie podaje prądu blokady. Sklep podaje ok. 0,75 A pod obciążeniem przy 4,8 V
  i 0,95 A przy 6 V; serwa 20 kg tej klasy przy blokadzie biorą zwykle 2–3 A. Dwa zablokowane naraz mogą więc zbliżyć się
  do 5 A ciągłych BEC `Vx`. Zmierz: zasilacz laboratoryjny 5 V, serwo zablokowane na krótko o ogranicznik. Unikaj
  ciągłego dociskania ogona do mechanicznego ogranicznika (ustaw `SERVO5/6_MIN/MAX` tak, żeby serwo nie pracowało na oporze).
- RSSI / analogowy airspeed: `PC5`, pin `15` (nieużywane, pitot jest cyfrowy po I2C).

## Funkcje wycięte z buildu `MatekF405-Wing` (4.7.1)

Brak: Lua scripting, mount/gimbal, ICE/EFI, optical flow, ADS-B, EKF2, proximity, parachute, winch.
Są: EKF3, QuadPlane, airspeed (MS4525/MS5525/SDP3X/ASP5033/analog), CRSF/SBUS/IBUS/SUMD/GHST, fence, rally,
soaring, logowanie na SD. Pełna lista: `features.txt` obok firmware na firmware.ardupilot.org.
`tools/check_params.py` odrzuca parametry niedostępnych funkcji.
