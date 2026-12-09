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

## Silniki do pionowego startu: 2× T-Motor AT2312 Long Shaft KV1150 na 4S

Zmienić można tylko silniki i pakiet: śmigła zostają 8" (od osi silnika do burty kadłuba jest 112 mm), ESC Jupiter 35 A
(3–6S). Na 3S w klasie ok. 60 g ze śmigłem 8" nie da się uzyskać wymaganego ciągu przy ≤ 30 A (AT2312 KV1400: 1,05 kgf
przy 23 A); na 6S prąd silników 2807 przekracza możliwości ESC 35 A. Wybór: **4S**.

| | Wymaganie | AT2312 KV1150, APC 8×6, 4S (tabela T-Motora) |
|---|---|---|
| ciąg statyczny na silnik | **≥ 1,2 kgf** (1,6 × ok. 1,52 kg / 2) | **1222 g** przy 100 % (14,5 V) |
| prąd przy pełnym gazie | **≤ 30 A** na silnik (ESC 35 A, czujnik FC 60 A ciągłe) | 22,4 A |
| moc | ≥ 300 W (teoria pędu, sprawność śmigła ok. 0,6, napędu ok. 0,78) | 326 W (sprawność łączna wg tabeli 0,45) |
| masa | jak A2212 | 60 g z przewodami |

Do tego pakiet 4S 2200 mAh o niskim oporze (60–75C), ok. +70 g względem 3S, i para śmigieł przeciwbieżnych 8×6
(np. APC 8×6E / 8×6EP). Alternatywa: SunnySky X2216 KV1100 (69 g, 1200 g przy 28 A na 4S z 8×6, bliżej limitu prądu).
Przed zakupem sprawdź rozstaw otworów mocowania i wał (AT2312: 4 mm).

**Ciąg do ciężaru przy pełnym gazie** (oba silniki z jednego pakietu, opór pakietu z przewodami 40 mΩ, ciąg i prąd
skalowane z kwadratem napięcia; masy szacowane z pakietem 4S: pianka ok. 1,34 kg, aero ok. 1,52 kg):

| Pakiet (V/celę spoczynkowo) | Napięcie pod obciążeniem | Ciąg na silnik | Pianka | Aero |
|---|---|---|---|---|
| 4,20 | 14,9 V | ok. 1290 g | 1,92 | 1,69 |
| 4,00 | 14,3 V | ok. 1180 g | 1,76 | 1,55 |
| 3,85 | 13,8 V | ok. 1100 g | 1,64 | 1,45 |
| 3,60 | 13,0 V | ok. 970 g | 1,45 | 1,28 |

Minimum do zawisu ok. 1,3; ok. 1,6 wynika z ArduPilota: wyuczony gaz zawisu jest obcięty do 0,6875
(`AP_MOTORS_THST_HOVER_MAX`, czyli 1,45), a `Q_M_SPIN_MAX` 0,95 daje ok. 92 % pełnego ciągu (1,45 / 0,92 ≈ 1,58 z pomiaru
`motortest both 100`). Pianka mieści się w tym przez ok. 3/4 pakietu. **Aero tylko na początku pakietu**: start pionowy
przy ≥ 4,0 V/celę, wczesne przejście do lotu poziomego, lądowanie pionowe przed ok. 3,8 V/celę spoczynkowo.

Zawis: pianka ok. 55–60 % gazu (ok. 9 A na silnik), aero ok. 65 % (ok. 10,5 A na silnik); pakiet 2200 mAh to ok. 5 min
samego zawisu aero. Po montażu zmierz ciąg na wadze (`motortest both 100 --time 5`: podaje spadek napięcia i opór
pakietu) i zważ aero. Przy przejściu na 4S zmień progi baterii w pliku płatowca (komentarz w `params/airframes/*.param`).
Symulacja (`sim/airframe.json`) liczy z 1,15 kgf na 3S przy 1,45 kg: ten sam ciąg do ciężaru co nowe silniki na 4S.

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
