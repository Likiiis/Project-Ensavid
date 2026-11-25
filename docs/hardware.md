## Lista części i podłączenie

| Część | Rola | Podłączenie |
|---|---|---|
| Matek F405-Wing V2 | kontroler lotu | zasilanie 9–30 V; pakiet 3S (progi baterii w baseline: 10,5 V ostrzeżenie, 9,9 V krytyczne) |
| Matek M10Q-5883 | GPS (u-blox M10) + kompas QMC5883L | TX/RX → R3/T3 (`SERIAL3`); SDA/SCL → `DA2/CL2` (I2C2); 5 V i GND z płytki |
| Matek ASPD-4525 | pitot, czujnik MS4525 | SDA/SCL → `DA1/CL1` (I2C1, razem z barometrem płytki), `ARSPD_BUS=0`; 5 V i GND z płytki |
| RadioMaster RP1 V2 ELRS 2.4 GHz | odbiornik ELRS (CRSF albo MAVLink) | TX odbiornika → R1, RX odbiornika → T1 (`SERIAL1`), 5 V i GND |
| 2× Skystars Jupiter 35A | regulatory | sygnał → wyjście 1 (lewy) i 2 (prawy), zasilanie z padów ESC na FC |
| 2× A2212 1400KV | silniki (do wymiany) | po jednym na stronę, ciągnące: wały i ciąg skierowane do przodu. **Za słabe do pionowego startu**: ok. 0,7 kgf na 3S ze śmigłem 8", czyli ciąg do ciężaru ok. 1,0. Wymaganie dla nowych w sekcji niżej |
| 2× DIYmore DM 8120MG (20 kg, 270°, cyfrowe; ze zdjęcia na stole, wcześniej w dokumentacji JX PDI-6221MG) | serwa ogona | wyjście 5 (oś pitch) i 6 (oś yaw). Przy domyślnym zakresie wyjścia 1100–1900 µs serwo obraca się o część swoich 270°; liczy się kąt na gimbalu: model i wzmocnienia zakładają ±20° przy 1100/1900 µs |

## Wymaganie dla silników (tailsitter: pionowy start i lądowanie na ogonie)

Zmienić można tylko silniki: śmigła zostają 8" (od osi silnika do burty kadłuba jest 112 mm), ESC Jupiter 35 A, bateria 3S.
Do zawisu z zapasem na sterowanie potrzeba ciągu do ciężaru co najmniej 1,6 (ArduPilot zaleca zawis przy ok. połowie gazu).

| | Wartość | Skąd |
|---|---|---|
| ciąg statyczny na silnik | **≥ 1,15 kgf** na 3S ze śmigłem 8×4–8×4,5 | 1,6 × ok. 1,45 kg (z cięższymi silnikami) / 2 |
| prąd przy pełnym gazie | **≤ 30 A** na silnik | ESC 35 A z zapasem; razem ok. 56 A, poniżej 60 A ciągłych czujnika prądu FC |
| moc | ≥ 300 W | teoria pędu dla śmigła 8" (sprawność śmigła ok. 0,6, napędu ok. 0,78) |
| KV | ok. 1500–1700 | ok. 14 000 obr/min pod obciążeniem na 3S |

Sprawdzaj w tabeli testów producenta dla śmigła 8" na 3S. Prąd w zawisie ok. 27 A łącznie: pakiet 2200 mAh to ok. 4 minuty
samego zawisu (przejścia trwają sekundy, lot poziomy bierze ok. 7 A). Symulacja (`sim/airframe.json`) liczy z tym wymaganiem.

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
