# Dwa tryby sterowania: z pilota i z laptopa

Sprzęt: **RadioMaster Pocket** (wbudowany moduł ELRS 2.4 GHz na ESP32, z Backpackiem WiFi) i **RadioMaster RP1 V2**
(ESP8285) na `R1/T1` (`SERIAL1`). Oba układy obsługują tryb MAVLink w ELRS (wg listy sprzętu ExpressLRS;
Backpack w Pocket wg pliku sprzętowego `Radiomaster Zorro.json`, którego używa Pocket).

Okablowanie jest **takie samo** w obu trybach. Różnią się tylko:
1. tryb łącza ELRS (*Link Mode*) w Pocket,
2. profil parametrów wczytany po `params/baseline.param`.

## Porównanie

| | Z pilota | Z laptopa |
|---|---|---|
| Link Mode ELRS | Normal | MAVLink |
| Profil parametrów | `params/profiles/pilot-crsf.param` | `params/profiles/laptop-mavlink.param` |
| `SERIAL1` | CRSF (`SERIAL1_PROTOCOL=23`) | MAVLink2, 460800 (`SERIAL1_PROTOCOL=2`, `SERIAL1_BAUD=460`) |
| Drążki do FC | CRSF | `RC_CHANNELS_OVERRIDE` (wysyła je odbiornik) |
| Telemetria w Pocket | czujniki CRSF w EdgeTX | MAVLink zamieniany na czujniki CRSF w EdgeTX; Yaapu od ELRS v4 |
| Laptop | tylko USB do FC, na ziemi | WiFi z Backpacka Pocket, UDP 14550, na ziemi i w locie |
| Co robi laptop | konfiguracja, logi | to samo + podgląd na żywo, zmiana trybów, misje AUTO, GUIDED („leć tutaj”), parametry |
| Failsafe | utrata RC | utrata RC + utrata laptopa (`FS_GCS_ENABL=1` → RTL) |

## Co znaczy „sterowanie z laptopa”

- **Pocket musi być włączony.** To on jest nadajnikiem, przez który laptop rozmawia z samolotem. Samym laptopem,
  bez Pocket, w tej konfiguracji się nie poleci.
- **Laptop wydaje polecenia, pilot zostaje pilotem bezpieczeństwa.** Z laptopa: tryby, misje, punkt GUIDED, parametry,
  uzbrajanie. Drążki i przełącznik trybów (CH6) działają nadal. ArduPilot zmienia tryb przy **ruchu** przełącznika,
  więc żeby przejąć sterowanie, przestaw CH6 (np. na MANUAL lub FBWA).
- **Bez joysticka w stacji naziemnej.** Odbiornik ELRS sam wysyła drążki Pocket jako `RC_CHANNELS_OVERRIDE`
  z identyfikatorem systemu 255, takim samym jak domyślna stacja naziemna (`MAV_GCS_SYSID`). Joystick w Mission Plannerze
  wysyłałby drugi strumień tych samych kanałów i oba by ze sobą walczyły.

## Konfiguracja Pocket (raz)

1. Firmware: Pocket i RP1 V2 co najmniej ELRS 3.5 (aktualnie 4.1), Backpack co najmniej 1.5. Ten sam bind phrase.
2. Kanały w EdgeTX: CH1 – (nieużywany przez FC), **CH2 pitch, CH3 gaz, CH4 roll** (wymóg `RUDDER_ONLY`),
   **CH5 przełącznik 2-pozycyjny uzbrajania** (~1000 rozbrojony, ~2000 uzbrojony), **CH6 przełącznik 3-pozycyjny trybów**.
3. Tryb przełączników (*Switch Mode*): Hybrid. CH5 jest w nim zawsze dwupozycyjny, dlatego tryby lotu są na CH6.
4. Tryb MAVLink: w skrypcie ELRS ustaw *Link Mode* na MAVLink. Zmiana działa tylko wtedy, gdy odbiornik jest wyłączony
   (brak połączenia). W ELRS v4 protokół odbiornika przestawia się sam; w v3: *Other Devices* → RP1 → *Serial Protocol* MAVLink.
   Potem *Backpack* → *Telemetry* → WiFi. **Nie** włączaj ręcznie *Enable Backpack WiFi*: to tryb aktualizacji firmware.
5. Powrót do pilota: *Link Mode* Normal (też przy wyłączonym odbiorniku).
6. Packet rate w trybie MAVLink (zalecenia ELRS dla 2.4 GHz): do pobierania parametrów i wgrywania misji F1000 lub 333Hz Full,
   do lotu 333Hz Full albo 250Hz (większy zasięg). Ratio telemetrii jest wtedy wymuszone na 1:2.

## Przełączanie profilu na FC

1. FC przez USB, na ziemi, **śmigła zdjęte**.
2. Wczytaj `params/profiles/<profil>.param` (Mission Planner: *Config → Full Parameter List → Load from file → Write Params*).
   Oba profile ustawiają te same parametry, więc każdy nadpisuje drugi; sprawdza to `tools/check_params.py`.
3. Restart FC (`SERIAL1_*` i `MAV2_*` wymagają restartu).
4. Ustaw *Link Mode* w Pocket zgodnie z profilem.
5. Sprawdź drążki w *Radio Calibration*, telemetrię i failsafe (sekcja niżej).

Jeśli tryb łącza i profil się nie zgadzają, FC nie dostaje drążków i nie przejdzie testów przed uzbrojeniem.

## Połączenie laptopa (tryb MAVLink)

- WiFi: sieć `ExpressLRS TX Backpack XXXXXX`, hasło `expresslrs`, Backpack ma adres 10.0.0.1 (tryb AP).
  Zasięg 5–10 m liczy się **od Pocket do laptopa**, nie do samolotu; laptop musi być przy pilocie.
- Mission Planner: lista połączeń → UDP → Connect → port **14550**.
- QGroundControl: UDP z automatycznym połączeniem (domyślnie włączone).
- Zapora sieciowa nie może blokować UDP.
- Własny kod (Python, `pymavlink`): `mavutil.mavlink_connection('udpin:0.0.0.0:14550')`. Żeby jednocześnie działał
  Mission Planner i skrypt, potrzebny jest rozdzielacz, np.
  `mavproxy.py --master=udpin:0.0.0.0:14550 --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14552`
  (każdy program na swoim porcie).
- Przepustowość przy 333Hz Full: ok. 1,5 kB/s w dół i 0,7 kB/s w górę (wg ELRS). Pełną listę parametrów wygodniej
  pobierać przez USB.

## Failsafe: testy na ziemi (bez śmigieł)

Profil **pilot**:
- [ ] wyłącz Pocket → failsafe RC (`FS_SHORT_ACTN`, po `FS_LONG_TIMEOUT` → `FS_LONG_ACTN` = RTL).

Profil **laptop**:
- [ ] wyłącz Pocket → łącze znika, drążki wygasają po `RC_OVERRIDE_TIME`, oczekiwany failsafe RC. Ta ścieżka jest rzadziej
      używana niż CRSF, więc **koniecznie** sprawdź, że failsafe faktycznie się włącza.
- [ ] rozłącz laptop od WiFi Pocket (Pocket włączony) → po `FS_LONG_TIMEOUT` (5 s) failsafe stacji naziemnej → RTL.
      Sprawdź, że ruchem CH6 odzyskujesz sterowanie.
- [ ] Failsafe stacji naziemnej zaczyna działać dopiero po pierwszym heartbeacie z laptopa. Bez podłączonego laptopa
      jest nieaktywny.
- ArduPilot ostrzega, że failsafe stacji naziemnej może uruchomić silnik na ziemi. Chroni przed tym `ARMING_REQUIRE=1`
  (rozbrojony samolot nie kręci silnikami), więc nie zostawiaj go uzbrojonego.

## Ograniczenia

- Jedno łącze na RC i telemetrię: utrata ELRS to utrata obu naraz.
- WiFi Backpacka ma zasięg kilku metrów.
- W trybie MAVLink ELRS wymusza ratio 1:2 i tryb przełączników Hybrid albo 16ch/2.
