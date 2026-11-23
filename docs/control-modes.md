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
| Failsafe | utrata RC → RTL | utrata łącza ELRS → RTL (przez `FS_GCS_ENABL=1`); utrata samego laptopa nic nie robi |

## Co znaczy „sterowanie z laptopa”

- **Pocket musi być włączony.** To on jest nadajnikiem, przez który laptop rozmawia z samolotem. Samym laptopem,
  bez Pocket, w tej konfiguracji się nie poleci.
- **Laptop wydaje polecenia, pilot zostaje pilotem bezpieczeństwa.** Z laptopa: tryby, misje, punkt GUIDED, parametry,
  uzbrajanie. Drążki i przełącznik trybów (CH6) działają nadal. ArduPilot zmienia tryb przy **ruchu** przełącznika,
  więc żeby przejąć sterowanie, przestaw CH6 (np. na MANUAL lub FBWA).
- **Bez joysticka w stacji naziemnej.** Odbiornik ELRS sam wysyła drążki Pocket jako `RC_CHANNELS_OVERRIDE`
  z identyfikatorem systemu 255, takim samym jak domyślna stacja naziemna (`MAV_GCS_SYSID`). Joystick w Mission Plannerze
  wysyłałby drugi strumień tych samych kanałów i oba by ze sobą walczyły.

## Pocket i RP1 od zera (firmware ELRS)

Obie strony dostają tę samą wersję ExpressLRS i ten sam *binding phrase* wpisany przy wgrywaniu, więc łączą się same,
bez bindowania. Stan z listopada 2026: ExpressLRS **4.1.0** (nie łączy się z 3.x), ExpressLRS Configurator 1.8.5.

1. Configurator na Fedorę: `expresslrs-configurator-1.8.5.x86_64.rpm` z GitHuba (ExpressLRS/ExpressLRS-Configurator,
   *Releases*), `sudo dnf install ./expresslrs-configurator-1.8.5.x86_64.rpm`; albo Flatpak `org.expresslrs.ExpressLRSConfigurator`.
2. Wspólne opcje dla obu: wersja 4.1.0, *Regulatory domain* taka sama po obu stronach (w Polsce formalnie
   `EU_CE_2400`, LBT; `ISM_2400` to zakres ISM bez LBT), własny *binding phrase*.
3. Pocket: w radiu SYS → *Hardware* → *Serial ports* → **USB-VCP: CLI**, kabel USB, w radiu wybierz *USB Serial (VCP)*.
   W Configuratorze: *RadioMaster 2.4 GHz* → **RadioMaster Pocket Internal 2.4GHz TX**, metoda **EdgeTXPassthrough** → *Flash*.
4. RP1: zasil odbiornik (FC po USB) przy wyłączonym Pocket i odczekaj ok. 60 s, aż dioda zacznie szybko migać (WiFi).
   Laptop do sieci `ExpressLRS RX` (hasło `expresslrs`). W Configuratorze: **RadioMaster RP1 2.4GHz RX**, metoda **WiFi** → *Flash*
   (albo zbuduj plik i wgraj go na stronie `http://10.0.0.1`).
5. Skrypt Lua: od ELRS 4.0 jeden `elrs.lua`, niezależny od wersji firmware, do `/SCRIPTS/TOOLS/` na karcie radia
   (przycisk Lua w Configuratorze: *ExpressLRS Lua* dla EdgeTX 2.12.1+, *Legacy script* dla EdgeTX 2.11 i starszych).
6. Sprawdzenie: oba włączone, dioda RP1 świeci ciągle; skrypt ExpressLRS pokazuje u góry `4.1.0` i domenę.

## Konfiguracja Pocket (raz)

1. Firmware: jak w sekcji wyżej (do trybu MAVLink potrzeba ELRS co najmniej 3.5 i Backpacka co najmniej 1.5).
2. Kanały w EdgeTX (tailsitter, `params/tailsitter.param`): zwykły układ AETR bez miksera, **CH1 roll, CH2 pitch, CH3 gaz,
   CH4 yaw**, **CH5 przełącznik 2-pozycyjny uzbrajania** (~1000 rozbrojony, ~2000 uzbrojony), **CH6 przełącznik
   3-pozycyjny trybów** (góra QHOVER, środek FBWA, dół RTL). W EdgeTX nic nie odwracaj: kierunki ustawia kalibracja radia
   w QGroundControl (`RCn_REVERSED`). Stary układ bez zawisu (`RUDDER_ONLY` 1) miał roll na CH4.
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

## Failsafe: jak działa (sprawdzone w kodzie i w SITL)

Profil **pilot**: utrata łącza CRSF → zwykły failsafe RC (`FS_SHORT_ACTN`, po `FS_LONG_TIMEOUT` → RTL).

Profil **laptop** działa inaczej, niż się wydaje:
- **Failsafe RC nigdy się nie włącza.** FC nie widział prawdziwego odbiornika, więc go nie uzbraja.
- **`FS_GCS_ENABL=1` to jedyne zabezpieczenie i reaguje na utratę całego łącza ELRS**, nie laptopa. ArduPilot traktuje każde
  `RC_CHANNELS_OVERRIDE` od sysid 255 jako „stacja naziemna widziana” (`GCS_Common.cpp`), a takie wiadomości wysyła odbiornik ELRS.
- **Utrata samego laptopa** (np. wyjście poza zasięg WiFi Pocket): nic się nie dzieje, pilot dalej steruje drążkami. Misja AUTO
  leci dalej, GUIDED krąży wokół ostatniego punktu.
- **Utrata łącza ELRS**, przebieg z SITL (ustawienia profilu: `RC_OVERRIDE_TIME=9`, `FS_LONG_TIMEOUT=10`):
  1. do 9 s: samolot leci dalej na ostatnich wartościach drążków, w tym samym trybie. **Przerwy krótsze niż 9 s mijają niezauważone**
     (sprawdzone: 5 s przerwy bez zmiany trybu i bez failsafe'u),
  2. po 9 s drążki wygasają, CH6 czyta się jak pozycja dolna → **MANUAL na zerowym gazie** przez ok. 1 s,
  3. po 10 s *GCS Failsafe* → **RTL** i tak zostaje.
- **Dlaczego drążki muszą wygasać przed failsafe'em:** failsafe czyści override'y (`ArduPlane/events.cpp`). Gdyby wygasały później,
  CH6 zmieniłby pozycję już w trakcie RTL i samolot przeszedłby na MANUAL, gdzie zostaje (sprawdzone z `RC_OVERRIDE_TIME=-1`).
  Pilnuje tego test `tests/test_params.py` (`RC_OVERRIDE_TIME` + 0,5 s ≤ `FS_LONG_TIMEOUT`).
- **Konsekwencja długiej tolerancji:** jeśli łącze padnie w zakręcie, samolot przez 9 s trzyma ten zakręt (FBWA trzyma przechył),
  dopiero potem wraca.

Testy na ziemi (bez śmigieł), oba profile:
- [ ] pilot: wyłącz Pocket → failsafe RC, po 5 s RTL.
- [ ] laptop: wyłącz Pocket → przez ok. 9 s bez zmian, potem ok. 1 s MANUAL, po 10 s RTL (*GCS Failsafe On: switched to RTL*).
- [ ] laptop: wyłącz Pocket na ok. 5 s i włącz → brak zmiany trybu i failsafe'u.
- [ ] laptop: rozłącz sam laptop → brak reakcji FC, drążki działają.
- ArduPilot ostrzega, że failsafe stacji naziemnej może uruchomić silnik na ziemi. Chroni przed tym `ARMING_REQUIRE=1`
  (rozbrojony samolot nie kręci silnikami), więc nie zostawiaj go uzbrojonego.

## Ograniczenia

- Jedno łącze na RC i telemetrię: utrata ELRS to utrata obu naraz.
- WiFi Backpacka ma zasięg kilku metrów.
- W trybie MAVLink ELRS wymusza ratio 1:2 i tryb przełączników Hybrid albo 16ch/2.
