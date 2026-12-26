# Firmware NDH Zenit v1 (0.3.0)

[English version](FIRMWARE.en.md)

Firmware pro **Seeed XIAO nRF54L15 Sense** (Arduino, jádro `lolren/nrf54-arduino-core`). Měří pohyb, pozná cvaknutí a posílá **surová data okna a metadata** přes Bluetooth a USB podle `docs/PROTOCOL.md`. Nic nehodnotí (žádné skóre, žádné rady); veškerá analýza je v appce.

**Přejmenování:** produkt se dřív jmenoval NDH DryFire, teď je NDH Zenit. Složka i skeč se jmenují `NDH_Zenit`, Bluetooth jméno je `NDH-Zenit`. Magic `'D'`,`'F'` v protokolu, makra `NDH_*` a UUID zůstávají. Klíč v paměti desky (`Preferences`, jmenný prostor `dryfire`) se **záměrně nepřejmenoval**, aby nastavení a osa hlavně z dřívějších verzí zůstaly platné. Odkazy na `DryFireIDE.ino` jsou na původní prototyp v `reference/`, ten se nemění.

**Novinky ve verzi 0.3.0 (přeložené a zkoušené v simulaci, na desce neběžely):** detekce pro rychlé tasení. Podmínka klidu před rázem je ve výchozím stavu vypnutá (tasení s výstřelem trvá 0,5–0,7 s), práh zvuku je 120 (dřív 100) a odstup mezi výstřely 300 ms (dřív 1 s). Manipulaci se zbraní filtruje appka. Prahy uložené firmwarem 0.2.0 a starším se při prvním startu jednou vrátí na nové výchozí; osa hlavně zůstane.

**Novinky ve verzi 0.2.0 (všechno jen napsané, přeložené a zkoušené v simulaci na počítači; na hardwaru nic z toho neběželo):** příkaz 0x0A POWER_OFF (System OFF, probuzení tlačítkem USER, kap. 15), pole `uptime_ms` ve STATUS (kap. 16), přejmenování.

Soubory:

| Soubor | Co to je |
|---|---|
| `firmware/NDH_Zenit/NDH_Zenit.ino` | vlastní firmware |
| `firmware/NDH_Zenit/protocol.h` | kódování rámců, CRC-16, base64, příkazy; bez Arduina, přeloží se i na počítači |
| `firmware/tests/crc_check.cpp` | test protokolu na počítači (CRC `0x29B1`, base64, UUID, pole rámců, skládání výstřelu) |
| `firmware/tests/hostsim/` | simulace logiky skeče na počítači (maketa jádra + simulovaný IMU a mikrofon) |
| `firmware/tests/decode_usb_log.py` | rozbor výpisu ze Serial Monitoru (rámce `F:`) bez appky |
| `firmware/tools/build_check_novpr.sh` | kontrolní překlad skeče bez Arduino IDE (obal nad `reference/tools/build_check.sh`) |

---

## 1. Stav: co je napsáno, přeloženo a ověřeno

Rozlišuji tři věci. **Na hardwaru jsem nic nezkoušel a neumím to.** Všechno, co se týká skutečné desky a Bluetooth, je zatím jen napsané a přeložené.

| Co | Napsáno | Přeloženo | Ověřeno na hardwaru |
|---|---|---|---|
| IMU 416 Hz, čtení, mikrofon, nula gyra, ukládání osy hlavně (`putBytes`) | ano (převzato z `DryFireIDE.ino`) | ano | **ano, ale jen ve starém skeči `DryFireIDE.ino`**; nový skeč na desce neběžel |
| Detekce (ráz, zvuk, odstup, volitelně klid před), okno 520 vzorků, držení 6 výstřelů v RAM | ano | ano | ne |
| Neblokující odesílání po kusech (USB a BLE) | ano | ano | ne |
| USB rámce `F:` a příkazy `C:` | ano | ano | ne |
| Bluetooth: vlastní GATT služba (Control/Data/Info), reklama, MTU | ano | ano | **ne** |
| Prahy v `Preferences` (`putFloat`, `putUShort`, `putUChar`) | ano | ano | ne (ověřené je jen `putBytes`/`getBytes` pro osu hlavně) |
| Baterie (ADC) | ano | ano | ne, **odhad** |
| LED (active-low) | ano | ano | ne |
| Kódování rámců, CRC, base64 (`protocol.h`) | ano | ano (g++ na Macu) | – (testy na počítači: 183 kontrol, vše v pořadí) |
| Logika skeče (simulace na počítači) | ano | ano (g++ na Macu) | – (123 kontrol, vše v pořadí; simulace není hardware) |
| **0.2.0:** příkaz 0x0A POWER_OFF, System OFF, probuzení tlačítkem USER (kap. 15) | ano | ano | **ne** (v simulaci jen logika: magic, odložení, uložení nastavení; skutečný System OFF a probuzení neběžely) |
| **0.2.0:** odpojení BLE klienta a zastavení reklamy před vypnutím | ano | ano | **ne** |
| **0.2.0:** proud desky v System OFF | – | – | **neměřeno** (kap. 15) |
| **0.2.0:** `uptime_ms` ve STATUS (payload 33 B, rámec 35 B) | ano | ano | **ne** (kap. 16) |
| **0.2.0:** přejmenování na NDH Zenit, Bluetooth jméno `NDH-Zenit` | ano | ano | **ne** |

### Co přesně bylo přeloženo

- **Toolchain:** `arm-none-eabi-gcc 7.2.1` (Arduino balíček `arduino:arm-none-eabi-gcc 7-2017q4`). Na stroji není v `PATH`, ale leží v Arduino IDE (`~/Library/Arduino15/packages/arduino/tools/arm-none-eabi-gcc/7-2017q4/bin`). Je to **ten samý kompilátor, který podle `installed.json` jádra používá Arduino IDE**. Nic se neinstalovalo ani nestahovalo, `PATH` se měnil jen pro jednotlivé příkazy.
- **Jádro:** přeloženo proti naklonovanému zdroji (`lolren/nrf54-arduino-core`, commit `f6b2c124`, verze 1.0.24) **i proti jádru nainstalovanému v Arduino IDE** (`~/Library/Arduino15/packages/nrf54l15clean/hardware/nrf54l15clean/1.0.24`). Obě jsou verze 1.0.24 a zdroje se shodují.
- **Výsledek:** skeč se přeložil a slinkoval **bez chyby a bez varování** (`-Wall -Wextra`) při nastavení „VPR Support = Disabled“ (viz 2). Velikost: kód ≈ 213 kB ve verzi 0.1.0 a ≈ 218 kB ve verzi 0.2.0 (`size`: text 217 800 B, data 700 B). Statická RAM ≈ 107 kB (údaj z 0.1.0; sloupec `bss` ve výpisu `size` je u obou verzí stejný, 264 020 B, jde o pevnou oblast z linkeru, ne o spotřebu). Překlad verze 0.2.0 proběhl s jádrem 1.0.24 a kompilátorem 7.2.1 stejným příkazem. Příkaz:

  ```bash
  NRF54_CORE=~/Library/Arduino15/packages/nrf54l15clean/hardware/nrf54l15clean/1.0.24 \
    firmware/tools/build_check_novpr.sh firmware/NDH_Zenit/NDH_Zenit.ino
  ```
- **Verze 0.3.0** se přeložila i přes `arduino-cli` 1.6.0 z Arduino IDE (`nrf54l15clean:nrf54l15clean:xiao_nrf54l15:clean_vpr=off`): 220 968 B programu, 110 164 B RAM.
- **Co to NENÍ:** nespustil jsem okno Arduino IDE. Vkládání prototypů funkcí se zde emuluje skriptem (`reference/tools/build_check.sh`), skutečné IDE to dělá přes ctags. Struktury jsou na začátku souboru, takže by to mělo být stejné, ale **první „Verify“ v IDE je poslední kontrola**. Původní `reference/tools/build_check.sh` je napevno nastavený na „VPR Enabled“ a NDH_Zenit se tam záměrně nepřeloží (`#error` s návodem), proto je tu obal `build_check_novpr.sh` (upravená kopie, `reference/` se nemění).

Testy na počítači:

```bash
g++ -std=c++11 -Wall -Wextra -o /tmp/crc_check firmware/tests/crc_check.cpp && /tmp/crc_check
g++ -std=c++17 -O1 -Wall -Wno-unused-function -Ifirmware/tests/hostsim -o /tmp/hostsim firmware/tests/hostsim/sim.cpp && /tmp/hostsim
```

---

## 2. Rozhodnutí o Bluetooth (ověřeno ve zdroji jádra, ne na desce)

Naklonoval jsem `lolren/nrf54-arduino-core` a přečetl zdroj `libraries/Bluefruit52Lib/src/bluefruit.h` a `bluefruit.cpp`.

**Rozhodnutí: vlastní GATT služba jde, proto je implementovaná přesně podle `docs/PROTOCOL.md`** (služba + Control + Data + Info). **`BLEUart` se nepoužívá.** Důkazy ve zdroji:

- `BLEService` a `BLECharacteristic` existují, umí 128bitová UUID z pole bajtů (pořadí **little-endian**), vlastnosti `CHR_PROPS_READ / WRITE / WRITE_WO_RESP / NOTIFY`, `setMaxLen`, `setWriteCallback`, `notify()`, `notifyEnabled()`. Pořadí: nejdřív `služba.begin()`, pak `begin()` každé charakteristiky (přidá se do poslední zahájené služby).
- Příklady jádra, které totéž dělají: `examples/Peripheral/nrf_blinky` (vlastní 128bitová služba s write callbackem a notify), `examples/Services/custom_hrm`.
- UUID ve firmwaru jsou v `protocol.h` jako obrácená pole; test na počítači ověřuje, že obrácená pole dávají přesně `d5b00001-…-477682` až `d5b00004-…`.

### Jak firmware zjišťuje MTU (a proč to není jen MTU)

- `Bluefruit.rawRadio().currentAttMtu()` vrací sjednané ATT MTU, `maxNotificationValueLength()` vrací **největší hodnotu, kterou jde poslat jednou notifikací**. Ta je v jádře `min(MTU − 3, délka datového paketu − 7)`.
- **Jádro nefragmentuje notifikace**: je-li notifikace delší, než dovolí MTU nebo délka datového paketu, `notify()` ji odmítne (vrací `false`) a nikdy se neodešle. Proto firmware velikost kusu bere z `maxNotificationValueLength()` (nejvýš 244 B), ne jen z MTU. Rámec = typ + pořadí + payload, kus výstřelu = rámec s offsetem a celými vzorky po 12 B (`protocol.h: ndh_chunk_samples`).
- Fronta notifikací v jádře má **8 míst**; `notify()` vrací `false`, když je plná. Firmware to nepovažuje za chybu: rámec zůstane připravený a pošle se v další iteraci `loop()`; mezitím se dál vzorkuje.
- **Minimum:** SHOT_HEADER má 58 B, STATUS 35 B (ve 0.1.x 31 B), LIVE 50 B. Při neupraveném MTU 23 (limit 20 B) se **nic z toho nevejde**; výstřel se drží v RAM a čeká. Firmware proto po připojení (po 3 s a pak každé 2 s, nejvýš 4×), pokud je limit pod 180 B, sám požádá o delší datový paket a MTU 247 (`BLEConnection::requestDataLengthUpdate / requestMtuExchange`). **[ODHAD]** Nevím, jestli to stačí u všech klientů; Android/Chrome MTU možná nezvýší sám (starší Android) a pak záleží na této žádosti z desky. `Info` charakteristika ukazuje aktuální MTU (`mtu=23`, dokud se nesjedná; pozor: Info delší než 22 B se při MTU 23 přečte oříznutě, appka ji má číst až po sjednání MTU nebo čtením po částech).
- Pokud by MTU zůstalo 23, je to chyba k nahlášení: stav ukáže příkaz `s` (řádek `mtu=… limit_ramce=…`).

### Důležité vlastnosti jádra, které firmware respektuje

- **Bluetooth je v jádře „pump-driven“:** stack se obsluhuje mezi voláními `loop()` (v `main()` jádra), ne v přerušení. Proto `loop()` nikdy nesmí dlouho blokovat (žádné `delay()`, žádné čekání na odeslání). Vše dlouhé (kalibrace osy, odesílání, nulování) je rozdělené na kroky.
- **RAM:** při výchozím „VPR Support: Enabled“ má aplikace jen 96 kB statických dat (linker `ASSERT … overlap VPR IPC window`). 6 výstřelů po 6,3 kB + jádro s Bluetooth (≈ 66 kB) se tam nevejde (≈ 107 kB). Proto **v Arduino IDE nastav Tools → VPR Support → Disabled**. Bez toho se skeč záměrně nepřeloží (`#error` s návodem). Že VPR nepotřebujeme, vyplývá z toho, že firmware používá jen CPU, IMU, PDM a rádio; **[ODHAD]** na hardwaru neověřeno.

---

## 3. Příprava (macOS, Arduino IDE 2)

Pokud už jste nahrával(a) `DryFireIDE.ino`, jádro máte. Jinak:

1. Arduino IDE 2 → **Tools → Board → Boards Manager…** → hledat `nRF54L15` → nainstalovat **„nRF54L15 Boards“** (autor lolren). Ověřeno na verzi **1.0.24** (ta je u vás nainstalovaná). Jiná verze může mít jiné API.
2. **Tools → Board → nRF54L15 Boards → XIAO nRF54L15 / Sense**.
3. **Tools → VPR Support → Disabled (Reclaim RAM for Non-VPR Sketches)**. Povinné (viz výše).
4. Ostatní položky v menu Tools nechte na výchozích (BLE Support: Enabled, Upload Method: výchozí, CPU 64 MHz).
5. Desku připojte USB-C kabelem a vyberte její port v **Tools → Port**.

## 4. Nahrání

1. **File → Open…** → `firmware/NDH_Zenit/NDH_Zenit.ino`. Otevřou se dvě záložky: `NDH_Zenit.ino` a `protocol.h` (musí ležet ve stejné složce; složka se jmenuje stejně jako skeč).
2. Klepněte na **Verify** (fajfka). Zobrazí se „Done compiling“ a velikost. **Pokud se objeví chyba, zkopírujte celý výpis z černého okna dole a pošlete ho zpět.**
3. Klepněte na **Upload** (šipka). Postup je stejný jako u `DryFireIDE.ino`.

## 5. Serial Monitor: co mají vidět

1. **Tools → Serial Monitor**, vpravo dole **115200 baud** a **Newline** (nebo „Both NL & CR“; „No line ending“ také funguje, příkaz se provede po chvíli ticha).
2. Po startu (nebo po stisku reset na desce) má být:

   ```
   NDH_Zenit 0.3.0 (proto 1). Type ? for help.
   BLE: advertising (NDH-Zenit)
   Barrel axis not calibrated: muzzle to the ground and send k
   Keep the board still for 2 s...
   F:AxAAAAEAAAAAAIA/ ... (dlouhý řádek písmen a číslic)
   Gyro zeroed, you can start.
   ```

   Dlouhé řádky začínající `F:` jsou **rámce protokolu** (base64). Nejsou čitelné a tak to má být. Pokud napíšete `?`, vypíše se nápověda.
3. LED na desce (active-low): **svítí**, dokud není vynulované gyro a zkalibrovaná osa hlavně; **rychle bliká** = chyba IMU (v Serial Monitoru `ERROR: IMU not found`); **krátké bliknutí** po každém výstřelu.
4. Pokud se nic nevypíše, zkontrolujte port, baud a zda nahrání proběhlo; pošlete výpis.

## 6. Kalibrace

1. **Nula gyra:** polož desku (nebo zbraň s deskou) a **2 s s ní nehýbej**. Firmware si nulu bere sám, kdykoli je deska v klidu. Vypíše `Gyro zeroed, you can start.` (Příkaz `z` vynutí nové nulování.)
2. **Osa hlavně:** drž zbraň s deskou **hlavní kolmo k zemi, v klidu**, a do Serial Monitoru napiš **`k`** + Enter. Měří se 1 s. Vypíše `Barrel axis saved: x y z` (hodnoty jsou jednotkový vektor). Při pohybu: `Barrel axis calibration failed…` (v protokolu ERROR 3). Hodnoty se ukládají do paměti desky, přežijí vypnutí; osa z dřívějšího `DryFireIDE.ino` zůstává platná (stejný klíč `barrel`).
3. Dokud není osa zkalibrovaná, firmware výstřely **zachytává**, ale appka nemůže spočítat směry správně.

## 7. Zkouška cvaknutí a ověření USB rámců

1. Napiš **`d`** (zapne stavový řádek jednou za sekundu: `status: samples=… max_shock=… max_mic=… threshold=…`). Cvakni. `max_shock` a `max_mic` ukazují, jak silný signál přišel; na vaší zbrani je ráz 3–11 g a zvuk 205–292.
2. Po cvaknutí a ≈ 1 s má přijít řádek `Shot #1  shock=…  mic=…` a za ním řádky `F:`.
3. Poznámky o zahozených rázech (zapnuté, vypnete je příkazem `n`) říkají, **proč se ráz nepočítá**, např.:
   `(shock 3.10 g discarded: motion before the shock)` nebo `(shock 4.20 g discarded: no sound, mic=12)`. To je první věc k ladění (spec kap. 2 a 10).
4. **Rozbor rámců bez appky:** v Serial Monitoru označte výpis (Cmd+A), zkopírujte, vložte do textového souboru `vystup.txt` a spusťte v Terminálu ve složce balíčku:

   ```bash
   python3 firmware/tests/decode_usb_log.py vystup.txt
   ```

   Skript ověří base64, pořadí rámců, délky, složí každý výstřel a porovná CRC. Správný konec: `vystrelu: N, s dobrym CRC: N` a návratový kód 0. Příklad výstupu na simulovaných datech je v kap. 11.
5. Odeslání jednoho výstřelu přes USB trvá ≈ 0,8 s (6,2 kB dat v base64 při 115 200 baud), po cvaknutí tedy ≈ 1 s (0,25 s dozáznam). Během toho se dál vzorkuje.

## 8. Zkouška Bluetooth (bez appky)

1. Na telefonu nainstalujte **nRF Connect** (Nordic, zdarma) a spusťte skenování. Deska se reklamuje jako **`NDH-Zenit`** (firmware 0.1.x: `NDH-DryFire`) s UUID služby `d5b00001-dce6-481c-8339-f16796477682`.
2. Připojte se. Měla by být vidět služba se třemi charakteristikami (…0002 Control, …0003 Data, …0004 Info).
3. Přečtěte **Info** (…0004): text `fw=0.3.0;proto=1;rate=416;mtu=…`.
4. Zapněte **notifikace** na Data (…0003, ikona se třemi šipkami). Hned přijde jeden rámec **STATUS** (35 B, začíná bajtem `10`; firmware 0.1.x posílal 31 B).
5. Do **Control** (…0002) zapište hex `07` (poslat stav): přijde STATUS. Hex `08` + `0100` (id 1, little-endian) znovu pošle výstřel č. 1.
6. Cvakněte: přijde SHOT_HEADER (58 B, začíná `01` a `44 46`=„DF“), pak 26 kusů (po 244 B, začínají `02`) a SHOT_END (6 B, začíná `03`).
7. V Serial Monitoru napište `s`: řádek `ble=pripojeno mtu=… limit_ramce=…` ukáže sjednané hodnoty. **Pošlete mi je.**

## 9. Textové příkazy (Serial Monitor)

Nepovinné; appka je nepotřebuje. Příkazy se píší do jednoho řádku a potvrzují Enterem.

| Příkaz | Význam | Odpovídá příkazu protokolu |
|---|---|---|
| `?` | nápověda | – |
| `s` | výpis stavu (prahy, kalibrace, BLE, MTU, baterie) | – |
| `d` | stavový řádek jednou za sekundu zap/vyp | – |
| `n` | poznámky o zahozených rázech zap/vyp | – |
| `z` | vynutit nové nulování gyra | 0x01 |
| `k` | kalibrace osy hlavně (hlaveň k zemi) | 0x02 |
| `t2.5` | práh rázu v g (0,05–16) | 0x03 |
| `m120` | práh zvuku | 0x04 |
| `o300` | odstup mezi výstřely v ms (300–2000) | 0x05 |
| `l1` / `l0` | živý přenos zap/vyp | 0x06 |
| `r12` | znovu poslat výstřel č. 12 | 0x08 |
| `q0` / `q1` | podmínka klidu před rázem vyp/zap | 0x09 |
| `x` | vrátit prahy na výchozí (osa hlavně zůstane) | – |
| `v` | **vypnout desku** (System OFF), probudit jen tlačítkem USER; neověřeno na hardwaru | 0x0A (s magic `0xA5`) |

Výchozí prahy (od 0.3.0, shodné s profilem „normal“ v appce): ráz **2,0 g**, zvuk **120**, odstup **300 ms**, klid před rázem **vypnutý** (po zapnutí `q1`: průměr součtu |gyro − nula| přes 3 osy v okně 200–500 ms před rázem < 20 °/s). Změny se ukládají do paměti desky 2 s po poslední změně. Příkaz `v` (vypnout) je nový ve 0.2.0; písmeno `x` zůstalo u výchozích prahů, protože tak fungovalo už ve 0.1.0. Staré příkazy `g` a `p` z `DryFireIDE.ino` (graf, výpis posledního výstřelu) tu nejsou; analýza a ASCII terč z `DryFireIDE.ino` nejsou součástí firmwaru (firmware nic nehodnotí).

Přes USB jde totéž **binárně**: řádek `C:<base64 příkazu>` (např. `C:BQPoAw==` = odstup 1000 ms), tak to bude dělat appka přes Web Serial.

## 10. Co zkusit a poslat zpět

Pro fázi 2 (spec 11.2). Pošlete: výpis Serial Monitoru (se zapnutým `d`), výsledek `s` po připojení Bluetooth, výsledek `decode_usb_log.py`, screenshot z nRF Connect a odpovědi:

| Test | Úspěch | Co si zapsat |
|---|---|---|
| 10 cvaknutí na zbrani, mezi nimi klidné míření | zachyceno 10 / 10, žádné navíc | kolik řádků `Shot #`, kolik poznámek `discarded` a proč |
| manipulace (závěr, položení, ťuknutí) | 0 falešných výstřelů | hodnoty `raz`, `mikrofon` u falešných |
| rychlé cvakání za sebou (výchozí `o300`) | druhý výstřel po ≤ 1 s zachycen | odstup, který ještě funguje |
| USB rámce | `decode_usb_log.py` hlásí CRC OK | výpis skriptu |
| Bluetooth | připojení, Info, STATUS, výstřel složený z rámců | `mtu=`, `limit_ramce=`, doba od cvaknutí k přijetí |
| odpojení | po odpojení se deska znovu reklamuje a jde se připojit | funguje / nefunguje |
| prodleva | od cvaknutí k přijetí ≤ 2 s | naměřeno |
| baterie | `s` ukazuje smysluplnou hodnotu (jen s LiPo baterií) | `baterie=…% (… mV)` |

Pokud se něco děje divně, nehádejte: pošlete celý výpis.

---

## 11. Příklad rozboru (simulace, ne hardware)

Výstup `decode_usb_log.py` na datech z `hostsim` (první simulovaný výstřel):

```
ramcu: 28, chybnych radku: 0
  SHOT_HEADER  1
  SHOT_CHUNK   26
  SHOT_END     1
preskocena poradi: 0

VYSTREL #1  proto=1 fw=0.3.0  n=520 t0=415  416.0 Hz  tMs=10699
  peak raz 10.01 g, peak zvuk 250, bias LSB (120.1, -79.8, 40.1), osa hlavne (-1.0, 0.0, 0.0)
  konec: vzorku 520/520, CRC z desky 0x54D8, spocitane 0x54D8  ->  OK
  vzorek t=0 (index 415): gyro (118, -76, 41), akcel (28691, 2, 4101)

vystrelu: 1, s dobrym CRC: 1
```

---

## 12. Jak firmware pracuje (pro vývojáře)

- **Vzorkování:** `loop()` se točí bez čekání, v každém průchodu přečte stav IMU a když je nový vzorek, přečte ho. Vzorky mají časové razítko `micros()`. Pokud smyčku něco zdrží a vzorek vypadne (rozdíl času > 1,5 periody), chybějící vzorky se **dopočítají zopakováním posledního** (do 12), aby osa času zůstala rovnoměrná; při delší pauze se buffer zneplatní a znovu naplní (≈ 1 s). Počet vypadlých vzorků ukazuje stavový řádek (`missed=`).
- **Kruhový buffer:** 640 vzorků po 16 B (1,54 s).
- **Detekce (kap. 6.2):** vzorek, u kterého je norma rozdílu zrychlení oproti předchozímu ≥ práh, je kandidát t = 0. Pak se zkontroluje: nula gyra platná, buffer naplněný (≥ 416 vzorků), odstup od t = 0 minulého výstřelu ≥ nastavený, klid před (jen když je zapnutý příkazem `q1`). Pak se zachytí dalších 104 vzorků (0,25 s). Teprve potom se rozhodne podle zvuku: špička mikrofonu od 50 ms před rázem do konce záznamu ≥ práh, jinak se ráz zahodí jako ťuknutí (**odstup se v takovém případě nespotřebuje**).
- **Okno výstřelu:** 520 vzorků = 416 před t = 0 včetně vzorku t = 0 na indexu 415 + 104 po. Hlavička nese skutečnou frekvenci z časových razítek, nulu gyra a osu hlavně platné v okamžiku výstřelu.
- **Místa pro výstřely:** 6 (nejstarší se přepisuje). Id výstřelu je počítadlo od 1 po každém zapnutí.
- **Odesílání:** každý kanál (BLE, USB) má vlastní frontu, vlastní pořadí rámců a skládá rámce **po jednom** podle volného místa (BLE: `notify()` vrací `false` = zkusit příště; USB: jen tolik bajtů, kolik hlásí `availableForWrite()`). Textové výpisy se na USB posílají jen mezi řádky `F:`, takže je nerozbijí; když není místo, zahodí se.
- **Příkazy:** BLE write callback jen zařadí příkaz do fronty, provede se v `loop()`.
- **Baterie:** `BoardControl::sampleBatteryMilliVolts` (dělič na desce + SAADC), procenta lineárně 3300–4200 mV, pod 2,5 V nebo při chybě 255. Měření blokuje ≈ 5 ms a běží jednou za 60 s mimo záznam výstřelu.

---

## 13. Známé limity a nejistoty

Všechno níže je odhad nebo neověřeno. Nic z toho nepovažujte za fakt, dokud to nezkusíte na desce.

**API jádra a Bluetooth (čteno ze zdroje, nespuštěno)**
- Vlastní GATT služba, notifikace, MTU: viz kap. 2. Nevím, jak se jádro chová při reálném připojení z Chrome (Android, macOS) nebo nRF Connect; zejména zda se MTU 247 a dlouhý paket sjednají samy.
- `Info` delší než 22 B se při MTU 23 čte oříznutě; podpora čtení po částech (ATT Read Blob) v jádře není ověřená.
- Žádné párování ani šifrování: kdokoli v dosahu se může připojit a zapisovat příkazy. Pro dry fire doma je to přijatelné, pro budoucí verzi ne.
- Při odpojení se nedoposlané výstřely z fronty zahodí. V RAM zůstanou a appka si je může vyžádat příkazem 0x08 podle `lastId` ze STATUS. Po restartu desky se RAM i id ztratí.

**Hardware a měření**
- Převodní konstanty (0,0175 °/s a 0,000244 g na LSB) jsou nominální z datasheetu; skutečná citlivost desky se může lišit o procenta.
- Frekvence 416 Hz je nominální; hlavička nese hodnotu změřenou z časových razítek smyčky. Jitter smyčky se do ní promítá (u 520 vzorků řádově desetiny procenta).
- Dopočítání vypadlých vzorků a zneplatnění bufferu po delší pauze jsou **[ODHAD]**, na hardwaru neověřené.
- Prahy kalibrace osy hlavně (rozkmit osy ≤ 0,30 g, velikost vektoru 0,85–1,15 g, 1 s měření) jsou **[ODHAD]** a mohou být příliš přísné nebo volné.
- t = 0 je **první vzorek nad prahem rázu**, ne vrchol rázu; vrchol může přijít o 1–2 vzorky později. Špičkový ráz v hlavičce je maximum od t = 0 do konce okna.
- Zvuk se vyhodnocuje až 0,25 s po rázu: ťuknutí, po kterém do 0,25 s následuje skutečné cvaknutí, to druhé nezachytí.
- Výchozí prahy 0.3.0 vycházejí z nahraných ran (cvaknutí na desce 137+ na mikrofonu, tasení nejvýš 96) z jedné zbraně a desky; na jiné zbrani se mohou lišit. Bez podmínky klidu deska zachytí i víc manipulace, kterou má zahodit appka. Proč se ráz nepočítá, ukážou poznámky o zahozených rázech (`n`).
- Baterie: dělič, SAADC i přepočet procent jsou **[ODHAD]**; bez baterie (jen USB) může hodnota být libovolná nebo 255. Předpokládám, že pod 2,5 V baterie není připojená.
- Chyba IMU za běhu (sběrnice nereaguje > 100 pokusů v řadě) a znovunavázání jsou napsané, ale nezkoušené; ERROR 1 se při chybě opakuje.

**Napájení**
- Spec 7.2 bod 6 („probuzení z reklamy při spojení, nízkospotřební klid“) **není implementováno**: deska vzorkuje a reklamuje se pořád. Výdrž na baterii není optimalizovaná.
- Od 0.2.0 jde desku vypnout příkazem 0x0A (kap. 15). **Proud v System OFF jsem neměřil**, žádné číslo tu není; nevím ani, kolik teče přes desku při vypnutí mimo MCU (IMU, mikrofon, dělič baterie, USB převodník). Bez měření nespoléhejte na to, že se baterie při „vypnuté“ desce nevybíjí.

**USB**
- Rámce `F:` se posílají **vždy**, i když na druhé straně nikdo neposlouchá (firmware to nepozná). Když USB nic neodebírá (> 3 s), rozepsaný řádek se zahodí a začne se novým; vzorkování tím netrpí (ověřeno jen v simulaci).
- Za řádky `F:` jsou při otevřeném Serial Monitoru dlouhé nečitelné řádky; je to záměr.

**Rozsah**
- Cant (bit 2 ve STATUS) je vždy 0, ERROR 5 („plná paměť“) se neposílá (přepisuje se nejstarší výstřel), ADXL375 není podporován (draft ho měl, pro dry fire není potřeba), 833 Hz se nezkoušelo.
- Při zapnutém „VPR Support“ se skeč nepřeloží (kap. 2).

---

## 14. Odchylky a výklady vůči `docs/PROTOCOL.md`

**Formální odchylky od bajtového formátu: žádné.** Pole, offsety, typy, délky, CRC i UUID odpovídají a jsou pokryté testem na počítači. Kde protokol nechává volnost nebo je nejednoznačný, je tohle rozhodnutí firmwaru:

1. **Info** má tvar `fw=0.3.0;proto=1;rate=416;mtu=N`, kde `N` je **aktuálně sjednané ATT MTU** (na začátku 23, pak se aktualizuje), ne pevných 247.
2. **Vzorkování v hlavičce** (`rate10`) je změřená hodnota (např. 4160, 4155), ne konstanta.
3. **LIVE** (0x20): protokol říká „4 vzorky na paket, zobrazení 50 Hz“. Vyložil jsem to jako **průměr po 8 vzorcích (416/8 = 52 Hz), 4 takové vzorky v paketu, tedy ≈ 13 paketů za sekundu**. Pokud appka čeká něco jiného, řekněte.
4. **STATUS se posílá i bez dotazu**: hned po zapnutí notifikací na Data (BLE), po startu na USB, po každé změně nastavení příkazem, po dokončení nulování a kalibrace. Appka s tím musí počítat (rámec je stejný jako odpověď na 0x07).
5. **Příkazy 0x03/0x05**: hodnota mimo rozsah (NaN, práh mimo 0,05–16 g) se ignoruje a přijde STATUS s platnými hodnotami; odstup se ořízne na 300–2000 ms. Pro chybné parametry není chybový kód.
6. **Velikost kusu** vychází z `maxNotificationValueLength()` jádra (MTU − 3 a zároveň délka datového paketu − 7, nejvýš 244 B); na USB se používá vždy 244 B (20 vzorků).
7. **Pořadí rámců** je počítadlo zvlášť pro BLE (od 0 po každém zapnutí notifikací) a zvlášť pro USB (od 0 po startu).
8. **Odstup mezi výstřely** se měří od t = 0 minulého výstřelu k t = 0 nového (ne od konce záznamu). Při 300 ms se zachycení nepřekrývají (záznam trvá 250 ms po t = 0).
9. Příkaz 0x09 (klid před rázem zap/vyp) je implementován, jak popisuje protokol.
10. **STATUS má 35 B** (payload 33 B): za osu hlavně je přidané `uptime_ms` (`u32`, offset 29). Starší firmware posílal 29 B; appka to toleruje (kap. 16).
11. **Příkaz 0x0A POWER_OFF** vyžaduje parametr `u8` `0xA5`; jiná hodnota nebo chybějící parametr se ignoruje bez odpovědi (kap. 15).

---

## 15. Vypnutí: příkaz 0x0A POWER_OFF a System OFF (0.2.0, **neověřeno na hardwaru**)

**Co se děje.** Appka (Control, bajty `0A A5`), USB řádek `C:<base64 0A A5>` nebo textový příkaz `v` v Serial Monitoru nastaví žádost o vypnutí. Provede se v `loop()` takto:

1. Parametr jiný než `0xA5` (nebo žádný) se ignoruje: nic se nestane, neodpoví ani STATUS, na USB se vypíše `POWER_OFF ignorovano…`.
2. Běží-li záznam výstřelu, vypnutí se odloží, dokud se nedokončí. Po něm se počká, až se výstřel dosílá na kanál, odkud příkaz přišel, nejvýš 2 s od přijetí příkazu.
3. Uloží se čekající nastavení (`saveSettings`, pokud je změněné a ještě neuložené), zastaví se reklama a vypne její automatický restart, klient BLE se odpojí (čeká se nejvýš 400 ms, bez připojení se krok přeskočí; deska tedy nezůstane viset ani při čistě USB provozu), zastaví se mikrofon, IMU se uspí a vypne se jeho napájení (`BoardControl::setImuMicEnabled(false)`), zhasne LED (active-low) a počká se na puštění tlačítka USER (nejvýš 2 s, jinak by se deska hned probudila).
4. Na tlačítku USER (`kPinUserButton`, P0.00, active-low) se nastaví GPIO SENSE low a zavolá se `PowerManager::systemOffNoRetention()`. Postup je převzatý z příkladu jádra `LowPowerSystemOffWakeButton` (`~/Library/Arduino15/packages/nrf54l15clean/hardware/nrf54l15clean/1.0.24/libraries/Nrf54L15-Clean-Implementation/examples/LowPower/`).

**Probuzení.** Po Bluetooth ani po USB příkazu **není možné**. Probudí jen **krátký stisk tlačítka USER**; když je deska napájená jen baterií, pomůže i odpojení a znovupřipojení napájení. Po probuzení deska nabíhá jako po resetu (`systemOffNoRetention` nedrží RAM): nastavení a osa hlavně se načtou z paměti desky, výstřely v RAM a jejich id se ztratí.

**Proud v System OFF: neměřeno.** Nemám číslo a žádné neuvádím. Nevím, jak moc to ovlivní zbytek desky (IMU, mikrofon, dělič baterie, USB převodník). K měření je potřeba ampérmetr v sérii s baterií.

**Co je ověřeno a co ne**

| Co | Napsáno | Přeloženo | Simulace na počítači | Ověřeno na hardwaru |
|---|---|---|---|---|
| Magic `0xA5` se přijme, jiná hodnota nebo chybějící parametr se ignoruje (USB i BLE) | ano | ano | ano | ne |
| Vypnutí se odloží během záznamu výstřelu a výstřel se před vypnutím odešle celý | ano | ano | ano | ne |
| Čekající nastavení se před vypnutím uloží do `Preferences` | ano | ano | ano | ne |
| Bez BLE spojení (jen USB) se nic nepřipojuje ani nečeká | ano | ano | ano | ne |
| Odpojení BLE klienta a zastavení reklamy | ano | ano | jen volání maket | **ne**; nevím, jestli se fronta notifikací stihne odeslat a jestli klient dostane čisté odpojení |
| Skutečný vstup do System OFF a nulový běh CPU | ano | ano | jen maketa (vyhodí výjimku) | **ne** |
| Probuzení tlačítkem USER (SENSE low na P0.00, kód převzatý z příkladu jádra) | ano | ano | jen kontrola, že se SENSE nastaví | **ne**; předpoklad, že `kPinUserButton` je opravdu tlačítko USER a že má externí pull-up (jak píše komentář v jádře) |
| Zhasnutá LED během System OFF (stav výstupu se drží) | ano | ano | ne | **ne** |
| Proud v System OFF | – | – | – | **neměřeno** |

**Zvolené písmeno `v`.** Zadání chtělo `x`, ale `x` už ve 0.1.0 znamená „vrátit prahy na výchozí“, proto je vypnutí na `v`. Písmeno `p` se nepoužilo, protože stará verze `DryFireIDE.ino` měla `p` pro výpis posledního výstřelu.

**Rizika, na která dát pozor při prvním pokusu**
- Příkaz je v GATT zapisovatelný pro kohokoli v dosahu (žádné párování, kap. 13); magic `0xA5` chrání jen před náhodným zápisem, ne před zlým úmyslem.
- Když se deska po vypnutí neprobudí ani stiskem USER, odpojte a znovu připojte napájení (USB nebo baterii). Pokud by to nepomohlo, je to chyba k nahlášení.
- Jádro při vstupu do System OFF samo ještě zastavuje DMA a oscilátor (`enterSystemOffInternal` v `wiring_time.c`) a při selhání provede reset; to jsem jen přečetl, nezkoušel.

---

## 16. STATUS: `uptime_ms` a hodiny desky (0.2.0, **neověřeno na hardwaru**)

STATUS má teď payload 33 B (rámec 35 B). Nové pole `uptime_ms` (`u32` little-endian, payload offset 29) je `millis()` v okamžiku, kdy firmware skládá rámec STATUS (`makeStatus()`). Pole je přidané na konec, nic se nepřeskupilo; appka musí zvládnout i starší STATUS o 29 B (rámec 31 B). Na BLE se STATUS nevejde, když je limit notifikace pod 35 B (ve 0.1.x 31 B); firmware pak čeká jako dřív (kap. 2). Důvod: appka pošle pár příkazů 0x07, změří dobu odezvy a spočítá posun mezi hodinami telefonu a desky, aby mohla časovat výstřely vůči pípnutí.

**Jsou hodiny `uptime_ms` a `tMs` ze SHOT_HEADER (payload offset 37) stejné?** **Ano, ověřeno čtením kódu.** Obojí je `millis()` z jádra Arduino, bez dalšího čítače a bez offsetu: `tMs` se bere v `processSample()` (`trigMs = millis()` v okamžiku, kdy vzorek překročí práh rázu), `uptime_ms` v `makeStatus()` (`millis()` při skládání rámce). Obojí je `u32` v ms od startu desky a přeteče po ≈ 49,7 dnech. Časové razítko jednotlivých vzorků (`micros()`) se do rámců nedává, jen se z něj počítá frekvence. V simulaci na počítači test potvrdí, že `tMs` odpovídá `millis()` v okamžiku cvaknutí a že `uptime_ms` ve STATUS roste na téže ose. Nic se kvůli tomu měnit nemuselo.

Omezení, na hardwaru neměřeno: (a) `tMs` je okamžik, kdy `loop()` zpracoval vzorek, nikoli okamžik fyzického rázu; může se opozdit o jednu periodu vzorkování (≈ 2,4 ms), o filtr IMU a o případné zdržení smyčky (měření baterie blokuje ≈ 5 ms). (b) U BLE může hotový STATUS chvíli čekat na volné místo ve frontě notifikací, takže `uptime_ms` je o toto čekání starší než okamžik odeslání. Obě chyby jsou v řádu ms až desítek ms; skutečné hodnoty by změřilo až srovnání s vnějším časem.
