# Protokol NDH Zenit (verze 1)

[English version](PROTOCOL.en.md)

Závazná definice binárního protokolu mezi firmwarem a appkou. Vychází ze specifikace kap. 7.3; kde spec nechává volnost, je tu rozhodnutí (označeno **Upřesnění**) a je zapsané i v `DECISIONS.md`.

**Stav: návrh, na hardwaru neověřeno.** Appka (kódování/dekódování, CRC, skládání výstřelu) je pokrytá testy. Firmware tento protokol zatím jen implementuje na papíře a musí se vyzkoušet na desce.

**Novinky ve firmwaru 0.2.0, na hardwaru neověřeno:** příkaz 0x0A POWER_OFF a pole `uptime_ms` ve STATUS (payload 33 B místo 29 B). Obojí je jen přidané na konec / do volného kódu; starší rámce a příkazy se nemění.

Produkt se dřív jmenoval „NDH DryFire“, teď je „NDH Zenit“. **Na drátě se nic nepřejmenovalo kromě jména zařízení v Bluetooth** (`NDH-Zenit`): magic `'D'`,`'F'` v SHOT_HEADER i UUID zůstávají beze změny.

Všechna čísla jsou **little-endian**. `f32` = IEEE 754 float32.

## Přenosové vrstvy

| Vrstva | Jak se rámec přenáší |
|---|---|
| Bluetooth LE | jeden rámec = jedna notifikace (Data) nebo jeden zápis (Control) |
| USB serial (115200) | deska → appka: řádek `F:<base64 rámce>\n`; appka → deska: řádek `C:<base64 příkazu>\n`. Všechny ostatní řádky jsou textová diagnostika a appka je ignoruje (kromě přehrání starého logu, viz kap. 7.3 spec). |

## GATT

Zařízení se reklamuje jako `NDH-Zenit` (firmware 0.1.x: `NDH-DryFire`) a v reklamě má UUID služby. Appka má filtrovat podle UUID služby, ne podle jména.

| Prvek | UUID | Vlastnost |
|---|---|---|
| Služba | `d5b00001-dce6-481c-8339-f16796477682` | |
| Control | `d5b00002-dce6-481c-8339-f16796477682` | Write / Write without response |
| Data | `d5b00003-dce6-481c-8339-f16796477682` | Notify |
| Info | `d5b00004-dce6-481c-8339-f16796477682` | Read |

**Info** (Upřesnění): UTF-8 text `fw=0.3.0;proto=1;rate=416;mtu=247`.

## Control (appka → deska)

`kód (u8) · parametry`

| Kód | Příkaz | Parametry |
|---|---|---|
| 0x01 | Vynulovat gyro teď | – |
| 0x02 | Kalibrovat osu hlavně | – |
| 0x03 | Nastavit práh rázu | `f32` g |
| 0x04 | Nastavit práh zvuku | `u16` |
| 0x05 | Nastavit odstup mezi výstřely | `u16` ms |
| 0x06 | Živý přenos zap/vyp | `u8` 0/1 |
| 0x07 | Poslat stav | – |
| 0x08 | Znovu poslat výstřel | `u16` id |
| 0x0A | Vypnout desku (System OFF), **neověřeno na hardwaru** | `u8` magic `0xA5` |

Upřesnění: pokud je ve firmwaru volitelná podmínka klidu před rázem (kap. 6.2 bod 3), zapíná a vypíná se příkazem 0x09 `u8` 0/1 (od firmwaru 0.3.0 je **ve výchozím stavu vypnutá**; **přidáno**, spec ho zatím nemá; riziko „detekce odmítá skutečná cvaknutí“, kap. 2 a 10).

### 0x0A POWER_OFF (přidáno ve firmwaru 0.2.0, neověřeno na hardwaru)

Bajty příkazu: `0A A5`. Parametr `u8` musí být přesně `0xA5`; **jiná hodnota nebo chybějící parametr se ignoruje** (deska se nevypne a neodpoví ani STATUS, ani ERROR). Stejně na Control (BLE) i na USB (`C:<base64 0A A5>`).

Chování desky po přijetí správného příkazu:

1. Běží-li právě záznam výstřelu, vypnutí se odloží, dokud se nedokončí. Pak deska počká na dosílání výstřelu na kanál, ze kterého příkaz přišel, ale nejvýš 2 s od přijetí příkazu (nedokončený přenos se pak zahodí; výstřel zůstane jen v RAM, která se vypnutím smaže).
2. Uloží čekající nastavení (prahy) do paměti desky, zhasne LED, odpojí Bluetooth klienta (bez připojení se tento krok přeskočí) a vstoupí do **System OFF**.
3. **Potvrzení neexistuje.** Appka pozná vypnutí podle toho, že se spojení přeruší (BLE odpojení / USB přestane odpovídat). Nepřijde STATUS ani ERROR.

**Probuzení po Bluetooth ani po USB příkazu není možné.** Probudí ji jen **krátký stisk tlačítka USER** na desce (GPIO SENSE low, P0.00); když je deska napájená jen baterií, pomůže i odpojení a znovupřipojení napájení. Po probuzení deska nabíhá jako po resetu (nic se nedrží v RAM; výstřely v RAM a jejich id se ztratí, nastavení z paměti desky zůstane). Appka musí po vypnutí uživateli říct, že se deska zapíná tlačítkem.

Ladění přes Serial Monitor: textový příkaz `v`.

## Data (deska → appka)

Každá notifikace: `typ (u8) · pořadí (u8) · payload`. Pořadí je počítadlo všech odeslaných notifikací modulo 256 (appka s ním pozná vypadlý rámec).

| Typ | Název |
|---|---|
| 0x01 | SHOT_HEADER |
| 0x02 | SHOT_CHUNK |
| 0x03 | SHOT_END |
| 0x10 | STATUS |
| 0x20 | LIVE |
| 0x30 | ERROR |

### 0x01 SHOT_HEADER (payload 56 B)

| Offset | Typ | Pole |
|---|---|---|
| 0 | u8[2] | magic `'D'`,`'F'` |
| 2 | u8 | verze protokolu (1) |
| 3 | u16 | id výstřelu |
| 5 | u16 | n = počet vzorků |
| 7 | u16 | index vzorku t = 0 (cvaknutí) |
| 9 | u16 | vzorkování × 10 (4160 = 416,0 Hz) |
| 11 | f32 | gyro: °/s na LSB |
| 15 | f32 | akcel: g na LSB |
| 19 | f32[3] | bias gyra v LSB |
| 31 | f32 | špičkový ráz (g) |
| 35 | u16 | špičkový zvuk (bloky ÷ 100 jako v kap. 6.1) |
| 37 | u32 | čas od zapnutí (ms), okamžik t = 0. Je to `millis()` desky, **stejné hodiny jako `uptime_ms` ve STATUS** (offset 29) |
| 41 | u8[3] | verze firmwaru major, minor, patch |
| 44 | f32[3] | osa hlavně v souřadnicích desky (**Upřesnění**: spec ji v hlavičce nemá, datový model 9.3 ji ale ukládá u každého výstřelu) |

Celkem 56 B payload (+ 2 B typ a pořadí).

### 0x02 SHOT_CHUNK

`offset (u16, index prvního vzorku v tomto kuse) · vzorky` (**Upřesnění**: offset navíc, aby šlo poznat díru). Vzorek = 12 B: `gx,gy,gz,ax,ay,az` jako `i16`, nejstarší první. Počet vzorků v kuse = (délka payloadu − 2) / 12. Kusy jdou za sebou bez mezer: offset kusu = součet vzorků předchozích kusů.

Velikost kusu podle sjednaného MTU (payload notifikace = MTU − 3, mínus 2 B hlavičky rámce, mínus 2 B offsetu; zaokrouhlit dolů na násobek 12). Minimálně 1 vzorek na kus. Firmware musí MTU zjistit z linkové vrstvy, appka si ho nesmí předpokládat.

### 0x03 SHOT_END (payload 4 B)

`id (u16) · crc16 (u16)`. CRC je **CRC-16/CCITT-FALSE** (poly 0x1021, init 0xFFFF, bez reflexe, bez xorout) přes **všechny bajty vzorků** v pořadí, v jakém byly odeslány (n × 12 B), bez hlaviček kusů. Kontrolní hodnota pro řetězec `123456789` je `0x29B1`.

### 0x10 STATUS (payload 33 B)

| Offset | Typ | Pole |
|---|---|---|
| 0 | u8 | baterie %, 255 = neznámo |
| 1 | u8 | kalibrace: bit0 nula gyra, bit1 osa hlavně, bit2 cant |
| 2 | f32 | práh rázu (g) |
| 6 | u16 | práh zvuku |
| 8 | u16 | odstup mezi výstřely (ms) |
| 10 | u8 | živý přenos zapnut (0/1) |
| 11 | u8[3] | verze firmwaru |
| 14 | u8 | počet výstřelů držených v RAM |
| 15 | u16 | id posledního výstřelu |
| 17 | f32[3] | osa hlavně (**Upřesnění**, appka si ji ukládá do zbraně) |
| 29 | u32 | `uptime_ms` = `millis()` desky v okamžiku, kdy se rámec skládá (**přidáno ve firmwaru 0.2.0, neověřeno na hardwaru**) |

Celý rámec STATUS má 35 B (2 B typ a pořadí + 33 B payload). Pole `uptime_ms` je přidané **na konec**, nic před ním se nepřeskupilo. **STATUS bez tohoto pole (payload 29 B, rámec 31 B) = starší firmware (0.1.x), appka to toleruje.**

K čemu `uptime_ms`: appka pošle několik příkazů 0x07 (poslat stav), změří dobu odezvy a z ní spočítá posun mezi hodinami telefonu a desky. Pak může časy výstřelů (`čas od zapnutí` v SHOT_HEADER) přepočítat na hodiny telefonu, např. vůči pípnutí. Hodiny jsou stejné jako v SHOT_HEADER (obě pole berou `millis()` ve firmwaru), jen odsazené o dobu, která uplynula mezi okamžikem t = 0 a složením STATUS. Hodnota je `u32` v ms, přeteče po ≈ 49,7 dnech. Rámec se skládá těsně před odesláním, ale u BLE může chvíli čekat na volné místo ve frontě jádra; chyba je tedy v řádu ms až desítek ms, na hardwaru neměřeno. Minimální limit jedné notifikace pro STATUS je teď 35 B (dřív 31 B).

### 0x20 LIVE (payload 48 B)

4 vzorky po 12 B (jako ve výstřelu), zobrazení 50 Hz.

### 0x30 ERROR (payload 1 B)

| Kód | Význam |
|---|---|
| 1 | IMU neodpovídá |
| 2 | kalibrace gyra selhala (pohyb) |
| 3 | kalibrace osy hlavně selhala (pohyb nebo špatný vektor) |
| 4 | neznámý výstřel (příkaz 0x08 s neznámým id) |
| 5 | plná paměť |

## Opakování výstřelu

Po SHOT_END appka ověří CRC. Při chybě (nebo vypadlém rámci) pošle příkaz 0x08 s id výstřelu. Deska drží posledních ≥ 5 výstřelů v RAM a pošle je znovu (stejné id). Appka zkusí opakování nejvýše 2×, pak výstřel zahodí a ukáže to uživateli.
