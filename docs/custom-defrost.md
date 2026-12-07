# Defrost-regeling

OpenAmber kan zelf bepalen wanneer de buitenunit ontdooit. Alle defrost-instellingen staan onder
**Instellingen → Geavanceerd → Defrost**:

| Tegel | Inhoud | Zichtbaar |
| --- | --- | --- |
| Algemeen | Defrost controle; bij OpenAmber ook het minimale interval en de bron buitenvochtigheid | altijd |
| Luchtvochtigheid | Drempel ijsteller, actuele vochtigheid en ijsteller | bij OpenAmber |
| Starttemperaturen unit | EEPROM-starttemperaturen van de buitenunit | bij Buitenunit |
| Einde defrost | EEPROM exit-temperatuur en maximale ontdooitijd | bij Buitenunit |
| Status | Status, draaitijd en laatste defrostduur | bij OpenAmber |

| Defrost controle | Wat er gebeurt |
| --- | --- |
| Buitenunit | De unit ontdooit zelf (standaard). OpenAmber houdt alleen statistiek bij. |
| OpenAmber | 3274 staat op master. OpenAmber start de defrost door werkmodus 4 te schrijven tijdens verwarmen met draaiende compressor. |

De stand wordt onthouden, ook na een herstart of update. OpenAmber schrijft 3274 net als de frequentietabellen:
één keer bij het initialiseren van de regeling (opstarten, herstart, update) en direct bij elke wissel van de stand.
Daarna wordt 3274 niet steeds opnieuw geschreven. Een Modbus-schrijfactie op 3274 wijzigt alleen het RAM van de
buitenunit, niet het EEPROM; na een stroomonderbreking van alleen de buitenunit staat 3274 weer op de EEPROM-waarde
tot OpenAmber opnieuw initialiseert of je de stand wisselt. Je kunt altijd wisselen, ook vanuit Home Assistant
(bijvoorbeeld naar Buitenunit als je niet thuis bent). Een defrost
die al loopt maakt eerst af; daarna zet OpenAmber werkmodus 4 terug naar verwarmen. Start een
geforceerde defrost niet, dan stopt de regeling met fout TO10 (zie Blokkades). De controle blijft bij OpenAmber;
alleen jij wisselt de stand.

## Wanneer wordt er ontdooid

Er wordt alleen ontdooid tijdens verwarmen met draaiende compressor en Ta tot 7 °C. Er zijn drie routes:

| Route | Wanneer |
| --- | --- |
| IJsteller | Alleen met vochtigheidssensor: na het minimale interval heeft de ijsteller de drempel bereikt |
| Spoel dicht | Na het minimale interval ligt Ta − Te 10 min boven 8 K, met of zonder vochtigheidssensor |
| Interval | Tp ligt 3 min onder −2 °C na het adaptieve interval (maximaal 120 min). Met een geldige vochtigheid pas na 4 uur (noodgrens) |

Het slot van 30 min van de buitenunit geldt altijd. Zonder vochtigheidssensor is het interval nooit langer dan
120 min, dus dan is de intervalroute ook het vangnet. Met een vochtigheidssensor bepaalt de ijsteller wanneer er
ontdooid wordt en is de intervalroute alleen een noodgrens na 4 uur draaitijd, voor een sensor die een geldige maar
verkeerde waarde geeft. Een vangnet van 120 min gaf op 27/28 november 2026 nog drie defrosts zonder rijp, net vóór de
ijsteller.

### Spoel dicht

Een spoel die dichtvriest laat weinig lucht meer door, waardoor de verdampingstemperatuur Te (uit de zuigdruk,
register 2132) ver onder Ta zakt. Normaal ligt Ta − Te tussen 3 en 6 K, met korte pieken bij het starten van de
compressor. Ligt het na de soft start 10 min boven 8 K (en is het minimale interval voorbij), dan wordt er ontdooid.
Deze route werkt ook zonder vochtigheidssensor, en vangt dus ook een sensor op die wegvalt of een verkeerde waarde geeft.
In de praktijk liep Ta − Te bij een dichtvriezende spoel binnen 10 min op van 4 naar 9 K en daarna tot 12–13 K, met Tp
van −3 naar −13 °C.

### Firmware 1.18, defrost-methode 4

De buitenunit-firmware 1.18 kent een stand 3275 = 4. Die vraagt een defrost aan als de verdampingstemperatuur Te
(uit de zuigdruk, register 2132) per Ta-band te ver onder Ta ligt, na een minimum-interval en met een tijdvangnet.
Dat is dezelfde soort startlijn als hieronder, alleen met Te in plaats van Tp, en zonder vochtigheid. De parameters
(3270, 3312, 3314, 3414–3421) staan op de Amber op 0, waardoor de unit met 3275 = 4 bijna continu zou ontdooien.
Zet die stand dus niet aan.

### Geen startlijn

Mitsubishi (technische handleiding SRK20-35ZSX-W, 17-SRK-T-228, hoofdstuk 17c) start een defrost als Tp een tijd
een vast verschil onder Ta ligt. Op de Amber werkt dat niet: met camerabeelden van de spoel (27/28 november 2026)
bleef Ta − Tp tussen 2,4 en 3,6 K, met én zonder rijp; bij de zwaarste rijp was het verschil juist het kleinst.
Ta − Tp zegt op de Amber dus niets over ijs, en die route is weggelaten.

### Interval

Na het adaptieve interval is een spoel onder −2 °C genoeg. Het interval past zich aan op de duur van de vorige
defrost die OpenAmber zelf startte, net als de Smart-stand van de buitenunit met 3341 = 0:

| Duur laatste defrost | Volgend interval |
| --- | --- |
| tot 3 min (weinig ijs) | +20 min, maximaal 120 min |
| 3 tot 5 min | gelijk |
| langer dan 5 min | −10 min |
| tot de maximale defrosttijd (3278) | terug naar het minimale interval |

De duur is de 2118-tijd van de geforceerde defrost. Die zegt veel over de hoeveelheid ijs: op 27/28 november 2026
(camerabeelden van de spoel) duurde een defrost zonder rijp 2:14–2:30, met lichte rijp 2:45–3:30 en met duidelijk witte
rijp 3:45–4:15. Langer dan 5 min betekent meer ijs dan toen bij de zwaarste rijp, dus dan was het interval te lang.

Het interval begint op het minimale interval (35 min, instelbaar van 30 tot 120 min) en is nooit korter dan 30 min. Zo ontdooit de regeling bij
vochtig weer vaker dan bij droog weer. Een defrost die de buitenunit zelf
startte, past het interval niet aan.

### IJsteller

Met een vochtigheidssensor telt OpenAmber hoeveel ijs er groeit: het verschil tussen de dampdruk van de buitenlucht
en de dampdruk boven ijs bij Tp (Pa), opgeteld over de compressortijd sinds de laatste defrost (Pa·h). Ligt de spoel
boven het rijppunt of op/boven 0 °C (dan condenseert er water, geen ijs), dan telt er niets bij. Bereikt de teller de **drempel ijsteller** (standaard 90 Pa·h), dan wordt
er na het minimale interval ontdooid. 0 zet de ijsteller uit; met een vochtigheidssensor blijft dan alleen de
noodgrens van 4 uur over.

De drempel past zich aan, net als het interval: duurt een defrost op de ijsteller (2118-tijd) tot 3 min, dan lag er
weinig ijs en gaat de drempel 10 Pa·h omhoog; duurt hij langer dan 5 min, dan 10 Pa·h omlaag. De correctie blijft
tussen −30 en +60 Pa·h rond de ingestelde drempel en wordt onthouden over een herstart. De sensor **Defrost drempel
ijsteller actueel** toont de drempel die nu geldt. Zo corrigeert de regeling zichzelf als de vochtigheidssensor te hoog
meet: een sensor die nat is of verzadigd raakt, blijft op 99 % staan en laat de teller ook bij een schone spoel oplopen.

Valt de Bluetooth-sensor weg, dan blijft de laatste geldige vochtigheid 6 uur gebruikt (buitenlucht verandert traag,
en een sensor met een koude batterij zwijgt vaak 's nachts). Pas daarna valt de regeling terug op het interval.

Ligt Tp 10 min boven +1 °C (met draaiende of stilstaande compressor, buiten een defrost), dan is de rijp gesmolten en
gaat de teller terug naar 0.

De sensor **Defrost ijsgroei** (Pa) toont het dampdrukverschil van dit moment (0 als er niet verwarmd wordt met de
compressor); **Defrost ijsteller** is daar de integraal van, en **Defrost draaitijd sinds defrost** de integraal van de
tijd met draaiende compressor. Beide worden onthouden over een herstart en gaan na elke defrost naar 0.
Zonder dat bleef de teller na een stop op een zachte dag staan, en ontdooide de regeling later een schone spoel.

Ter indicatie (november 2026, Ta −1 tot −3 °C): bij 90–95 % RV groeide de teller met 60–100 Pa per uur en lag er na
48 min zichtbaar ijs (uitvoering ±4 min). Bij 80 % RV was dat 25–50 Pa per uur en bleef de spoel na 48 min schoon
(uitvoering ±2 min). Daaruit kwam eerst 70 Pa·h, maar dat ging in de praktijk te vroeg af (uitvoering 90 s, bij
66 Pa·h nog geen rijp te zien). Met 90 Pa·h wordt het ±65–70 min bij mist en bij 80 % RV 2 tot 3,5 uur. In de nacht van 27/28 november 2026 (Ta −1 tot −3 °C) bereikte de teller 90 Pa·h na
74–118 min, en lag er bij alle zeven defrosts op de ijsteller zichtbaar rijp (2118-tijd 3:15–4:15).

## Instellingen

Alleen wat het moment van ontdooien bepaalt is instelbaar: de defrost controle, het minimale interval en de drempel ijsteller. De overige waarden (maximale Ta, maximaal
interval en bevestigingstijd) staan vast in `controllers/constants.h`.

## Blokkades

- **Slot van de buitenunit.** Na een geforceerde defrost voert de unit een nieuwe pas uit na 30 min
  compressortijd. OpenAmber vraagt in die tijd niets aan (een handmatige aanvraag wordt dan geweigerd). De tijd komt uit
  de eigen draaitijdteller, zodat dit niet van de firmware van de buitenunit afhangt.
- **Handmatig forceren.** Onder **Defrost → Status** staat de knop "Forceren" (alleen op het display). Die werkt
  alleen tijdens verwarmen met draaiende compressor en buiten het slot van 30 min; anders wordt hij geweigerd (in de
  log). De aanvraag gaat bij de volgende gelegenheid uit als trigger "Handmatig" en vervalt als het verwarmen met de
  compressor stopt.
- **Bevestiging.** Zet de unit 2118 niet binnen 120 s aan, dan neemt OpenAmber werkmodus 4 terug en gaat de regeling
  in fout **TO10 - Defrost start timeout**, zonder nieuwe poging. Net als de andere timeoutfouten stopt dat de
  warmtepomp tot je de fout reset ("Reset systeem timeout fouten" of de resetknop bij de storingen). Er wordt geen
  nieuwe defrost aangevraagd zolang TO10 actief is. Stopt de compressor voordat de defrost begint, dan neemt OpenAmber
  werkmodus 4 terug zonder fout.
- **Tijdens de aanvraag** houden de verwarmings- en tapwaterregeling de compressor aan en schrijven ze geen werkmodus;
  zodra 2118 opkomt, gaan ze verder zoals bij elke defrost.

Na de defrost zet OpenAmber werkmodus 4 direct terug naar verwarmen. Anders zou de unit 30 min later opnieuw
ontdooien.

## Optionele vochtigheidssensor

Met een geldige vochtigheid bepaalt de ijsteller wanneer er ontdooid wordt; het interval is dan alleen een noodgrens
bij 4 uur draaitijd. Die werkt ook bij een verkeerde of verlopen sensor. Geeft de sensor geen geldige waarde, dan
geldt weer het adaptieve interval.

Voorlopig worden alleen Bluetooth-sensoren ondersteund, dus alleen op de Waveshare-displays.

De bron staat onder **Defrost → Algemeen**, de andere instellingen onder **Defrost → Luchtvochtigheid**:

| Instelling | Standaard | Betekenis |
| --- | --- | --- |
| Bron buitenvochtigheid (Algemeen) | Geen | Een gekoppelde BLE-sensor. Zonder Bluetooth of gekoppelde sensor staat hier "Geen sensor beschikbaar". |
| Drempel ijsteller | 90 Pa·h | Ontdooien zodra er zoveel ijsaangroei geteld is (zie IJsteller). 0 = uit. |

Op dezelfde pagina staan de actuele vochtigheid en de ijsteller. Zolang er geen sensor gekozen is, zijn de drempel en
deze waarden grijs en niet te wijzigen.

Er is geen aparte schakelaar: de controle werkt zodra er een geldige vochtigheid is. Zonder geldige waarde (geen
sensor gekozen, of geen meting van de BLE-sensor in de laatste 10 min) doet de vochtigheid niet mee en werkt de
regeling zoals zonder sensor (met het adaptieve interval).

### Bluetooth-sensor (Waveshare-displays)

1. Zet Bluetooth aan onder **Instellingen → Connectiviteit → Bluetooth** en koppel de sensor (SwitchBot, BTHome of
   Xiaomi met ATC-firmware). Er zijn drie plekken voor sensoren, samen met de ruimtesensor.
2. Kies de sensor bij **Defrost → Algemeen → Bron buitenvochtigheid** (of in Home Assistant met de
   select "Luchtvochtigheid buiten bron").
OpenAmber zet de vochtigheid van die sensor dan in `outdoor_humidity`. Bij het ontkoppelen of uitzetten van Bluetooth
valt de bron terug op Geen.

### Plaatsing

Plaats de sensor in de aanzuiglucht van de buitenunit, beschut tegen regen en zon, en niet in de uitblaas (die lucht
is afgekoeld en altijd bijna 100 %). Een BLE-sensor moet binnen bereik van het display blijven; met een metalen
omkasting of een muur ertussen kan dat lastig zijn.

## Meten van een defrost

- **Defrostduur** (sensor "Laatste defrostduur"): hoe lang 2118 hoog was. Bij een defrost op eigen initiatief zet de
  buitenunit 2118 ongeveer 5 minuten vóór de echte defrost al aan (voorfase), dus dan zit die voorfase erin. Een
  geforceerde defrost heeft geen voorfase; alleen die past het interval aan.
- **Energie uit water:** warmte die de defrost uit het water haalde, in kJ: de integraal van het thermisch vermogen
  tijdens de defrost. Het thermisch vermogen wordt eens per minuut berekend, dus dit is een grove waarde.

Na elke defrost stuurt OpenAmber (met analytics aan) één bericht met deze waarden (het defrost-event), plus Ta, Tp en
vochtigheid bij de start, de compressortijd en de ijsteller sinds de vorige defrost, de defrost controle en de
programmaversie van de buitenunit (sleutels `dfa` t/m `dfg`, `dfi`, `dfk`, `dfn`, `dfo` en `dfp`; uitvoering `dfc` en
smelttijd `dfd` worden niet meer gemeten en zijn leeg).
