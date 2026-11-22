# navmaster-engine

Motore di routing per camion e auto scritto da zero in Kotlin, che riproduce la logica di calcolo di
[openrouteservice](https://github.com/GIScience/openrouteservice) (e del suo fork di GraphHopper) ed espone
la stessa API HTTP, così il client openrouteservice già presente in NavMaster/OsmAnd funziona senza modifiche.

- Profili: `driving-car`, `driving-hgv` (limiti di altezza, larghezza, lunghezza, peso, carico per asse,
  merci pericolose, tipi di mezzo pesante, divieti di svolta, pedaggi, `avoid_features`, `avoid_polygons`,
  `maximum_speed`, `extra_info`, istruzioni in italiano e inglese).
- Accelerazione: Contraction Hierarchies per le richieste senza restrizioni, "Core" per quelle con restrizioni.
- Documentazione: [docs/ARCHITETTURA.md](docs/ARCHITETTURA.md); analisi dei sorgenti originali in `docs/analisi/`.

## Requisiti

Java 17 (JDK). Gradle è incluso (`./gradlew`). Per i test serve `data/heidelberg.test.pbf` (nel repository).

## Costruire il grafo di una regione

```bash
curl -L -o data/lombardia.osm.pbf https://download.openstreetmap.fr/extracts/europe/italy/lombardia-latest.osm.pbf
./gradlew :engine-cli:installDist -q
JAVA_OPTS="-Xmx5g" engine-cli/build/install/engine-cli/bin/engine-cli import data/lombardia.osm.pbf graphs/lombardia --no-width-from-carriageway
```

`--no-width-from-carriageway` evita di usare il tag OSM `width` (larghezza della carreggiata) come limite di
larghezza per i camion, cosa che openrouteservice fa e che esclude molte strade normali
(vedi [docs/analisi/verifiche-stranezze.md](docs/analisi/verifiche-stranezze.md)). Senza l'opzione il
comportamento è identico a openrouteservice.

Altri comandi: `engine-cli info graphs/lombardia`, `engine-cli route graphs/lombardia 45.4642,9.19 45.6983,9.6773 --height=4 --weight=40`.

## Estensioni NavMaster dell'API

Chiavi in più rispetto a openrouteservice (un server ORS o un motore più vecchio le ignora):

| Chiave | Effetto |
|---|---|
| `options.profile_params.restrictions.adr_tunnel_code` | codice galleria ADR del carico, `"B"`…`"E"` (anche `"(C/D)"`): una galleria di categoria X è vietata ai codici ≤ X; senza codice, come ORS, ogni galleria ADR è vietata con `hazmat` |
| `options.profile_params.restrictions.hazmat_water` | merci inquinanti per le acque: vietate le strade con `hazmat:water=no` |
| `navmaster.avoid_penalty` | `avoid_features` come penalità (peso ×30) invece che come divieto: la strada da evitare si usa solo se non c'è altro modo |
| `navmaster.roads` | i fatti sulle strade del percorso (limiti, corsie, cartelli, pedaggi) |
| `navmaster.pass_through` | per punto, `true` dove si passa senza fermarsi (un «passa per di qui»): lì si prosegue nel verso d'arrivo come con `continue_straight`, alle soste (`false`) si può invertire; lunghezza = numero di punti (altrimenti 2003) |
| `navmaster.start_heading` | `"strict"` (con `bearings[0]`): la partenza nella direzione di marcia, per il ricalcolo quando il camion lascia il percorso. Aggancio alla strada nel verso giusto entro 40 m (o il raggio, se minore) con la deviazione di `bearings[0][1]` (altrimenti 45°); partire contro la direzione costa 3600 s invece di 300, anche da una torre; da un vicolo cieco si torna comunque indietro. Solo la partenza; altro valore o assente: come ORS |
| `navmaster.alternatives` | varianti del migliore con qualunque numero di punti e tra Paesi (non insieme ad `alternative_routes`: 2011): `{"count": 2..6, "tier1_factor", "max_factor", "tier1_km_factor", "max_km_factor", "allow_fewer_km", "budget_ms", "exclude_best"}`. Fonti: deviazioni autostradali cucite nel migliore, penalità esatte sul core, altri valichi; ogni feature ha `properties.navmaster.variant` (rank, livello, fonte, etichetta «via A21», firma, differenze), in `metadata.navmaster.alternatives` quante trovate e la nota |
| `alternative_routes` oltre `maximum_distance_alternative_routes` e tra Paesi | alternative coi punti di passaggio a lato del viaggio (`LongAlternatives`), invece dell'errore 2004 |

## Avviare il server

```bash
./gradlew :engine-server:installDist -q
JAVA_OPTS="-Xmx3g" engine-server/build/install/engine-server/bin/engine-server --graph=graphs/lombardia --port=8082 --api-key=scegli-una-chiave
```

Senza `--api-key` il server accetta tutte le richieste. Endpoint:

| Metodo | Percorso | Note |
|---|---|---|
| POST | `/ors/v2/directions/{profile}` | risposta JSON (`/json`) o `/geojson` |
| GET | `/ors/v2/directions/{profile}?start=lon,lat&end=lon,lat` | GeoJSON |
| GET | `/ors/v2/health`, `/ors/v2/status` | stato |

Con Docker: `docker compose up` (costruisce il grafo al primo avvio da `data/lombardia.osm.pbf`).

## Prova con NavMaster (tablet sulla stessa Wi-Fi)

1. Trova l'IP del Mac (`ipconfig getifaddr en0`) e avvia il server come sopra.
2. Nell'app: *Impostazioni → Navigazione → Tipo di navigazione → Motore online → openrouteservice*,
   URL `http://IP-DEL-MAC:8082/ors/v2/directions/`, veicolo `driving-hgv`, chiave API se impostata.
3. Con la patch `docs/navmaster-app/navmaster_ors_patch.py` applicata alla build, l'app invia anche
   altezza/peso/larghezza/lunghezza del profilo camion; senza patch calcola come camion generico.

## Integrazione offline nell'app NavMaster (OsmAnd)

Il motore gira dentro l'APK, senza server. Serve il jar unico del modulo core:

```bash
./gradlew :engine-core:androidJar
cp engine-core/build/libs/navmaster-engine-core.jar ../navmaster/libs/
```

Nella cartella `navmaster/` del fork di OsmAnd ci sono `NavMasterLocalEngine.java` (un "motore online"
di tipo openrouteservice che calcola in locale e produce lo stesso GeoJSON) e `patch_engine.py`, chiamato
da `apply.sh` alla build: aggiunge il jar alle dipendenze, registra il motore in `EngineType`, fa calcolare
in locale `OnlineRoutingHelper` e la scheda "Prova", e invia al motore le misure del camion del profilo.

Sul tablet il grafo va copiato nella cartella dati di OsmAnd, sottocartella `navmaster/graph/`
(tutti i file della cartella prodotta da `engine-cli import`). Nell'app: *Impostazioni → profilo Camion →
Impostazioni di navigazione → Tipo di navigazione → Aggiungi motore di routing online → tipo "NavMaster (offline)"*,
veicolo HGV. Se il grafo manca, il messaggio d'errore riporta il percorso esatto in cui copiarlo.

## Test

```bash
./gradlew test
```
