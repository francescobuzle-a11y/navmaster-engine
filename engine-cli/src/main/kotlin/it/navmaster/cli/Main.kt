package it.navmaster.cli

import it.navmaster.engine.osm.TruckBlock
import it.navmaster.engine.routing.DetourScan
import it.navmaster.engine.Engine
import it.navmaster.engine.RouteOptions
import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.ch.CoreLandmarks
import it.navmaster.engine.osm.OsmGraphImporter
import it.navmaster.engine.profile.AvoidFeatureFlags
import it.navmaster.engine.weighting.VehicleParameters
import it.navmaster.engine.weighting.WeightingMethod
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.profile.HgvProfile
import it.navmaster.engine.profile.VehicleProfile
import it.navmaster.engine.profile.VehicleProfileOptions
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.profile.HgvLegalSpeeds
import it.navmaster.engine.storage.BaseGraph
import it.navmaster.engine.terrain.HgtDem
import it.navmaster.engine.storage.GraphDirectory
import it.navmaster.engine.storage.GraphEncoding
import it.navmaster.engine.storage.TurnCostEncoding
import it.navmaster.engine.storage.TurnCostStorage
import java.io.File
import kotlin.system.exitProcess

private const val USAGE = """
navmaster-engine

  import <file.osm.pbf> <cartella-grafo> [--profiles=car,hgv] [--speed-model=navmaster|ors] [--country=IT] [--dem=<cartella .hgt> [--dem-source=copernicus-glo90]] [--no-ch] [--no-width-from-carriageway] [--no-toll-nodes] [--mmap] [--core=narrow] [--landmark-sets=tollways,highways] [--report=<file.tsv>]
                                         costruisce il grafo (--mmap: file su disco invece che in RAM; --core=narrow: core ridotto, senza autostrade e strade veloci;
                                         --landmark-sets: gli insiemi di landmark in più, con quelle strade escluse, come gli `lmsets` di ORS; predefinito tollways, `none` per nessuno;
                                         --speed-model: navmaster (predefinito: cartello, legge del Paese, ritardi a semafori, stop, precedenze e rotatorie)
                                         o ors (accelerazione per way di openrouteservice, per il confronto con ORS); --country: Paese ISO dei limiti legali del camion;
                                         --dem: celle .hgt SRTM (N46E011.hgt) per le salite e le discese del camion, solo col modello navmaster;
                                         --dem-source: la fonte scritta nel grafo, altrimenti il file SOURCE della cartella o «hgt»;
                                         --report: le barriere e i divieti che chiudono il camion sulle strade principali, con la sua deviazione)
  info <cartella-grafo>                                          riepilogo del grafo
  rotonde <cartella-grafo> [--report=<file.tsv>] [--profile=heavyvehicle]
                                         controlla che ogni rotonda (anelli e mini-rotatorie) sia annunciata come rotonda
                                         con la sua uscita; --report: i casi da guardare (anelli interrotti, rotonde senza etichetta…)
  route <cartella-grafo> <lat,lon> <lat,lon> [--profile=driving-hgv] [--weighting=fastest|shortest|recommended]
        [--avoid=highways,tollways,ferries,fords] [--height=4.0 --weight=40 --width=2.55 --length=18.75 --hazmat] [--no-turn-costs] [--no-ch]
"""

fun main(args: Array<String>) {
    if (args.isEmpty()) { println(USAGE.trimIndent()); exitProcess(1) }
    when (args[0]) {
        "import" -> importGraph(args.drop(1))
        "info" -> info(args.drop(1))
        "route" -> route(args.drop(1))
        "bench" -> bench(args.drop(1))
        "rotonde" -> roundabouts(args.drop(1))
        else -> { println("comando sconosciuto: ${args[0]}\n${USAGE.trimIndent()}"); exitProcess(1) }
    }
}

/** Il controllo di tutte le rotonde del grafo ([it.navmaster.engine.instructions.RoundaboutAudit]). */
private fun roundabouts(args: List<String>) {
    val positional = args.filter { !it.startsWith("--") }
    require(positional.size == 1) { "uso: rotonde <cartella-grafo> [--report=<file.tsv>] [--profile=heavyvehicle]" }
    RoutingGraph.load(File(positional[0])).use { rg ->
        val t0 = System.nanoTime()
        val r = it.navmaster.engine.instructions.RoundaboutAudit(rg, opt(args, "profile") ?: "heavyvehicle").run()
        print(r)
        println("tempo: ${(System.nanoTime() - t0) / 1_000_000_000} s")
        opt(args, "report")?.let { f ->
            File(f).absoluteFile.parentFile?.mkdirs()
            File(f).printWriter().use { w ->
                w.println("tipo\tlat\tlon\tdettaglio")
                for (x in r.findings.sortedBy { it.kind }) w.println(x.tsv())
            }
            println("rapporto: $f (${r.findings.size} righe)")
        }
    }
}

/** Misura i tempi medi di calcolo a JVM calda su coppie casuali di nodi, per ciascun algoritmo. */
private fun bench(args: List<String>) {
    val positional = args.filter { !it.startsWith("--") }
    require(positional.size == 1) { "uso: bench <cartella-grafo> [--n=200]" }
    val n = opt(args, "n")?.toInt() ?: 200
    RoutingGraph.load(File(positional[0])).use { rg ->
        val g = rg.graph
        val rnd = java.util.Random(42)
        val pairs = (0 until n).map {
            val a = rnd.nextInt(g.nodeCount); val b = rnd.nextInt(g.nodeCount)
            doubleArrayOf(g.lat(a), g.lon(a), g.lat(b), g.lon(b))
        }
        val scenarios = listOf(
            "camion, CH (nessuna restrizione)" to RouteOptions(profile = "driving-hgv", turnCosts = false),
            "camion, Core edge-based (4 m, 40 t, divieti di svolta)" to RouteOptions(profile = "driving-hgv", vehicleParameters = VehicleParameters(height = 4.0, weight = 40.0)),
            "camion, Dijkstra edge-based (stesse restrizioni, senza preparazioni)" to RouteOptions(profile = "driving-hgv", vehicleParameters = VehicleParameters(height = 4.0, weight = 40.0), allowCH = false),
            "auto, CH" to RouteOptions(profile = "driving-car", weighting = WeightingMethod.FASTEST, turnCosts = false),
        )
        for ((label, options) in scenarios) {
            val router = rg.router(options)
            var ok = 0; var totalNs = 0L; var totalKm = 0.0; var maxNs = 0L
            for ((i, p) in pairs.withIndex()) {
                val t0 = System.nanoTime()
                try {
                    val path = router.route(router.snap(p[0], p[1], 1000.0, 0), router.snap(p[2], p[3], 1000.0, 1))
                    val dt = System.nanoTime() - t0
                    if (i >= n / 10) { ok++; totalNs += dt; totalKm += path.distance / 1000; if (dt > maxNs) maxNs = dt } // il primo 10 % scalda la JVM
                } catch (e: Exception) { /* punto non agganciabile o non raggiungibile */ }
            }
            println("%-70s %4d percorsi, media %.1f ms, max %.0f ms, lunghezza media %.0f km (%s)".format(label, ok, totalNs / 1e6 / maxOf(1, ok), maxNs / 1e6, totalKm / maxOf(1, ok), router.algorithm))
        }
    }
}

private fun opt(args: List<String>, name: String): String? = args.firstOrNull { it.startsWith("--$name=") }?.substringAfter('=')

private fun route(args: List<String>) {
    val positional = args.filter { !it.startsWith("--") }
    require(positional.size == 3) { "uso: route <cartella-grafo> <lat,lon> <lat,lon>" }
    val (fromLat, fromLon) = positional[1].split(',').map { it.trim().toDouble() }
    val (toLat, toLon) = positional[2].split(',').map { it.trim().toDouble() }
    val params = VehicleParameters(
        height = opt(args, "height")?.toDouble() ?: 0.0, weight = opt(args, "weight")?.toDouble() ?: 0.0,
        width = opt(args, "width")?.toDouble() ?: 0.0, length = opt(args, "length")?.toDouble() ?: 0.0,
        axleLoad = opt(args, "axleload")?.toDouble() ?: 0.0, hazmat = args.contains("--hazmat"),
    )
    val options = RouteOptions(
        profile = opt(args, "profile") ?: "driving-hgv",
        weighting = WeightingMethod.valueOf((opt(args, "weighting") ?: "recommended").uppercase()),
        avoidFeatures = (opt(args, "avoid") ?: "").split(',').filter { it.isNotBlank() }.fold(0) { acc, s -> acc or AvoidFeatureFlags.fromString(s) },
        vehicleParameters = if (params.hasAttributes) params else null,
        maximumSpeed = opt(args, "max-speed")?.toDouble() ?: Double.POSITIVE_INFINITY,
        turnCosts = !args.contains("--no-turn-costs"),
        allowCH = !args.contains("--no-ch"),
    )
    val t0 = System.nanoTime()
    RoutingGraph.load(File(positional[0])).use { rg ->
        val loadMs = (System.nanoTime() - t0) / 1e6
        val router = rg.router(options)
        val t1 = System.nanoTime()
        val from = router.snap(fromLat, fromLon, options.maximumSnappingRadius, 0); val to = router.snap(toLat, toLon, options.maximumSnappingRadius, 1)
        val alternatives = opt(args, "alternatives")?.toInt() ?: 0
        val paths = if (alternatives > 0) router.alternatives(from, to, 1 + alternatives, 1.4, 0.6) else listOf(router.route(from, to))
        val routeMs = (System.nanoTime() - t1) / 1e6
        for ((i, path) in paths.withIndex()) {
            println("percorso ${i + 1}/${paths.size}, profilo ${options.profile} (${options.weighting.name.lowercase()}, ${if (alternatives > 0) "alternative" else router.algorithm}): %.1f km, %d min %d s, peso %.1f, %d archi".format(
                path.distance / 1000, path.millis / 60000, path.millis / 1000 % 60, path.weight, path.edges.size))
            if (!args.contains("--quiet")) {
                var last = ""
                for (e in path.edges) if (e.name != last && e.name.isNotEmpty()) { println("  - ${e.name}"); last = e.name }
            }
        }
        println("caricamento %.0f ms, calcolo %.1f ms".format(loadMs, routeMs))
    }
}

fun profilesFromArgs(args: List<String>): List<VehicleProfile> {
    val spec = args.firstOrNull { it.startsWith("--profiles=") }?.substringAfter('=') ?: "car,hgv"
    val model = SpeedModel.parse(opt(args, "speed-model") ?: "navmaster")
    val country = opt(args, "country")?.trim()?.uppercase()?.takeIf { it.isNotEmpty() }
    if (country != null) require(country.length == 2 && country.all { it in 'A'..'Z' }) { "--country vuole un codice ISO di due lettere: $country" }
    return spec.split(',').map {
        when (it.trim()) {
            "car", "driving-car" -> if (model == SpeedModel.ORS) CarProfile()
                else CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = model, country = country))
            "hgv", "driving-hgv", "truck" -> if (model == SpeedModel.ORS) HgvProfile()
                else HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = model, country = country))
            else -> error("profilo sconosciuto: $it")
        }
    }
}

/**
 * Il modello del terreno dell'import: la cartella di `--dem` e la sua fonte (`--dem-source`, altrimenti il
 * file SOURCE della cartella, altrimenti «hgt»); (null, null) senza `--dem`. Solo col modello navmaster:
 * il confronto con ORS non deve mai averlo, e `--dem` con `--speed-model=ors` è un errore.
 */
fun demFromArgs(args: List<String>, profiles: List<VehicleProfile>): Pair<File?, String?> {
    val demDir = opt(args, "dem")?.takeIf { it.isNotBlank() }?.let { File(it) } ?: return null to null
    require(profiles.all { it.options.speedModel == SpeedModel.NAVMASTER }) { "--dem vale solo col modello navmaster, non con --speed-model=ors" }
    require(demDir.isDirectory) { "--dem: $demDir non è una cartella" }
    val source = opt(args, "dem-source")?.takeIf { it.isNotBlank() }
        ?: File(demDir, "SOURCE").takeIf { it.isFile }?.readText()?.trim()?.takeIf { it.isNotEmpty() } ?: "hgt"
    return demDir to source
}

private fun importGraph(args: List<String>) {
    val positional = args.filter { !it.startsWith("--") }
    require(positional.size == 2) { "uso: import <file.osm.pbf> <cartella-grafo>" }
    val pbf = File(positional[0]); val dir = File(positional[1])
    val profiles = profilesFromArgs(args)
    val (demDir, demSource) = demFromArgs(args, profiles)
    val dem = demDir?.let { d -> HgtDem(d) }
    val importOptions = it.navmaster.engine.osm.ImportOptions(widthFromCarriageway = !args.contains("--no-width-from-carriageway"), tollNodes = !args.contains("--no-toll-nodes"),
        dem = dem, demSource = demSource)
    println("${Engine.NAME}: import di $pbf → $dir, profili ${profiles.map { it.name }}" + if (!importOptions.widthFromCarriageway) " (tag width ignorato)" else "")
    val model = profiles.first().options.speedModel
    val country = profiles.first().options.country
    println("modello delle velocità: ${model.id}" + (country?.let { ", Paese $it" + if (HgvLegalSpeeds.knows(it)) "" else " (limiti legali di riserva)" } ?: ""))
    if (model == SpeedModel.NAVMASTER && country == null) println("nessun Paese: limiti legali di riserva")
    if (dem != null && demSource != null) println("terreno: DEM $demDir ($demSource, ${dem.tileCount()} celle .hgt) per le pendenze del camion")
    else if (model == SpeedModel.NAVMASTER) println("terreno: senza DEM (solo le curve del camion)")
    val (rg, stats) = RoutingGraph.build(pbf, dir, profiles, mmap = args.contains("--mmap"), importOptions = importOptions)
    rg.use {
        println("nodi OSM %,d, way %,d (accettate %,d)".format(stats.osmNodes, stats.osmWays, stats.acceptedWays))
        println("grafo: %,d nodi, %,d archi (%,d pillar, %,d archi barriera), divieti di svolta %,d applicati su %,d, %.1f s".format(
            stats.towers, stats.edges, stats.pillars, stats.barrierEdges, stats.turnRestrictions, stats.turnRestrictionRelations, stats.millis / 1000.0))
        if (importOptions.tollNodes) println("archi a pedaggio per un casello o un portale: %,d".format(stats.tollNodeEdges))
        if (stats.delayEvents.isNotEmpty()) {
            val names = mapOf("SIGNALS" to "semafori", "STOP" to "stop", "GIVE_WAY" to "precedenze scritte", "IMPLIED_GIVE_WAY" to "precedenze implicite",
                "ROUNDABOUT_ENTRY" to "ingressi in rotatoria", "MINI_ROUNDABOUT" to "mini-rotatorie", "TOLL" to "caselli", "RAIL" to "passaggi a livello",
                "CROSSING_SIGNALS" to "semafori pedonali")
            println("ritardi ai nodi: " + stats.delayEvents.entries.joinToString(", ") { "${names[it.key] ?: it.key} %,d".format(it.value) })
            println("archi con ritardo: %,d (%.1f %%)".format(stats.delayedEdges, 100.0 * stats.delayedEdges / maxOf(1, stats.edges)))
        }
        if (stats.hgvSpeedByClass.isNotEmpty())
            println("camion, velocità media per classe (km/h, pesata per lunghezza): " + stats.hgvSpeedByClass.entries.joinToString(", ") { "%s %.1f".format(it.key, it.value) })
        if (!stats.hgvSlowSignedShare.isNaN())
            println("camion sotto 30 km/h su primary e secondary con cartello > 50: %.2f %% dei km".format(100 * stats.hgvSlowSignedShare))
        // divieti di transito dei mezzi pesanti (solo grafi NAVMASTER): i km per classe dicono se finiscono su autostrade o superstrade
        if (stats.hgvTransitEdges > 0)
            println("archi vietati al transito dei camion: %,d (km per classe: %s)".format(stats.hgvTransitEdges,
                stats.hgvTransitKmByClass.entries.joinToString(", ") { "%s %.1f".format(it.key, it.value) }))
        // divieto di sorpasso per i camion (solo grafi NAVMASTER, solo per la guida): i km da confrontare con OSM (Overpass)
        if (stats.noOvertakingHgvKmByClass.isNotEmpty() || stats.noOvertakingHgvConditionalKmByClass.isNotEmpty())
            println("divieto di sorpasso camion, km per classe: sempre %s; a orario o peso %s".format(
                stats.noOvertakingHgvKmByClass.entries.joinToString(", ") { "%s %.1f".format(it.key, it.value) },
                stats.noOvertakingHgvConditionalKmByClass.entries.joinToString(", ") { "%s %.1f".format(it.key, it.value) }))
        if (dem != null && !stats.demUsed) println("terreno: il DEM non ha dato nessuna quota alle strade del camion (celle fuori dal riquadro?): grafo senza terrain/dem_source")
        stats.terrain?.let { t ->
            if (t.dem) println("terreno, DEM: %.1f %% dei km del camion coperti (%,.0f km per senso), %d celle aperte".format(100 * t.demCoverage, t.km, dem?.openedTiles ?: 0))
            println("terreno, camion: pendenza %,.0f km frenati, %,.0f min persi; curve %,d, %,.0f min persi; insieme %,.0f min (%,d sensi d'arco cambiati)".format(
                t.slopeKm, t.slopeLossMin, t.curves, t.curveLossMin, t.lossMin, t.changedEdgeDirections))
            // in pianura vicino a zero: altrimenti è il rumore del DEM (boschi, paesi) a frenare il camion
            if (t.dem) println("terreno, camion frenato dalla pendenza (quota dei km per classe): " +
                t.slopeShareByClass.entries.joinToString(", ") { "%s %.2f %%".format(it.key, 100 * it.value) })
            println("terreno, curve: %.2f s/km persi in media, %.2f %% dei sensi d'arco cambiati".format(
                if (t.km > 0) t.curveLossMin * 60 / t.km else 0.0, if (it.graph.edgeCount > 0) 100.0 * t.changedEdgeDirections / (2.0 * it.graph.edgeCount) else 0.0))
        }
        // sbarre e divieti che chiudono il camion sulle strade principali (rapporto dell'import, --report)
        if (stats.hgvOpenGates > 0) println("camion, sbarre e cancelli aperti su strade principali e corsie dei camion: %,d".format(stats.hgvOpenGates))
        val (barriers, bans) = stats.truckBlocks.partition { b -> b.kind == TruckBlock.Kind.BARRIER }
        println("camion, punti chiusi su strade principali e corsie dei camion: %,d barriere, %,d way vietate (aperte all'auto)".format(barriers.size, bans.size))
        // il rapporto si scrive sempre (anche vuoto, con l'intestazione): un file per Paese nella CI
        opt(args, "report")?.let { path ->
            val t0 = System.currentTimeMillis()
            val results = DetourScan.run(it, stats.truckBlocks)
            val shown = DetourScan.stretches(results)
            DetourScan.write(File(path), results)
            println("camion, deviazioni: %,d tratti nel rapporto %s (%,d punti, %.1f s)".format(shown.size, path, shown.sumOf { g -> g.size }, (System.currentTimeMillis() - t0) / 1000.0))
            // i tratti senza la strada del camion, per motivo (nessuna nel Paese: di solito un confine)
            shown.mapNotNull { g -> DetourScan.missText(g.first()) }.groupingBy { m -> m }.eachCount().takeIf { m -> m.isNotEmpty() }
                ?.let { m -> println("camion, tratti senza deviazione: " + m.entries.joinToString { e -> "${e.value} ${e.key}" }) }
            for (g in shown.take(25)) {
                val r = g.first()
                val b = r.block
                println("  %s %s/%d %s (%s) %s: auto %.1f km, camion %s".format(
                    if (b.kind == TruckBlock.Kind.BARRIER) "barriera" else "divieto",
                    if (b.kind == TruckBlock.Kind.BARRIER) "node" else "way", b.osmId, b.road, b.highway, b.cause,
                    r.carM / 1000, DetourScan.missText(r) ?: "%.1f km, %.0f min".format(r.detourM / 1000, r.detourS / 60)) +
                    if (g.size > 1) " (+${g.size - 1} way del tratto)" else "")
            }
        }
        println("bbox: ${it.graph.bounds}")
        println("priorità del peso consigliato: ${it.encoding.priorityModel.id}")
        val sets = opt(args, "landmark-sets")?.let { v -> if (v == "none") emptyList() else v.split(',').map { CoreLandmarks.parseSetName(it) }.filter { it != 0 } }
            ?: RoutingGraph.DEFAULT_LANDMARK_SETS
        if (!args.contains("--no-ch")) it.prepareCH(log = { msg -> println(msg) }, coreWide = opt(args, "core") != "narrow", landmarkSets = sets)
    }
}

private fun info(args: List<String>) {
    require(args.size == 1) { "uso: info <cartella-grafo>" }
    RoutingGraph.load(File(args[0])).use { rg ->
        val graph = rg.graph
        println("profili: ${rg.profileNames}")
        println("speed_model: ${rg.speedModel}, priority_model: ${rg.encoding.priorityModel.id}, country: ${rg.country ?: "-"}, terrain: ${rg.terrain?.let { "$it (${rg.demSource ?: "-"})" } ?: "-"}")
        println("%,d nodi, %,d archi, %,d voci di costo di svolta, bbox ${graph.bounds}".format(graph.nodeCount, graph.edgeCount, rg.turnCosts.count))
        println("valori codificati (${graph.intsForFlags} int per arco): ${graph.encodedValues.all.joinToString { it.name }}")
        println("indice spaziale: ${rg.index.cells} celle, ${rg.index.entries} voci")
        println("preparazioni: ${rg.chStorages.keys.joinToString()}; core ${if (rg.coreWide) "largo" else "ridotto"} (regola ${rg.coreVersion})")
        for ((key, lm) in rg.landmarks) println("landmark $key: ${lm.landmarkCount} allow_all" + (rg.avoidLandmarks[key]?.joinToString("") { ", ${it.landmarkCount} ${it.setName}" } ?: ""))
    }
}
