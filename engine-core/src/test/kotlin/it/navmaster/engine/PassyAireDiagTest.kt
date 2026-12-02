package it.navmaster.engine

import it.navmaster.engine.api.Json
import it.navmaster.engine.osm.OsmSink
import it.navmaster.engine.osm.OsmSource
import it.navmaster.engine.osm.OsmWay
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.profile.HgvProfile
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.profile.VehicleProfileOptions
import it.navmaster.engine.util.DistanceCalc
import it.navmaster.engine.weighting.VehicleParameters
import java.io.File
import java.nio.file.Files
import kotlin.test.Test

/**
 * Diagnosi (solo con NM_ZONA = estratto Overpass JSON Passy–Chamonix): il camion verso Chamonix lascia
 * la N205 a Passy? Una volta coi dati veri, una con le sbarre (lift_gate) dell'Aire de Régulation di
 * Passy aperte, una col camion che non blocca nessuna sbarra senza accesso (blockBarriers = false).
 */
class PassyAireDiagTest {
    private class Zona(file: File, val openAire: Boolean, val twoWayLanes: Boolean = false) : OsmSource {
        val nodes = ArrayList<Triple<Long, DoubleArray, Map<String, String>?>>()
        val ways = ArrayList<OsmWay>()
        init {
            @Suppress("UNCHECKED_CAST")
            val els = (Json.parse(file.readText()) as Map<String, Any?>)["elements"] as List<Map<String, Any?>>
            for (e in els) {
                @Suppress("UNCHECKED_CAST")
                val tags = (e["tags"] as Map<String, Any?>?)?.mapValues { it.value.toString() }
                val id = (e["id"] as Number).toLong()
                when (e["type"]) {
                    "node" -> nodes += Triple(id, doubleArrayOf((e["lat"] as Number).toDouble(), (e["lon"] as Number).toDouble()), tags)
                    "way" -> ways += OsmWay(id, tags ?: emptyMap(), (e["nodes"] as List<*>).map { (it as Number).toLong() }.toLongArray())
                }
            }
        }
        override val nodeCount get() = nodes.size.toLong()
        override val wayCount get() = ways.size.toLong()
        override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
            if (nodes) for ((id, ll, tags) in this.nodes) {
                val inAire = ll[0] in 45.9125..45.9165 && ll[1] in 6.7170..6.7240
                val t = if (openAire && inAire && tags?.get("barrier") == "lift_gate") tags - "barrier" else tags
                sink.node(id, ll[0], ll[1], t)
            }
            val lanes = setOf(177837583L, 177837590L, 177837595L)
            if (ways) for (w in this.ways) sink.way(if (twoWayLanes && w.id in lanes) OsmWay(w.id, w.tags + ("oneway" to "no"), w.nodeIds) else w)
        }
    }

    @Test
    fun `truck from Passy to Chamonix`() {
        val f = File(System.getenv("NM_ZONA") ?: return)
        val from = 45.9072 to 6.6666   // D1205 a ovest di Passy
        val to = 45.9230 to 6.8690     // Chamonix
        val aire = 45.91445 to 6.71957 // corsie dei camion dell'Aire de Régulation
        val d13 = 45.9325 to 6.7172    // D13, Route de Servoz a Chedde
        for ((label, openAire, block) in listOf(Triple("dati veri", false, true), Triple("sbarre dell'aire aperte", true, true),
                                                 Triple("nessuna sbarra senza accesso blocca il camion", false, false),
                                                 Triple("come sopra, corsie dell'aire a doppio senso", false, false))) {
            val dir = Files.createTempDirectory("nme-passy").toFile().also { it.deleteOnExit() }
            val profiles = listOf(
                CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
                HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR", blockBarriers = block)),
            )
            val (built, stats) = RoutingGraph.build(Zona(f, openAire, twoWayLanes = label.startsWith("come sopra")), dir, profiles)
            if (label == "dati veri") {
                // il rapporto dell'import su Passy–Chamonix: sbarre aperte, punti chiusi al camion, deviazioni
                println("PASSY rapporto: sbarre aperte ${stats.hgvOpenGates}, punti chiusi ${stats.truckBlocks.size}")
                for (r in it.navmaster.engine.routing.DetourScan.run(built, stats.truckBlocks).sortedByDescending { it.extraM }.take(10))
                    println("PASSY rapporto: ${r.block.kind} ${r.block.osmId} ${r.block.road} (${r.block.highway}) [${r.block.cause}] auto %.1f km, camion %.1f km".format(r.carM / 1000, r.detourM / 1000))
            }
            built.close()
            RoutingGraph.load(dir, mmap = false).use { rg ->
                for ((who, opts) in listOf(
                    "camion 40 t" to RouteOptions(profile = "driving-hgv", vehicleParameters = VehicleParameters(weight = 40.0, height = 4.0, width = 2.55, length = 16.5), allowCH = false),
                    "camion senza svolte" to RouteOptions(profile = "driving-hgv", vehicleParameters = VehicleParameters(weight = 40.0, height = 4.0, width = 2.55, length = 16.5), allowCH = false, turnCosts = false),
                    "auto" to RouteOptions(profile = "driving-car", allowCH = false))) {
                    val r = rg.router(opts)
                    val p = r.route(r.snap(from.first, from.second, 300.0, 0), r.snap(to.first, to.second, 300.0, 1))
                    fun near(pt: Pair<Double, Double>) = p.edges.any { e -> (0 until e.geometry.size).any { i -> DistanceCalc.haversine(e.geometry.lat(i), e.geometry.lon(i), pt.first, pt.second) < 60 } }
                    val names = p.edges.map { it.name }.filter { it.isNotBlank() }.fold(ArrayList<String>()) { acc, n -> if (acc.lastOrNull() != n) acc += n; acc }
                    println("PASSY [$label] $who: %.1f km, %.1f min, peso %.0f; aire %s, D13 Chedde %s; strade: %s".format(
                        p.distance / 1000, p.millis / 60000.0, p.weight, if (near(aire)) "SÌ" else "no", if (near(d13)) "SÌ" else "no", names.joinToString(" › ")))
                }
            }
        }
    }
}
