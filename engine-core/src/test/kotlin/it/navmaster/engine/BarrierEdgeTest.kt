package it.navmaster.engine

import it.navmaster.engine.osm.OsmSink
import it.navmaster.engine.osm.OsmSource
import it.navmaster.engine.osm.OsmWay
import it.navmaster.engine.osm.TruckBlock
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.profile.HgvProfile
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.profile.VehicleProfileOptions
import it.navmaster.engine.routing.DetourScan
import it.navmaster.engine.routing.RouteNotFoundException
import it.navmaster.engine.weighting.VehicleParameters
import java.nio.file.Files
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/**
 * Le barriere sui nodi: l'arco di lunghezza zero va nel senso della way (anche a senso unico), e col
 * modello NAVMASTER le sbarre e i cancelli senza accesso si aprono al camion sulle strade principali e
 * sulle corsie dei camion (Aire de Régulation di Passy), con 30 s di attesa.
 *
 * Grafo: la strada diretta 1–2–3 (2 è la barriera, ~1,5 km) e la deviazione 1–4–5–3 (~5,7 km, secondaria
 * a doppio senso).
 */
class BarrierEdgeTest {
    private class Area(val direct: List<OsmWay>, val gate: Map<String, String>) : OsmSource {
        val nodes = listOf(
            Triple(1L, 47.0, 10.0), Triple(2L, 47.0, 10.01), Triple(3L, 47.0, 10.02),
            Triple(4L, 47.02, 10.0), Triple(5L, 47.02, 10.02),
        )
        val ways = direct + OsmWay(20, mapOf("highway" to "secondary"), longArrayOf(1, 4, 5, 3))
        override val nodeCount get() = nodes.size.toLong()
        override val wayCount get() = ways.size.toLong()
        override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
            if (nodes) for ((id, lat, lon) in this.nodes) sink.node(id, lat, lon, if (id == 2L) gate else null)
            if (ways) for (w in this.ways) sink.way(w)
        }
    }

    private val truck = VehicleParameters(weight = 40.0, height = 4.0)

    /** Metri del camion (e dell'auto) da [a] a [b], con e senza costi di svolta; +∞ senza strada. */
    private fun distances(area: Area, model: SpeedModel, a: Pair<Double, Double>, b: Pair<Double, Double>): Map<String, Double> {
        val dir = Files.createTempDirectory("nme-barrier").toFile().also { it.deleteOnExit() }
        val profiles = listOf(
            CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = model, country = "FR")),
            HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = model, country = "FR")),
        )
        val (built, _) = RoutingGraph.build(area, dir, profiles)
        built.close()
        return RoutingGraph.load(dir, mmap = false).use { rg ->
            listOf(
                "camion" to RouteOptions(profile = "driving-hgv", vehicleParameters = truck, allowCH = false),
                "camion senza svolte" to RouteOptions(profile = "driving-hgv", vehicleParameters = truck, allowCH = false, turnCosts = false),
                "auto" to RouteOptions(profile = "driving-car", allowCH = false),
            ).associate { (name, o) ->
                val r = rg.router(o)
                name to try { r.route(r.snap(a.first, a.second, 50.0, 0), r.snap(b.first, b.second, 50.0, 1)).distance } catch (e: RouteNotFoundException) { Double.POSITIVE_INFINITY }
            }
        }
    }

    private val west = 47.0 to 10.0005
    private val east = 47.0 to 10.0195
    private fun oneway(vararg ids: Long, tags: Map<String, String> = mapOf("highway" to "primary")) = tags + ("oneway" to "yes") to ids

    @Test
    fun `a barrier open for the truck stays open on a one-way road, whatever the order of the ways`() {
        val gate = mapOf("barrier" to "gate", "hgv" to "yes") // chiuso all'auto, aperto al camion (anche con ORS)
        val layouts = mapOf(
            "barriera a metà della way" to listOf(OsmWay(10, mapOf("highway" to "primary", "oneway" to "yes"), longArrayOf(1, 2, 3))),
            "barriera alla fine della prima way" to listOf(OsmWay(10, mapOf("highway" to "primary", "oneway" to "yes"), longArrayOf(1, 2)),
                OsmWay(11, mapOf("highway" to "primary", "oneway" to "yes"), longArrayOf(2, 3))),
            "barriera all'inizio della prima way letta" to listOf(OsmWay(11, mapOf("highway" to "primary", "oneway" to "yes"), longArrayOf(2, 3)),
                OsmWay(10, mapOf("highway" to "primary", "oneway" to "yes"), longArrayOf(1, 2))),
        )
        for (model in listOf(SpeedModel.ORS, SpeedModel.NAVMASTER)) for ((name, ways) in layouts) {
            val d = distances(Area(ways, gate), model, west, east)
            println("barriera aperta al camion, $model, $name: $d")
            assertTrue(d.getValue("camion") < 2000, "$model, $name: il camion passa dalla barriera (${d["camion"]})")
            assertTrue(d.getValue("camion senza svolte") < 2000, "$model, $name: anche senza costi di svolta")
            assertTrue(d.getValue("auto") > 4000, "$model, $name: l'auto no (${d["auto"]})")
            // contromano no: il senso unico vale anche per l'arco della barriera
            val back = distances(Area(ways, gate), model, east, west)
            assertTrue(back.getValue("camion") > 4000, "$model, $name: contromano il camion gira dalla deviazione (${back["camion"]})")
        }
    }

    @Test
    fun `NAVMASTER lifts gates without access for the truck only on main roads and truck lanes`() {
        fun truckM(wayTags: Map<String, String>, gate: Map<String, String>, model: SpeedModel = SpeedModel.NAVMASTER) =
            distances(Area(listOf(OsmWay(10, wayTags + ("oneway" to "yes"), longArrayOf(1, 2, 3))), gate), model, west, east)
        val lift = mapOf("barrier" to "lift_gate")
        val cases = listOf(
            Triple("primaria, sbarra senza accesso", truckM(mapOf("highway" to "primary"), lift), true),
            Triple("superstrada, cancello", truckM(mapOf("highway" to "trunk"), mapOf("barrier" to "gate")), true),
            Triple("corsia dei camion (service, hgv=designated)", truckM(mapOf("highway" to "service", "hgv" to "designated"), lift), true),
            Triple("strada di servizio", truckM(mapOf("highway" to "service"), lift), false),
            Triple("residenziale", truckM(mapOf("highway" to "residential"), mapOf("barrier" to "gate")), false),
            Triple("primaria, sbarra con access=no", truckM(mapOf("highway" to "primary"), lift + ("access" to "no")), false),
            Triple("primaria, cancello chiuso a chiave", truckM(mapOf("highway" to "primary"), mapOf("barrier" to "gate", "locked" to "yes")), false),
            Triple("primaria, paletti (bollard)", truckM(mapOf("highway" to "primary"), mapOf("barrier" to "bollard")), false),
            Triple("primaria, sbarra, modello ORS", truckM(mapOf("highway" to "primary"), lift, SpeedModel.ORS), false),
        )
        for ((name, d, open) in cases) {
            println("sbarra, $name: $d")
            if (open) assertTrue(d.getValue("camion") < 2000, "$name: il camion passa (${d["camion"]})")
            else assertTrue(d.getValue("camion") > 4000, "$name: il camion gira (${d["camion"]})")
            assertTrue(d.getValue("auto") > 4000, "$name: l'auto resta fuori (${d["auto"]})")
        }
    }

    @Test
    fun `an open gate costs the truck 30 seconds`() {
        fun seconds(gate: Map<String, String>?): Double {
            val dir = Files.createTempDirectory("nme-barrier-s").toFile().also { it.deleteOnExit() }
            val area = Area(listOf(OsmWay(10, mapOf("highway" to "primary", "oneway" to "yes"), longArrayOf(1, 2, 3))), gate ?: emptyMap())
            val (built, _) = RoutingGraph.build(area, dir, listOf(HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR"))))
            built.close()
            return RoutingGraph.load(dir, mmap = false).use { rg ->
                val r = rg.router(RouteOptions(profile = "driving-hgv", vehicleParameters = truck, allowCH = false))
                r.route(r.snap(west.first, west.second, 50.0, 0), r.snap(east.first, east.second, 50.0, 1)).millis / 1000.0
            }
        }
        val plain = seconds(null)
        val gated = seconds(mapOf("barrier" to "lift_gate"))
        println("sbarra aperta: %.1f s senza, %.1f s con".format(plain, gated))
        assertEquals(HgvProfile.GATE_SECONDS, gated - plain, 1.0)
    }

    @Test
    fun `the import reports what closes the truck on main roads, with its detour`() {
        val dir = Files.createTempDirectory("nme-barrier-r").toFile().also { it.deleteOnExit() }
        // 1–2–3 primaria vietata ai camion (hgv=no) a doppio senso; la barriera chiusa (access=no) sulla 6–7 primaria
        val area = object : OsmSource {
            val nodes = listOf(Triple(1L, 47.0, 10.0), Triple(2L, 47.0, 10.01), Triple(3L, 47.0, 10.02), Triple(4L, 47.02, 10.0), Triple(5L, 47.02, 10.02),
                Triple(6L, 46.99, 10.0), Triple(7L, 46.99, 10.02), Triple(8L, 46.99, 10.01))
            val ways = listOf(
                OsmWay(10, mapOf("highway" to "primary", "hgv" to "no", "ref" to "N 1"), longArrayOf(1, 2, 3)),
                OsmWay(20, mapOf("highway" to "secondary"), longArrayOf(1, 4, 5, 3)),
                OsmWay(30, mapOf("highway" to "primary", "ref" to "N 2"), longArrayOf(6, 8, 7)),
                OsmWay(31, mapOf("highway" to "secondary"), longArrayOf(6, 1)),
                OsmWay(32, mapOf("highway" to "secondary"), longArrayOf(7, 3)),
            )
            override val nodeCount get() = nodes.size.toLong()
            override val wayCount get() = ways.size.toLong()
            override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
                if (nodes) for ((id, lat, lon) in this.nodes) sink.node(id, lat, lon, if (id == 8L) mapOf("barrier" to "lift_gate", "access" to "no") else null)
                if (ways) for (w in this.ways) sink.way(w)
            }
        }
        val profiles = listOf(
            CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
            HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
        )
        val (built, stats) = RoutingGraph.build(area, dir, profiles)
        built.use { rg ->
            val kinds = stats.truckBlocks.map { "${it.kind} ${it.osmId}" }.sorted()
            assertEquals(listOf("ACCESS 10", "BARRIER 8"), kinds)
            val results = DetourScan.run(rg, stats.truckBlocks)
            for (r in results) println("rapporto: ${r.block.kind} ${r.block.osmId} ${r.block.road} [${r.block.cause}] auto %.0f m, camion %.0f m".format(r.carM, r.detourM))
            val ban = results.single { it.block.kind == TruckBlock.Kind.ACCESS }
            assertEquals(1520.0, ban.carM, 60.0)
            assertTrue(ban.detourM > 5000 && ban.detourM < 6500, "la deviazione del camion per la N 1: ${ban.detourM}")
            assertTrue(ban.block.cause.contains("hgv=no"))
            val gate = results.single { it.block.kind == TruckBlock.Kind.BARRIER }
            assertTrue(gate.block.cause.contains("access=no"))
            assertTrue(gate.detourM > 2000, "la deviazione del camion per la sbarra chiusa: ${gate.detourM}")
            val file = java.io.File(dir, "rapporto.tsv")
            DetourScan.write(file, results)
            val lines = file.readLines()
            assertEquals(3, lines.size, lines.joinToString("\n"))
            assertTrue(lines[1].contains("openstreetmap.org/"))
        }
    }

    /**
     * La N 9 da z a g, vietata ai camion fra b e d in due way di fila (catena); una stradina senza uscita in b,
     * una deviazione secondaria a–f–e, e una sbarra chiusa in fondo a una primaria senza uscita (e–h).
     * Coi dati veri del Lussemburgo, prima, il controllo partiva e arrivava dentro la catena (o all'imbocco
     * di una via senza uscita) e non trovava mai la strada del camion.
     */
    @Test
    fun `the detour check crosses chains of banned ways and skips dead ends`() {
        val dir = Files.createTempDirectory("nme-barrier-c").toFile().also { it.deleteOnExit() }
        val n9 = mapOf("highway" to "primary", "ref" to "N 9")
        val area = object : OsmSource {
            val nodes = listOf(Triple(100L, 47.0, 9.99), Triple(1L, 47.0, 10.0), Triple(2L, 47.0, 10.01), Triple(3L, 47.0, 10.02),
                Triple(4L, 47.0, 10.03), Triple(5L, 47.0, 10.04), Triple(6L, 47.0, 10.05), Triple(7L, 47.01, 10.02),
                Triple(8L, 46.995, 10.01), Triple(9L, 46.99, 10.04))
            val ways = listOf(
                OsmWay(10, n9, longArrayOf(100, 1)),                         // z–a
                OsmWay(11, n9, longArrayOf(1, 2)),                           // a–b
                OsmWay(12, n9 + ("hgv" to "no"), longArrayOf(2, 3)),         // b–c vietata
                OsmWay(13, n9 + ("hgv" to "no"), longArrayOf(3, 4)),         // c–d vietata
                OsmWay(14, n9, longArrayOf(4, 5)),                           // d–e
                OsmWay(15, n9, longArrayOf(5, 6)),                           // e–g
                OsmWay(20, mapOf("highway" to "secondary"), longArrayOf(1, 7, 5)),            // a–f–e
                OsmWay(21, mapOf("highway" to "residential", "name" to "Rue X"), longArrayOf(2, 8)), // stradina in b
                OsmWay(30, mapOf("highway" to "primary", "ref" to "N 99"), longArrayOf(5, 9)),     // e–h, sbarra in h
            )
            override val nodeCount get() = nodes.size.toLong()
            override val wayCount get() = ways.size.toLong()
            override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
                if (nodes) for ((id, lat, lon) in this.nodes) sink.node(id, lat, lon, if (id == 9L) mapOf("barrier" to "lift_gate", "access" to "no") else null)
                if (ways) for (w in this.ways) sink.way(w)
            }
        }
        val profiles = listOf(
            CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
            HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
        )
        val (built, stats) = RoutingGraph.build(area, dir, profiles)
        built.use { rg ->
            val results = DetourScan.run(rg, stats.truckBlocks)
            for (r in results) println("catena: ${r.block.kind} ${r.block.osmId} auto %.0f m, camion %.0f m, passaggio ${r.through}".format(r.carM, r.detourM))
            for (id in listOf(12L, 13L)) {
                val r = results.single { it.block.kind == TruckBlock.Kind.ACCESS && it.block.osmId == id }
                // da b (dove il camion può ancora girare) a e (dove rientra sulla N 9): ~2,3 km per l'auto
                assertEquals(2280.0, r.carM, 150.0, "la strada dell'auto per la way $id")
                assertTrue(r.detourM > r.carM && r.detourM < 6000, "la deviazione del camion per la way $id: ${r.detourM}")
            }
            val gate = results.single { it.block.kind == TruckBlock.Kind.BARRIER }
            assertTrue(!gate.through, "la sbarra in fondo alla strada senza uscita non è un passaggio")
            assertTrue(DetourScan.reported(results).none { it.block.kind == TruckBlock.Kind.BARRIER })
            // le due way vietate di fila sono un tratto solo nel rapporto
            val file = java.io.File(dir, "catena.tsv")
            DetourScan.write(file, results)
            val lines = file.readLines()
            assertEquals(2, lines.size, lines.joinToString("\n"))
            assertTrue(lines[1].endsWith("\t12") || lines[1].endsWith("\t13"), lines[1])
        }
    }

    /** Un grafo di prova coi nodi [nodes] (id, lat, lon) e le way [ways], auto e camion col modello NAVMASTER. */
    private fun build(dir: java.io.File, nodeList: List<Triple<Long, Double, Double>>, wayList: List<OsmWay>) =
        RoutingGraph.build(object : OsmSource {
            override val nodeCount get() = nodeList.size.toLong()
            override val wayCount get() = wayList.size.toLong()
            override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
                if (nodes) for ((id, lat, lon) in nodeList) sink.node(id, lat, lon, null)
                if (ways) for (w in wayList) sink.way(w)
            }
        }, dir, listOf(
            CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
            HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "FR")),
        ))

    /**
     * La N 9 vietata ai camion per ~15 km (20 way di fila, con due stradine laterali in mezzo), più dei
     * 10 km della camminata: la vecchia A1 Panoramica (26 km vietati) finiva tutta in «nessuna entro 60 min»
     * perché da un capo non si arrivava all'altro. La deviazione b–p–q–v si trova, ed è un tratto solo.
     */
    @Test
    fun `the detour check follows banned stretches longer than its walk`() {
        val dir = Files.createTempDirectory("nme-barrier-l").toFile().also { it.deleteOnExit() }
        val n9 = mapOf("highway" to "primary", "ref" to "N 9")
        // 0..24 sulla N 9 ogni 0,01° (~760 m); vietata da 2 a 22
        val nodes = (0..24).map { i -> Triple(i.toLong(), 47.0, 10.0 + 0.01 * i) } + listOf(
            Triple(100L, 47.02, 10.02), Triple(101L, 47.02, 10.22),   // la deviazione a nord, da 2 a 22
            Triple(102L, 46.99, 10.08), Triple(103L, 46.99, 10.15),   // stradine senza uscita in 8 e 15
        )
        val ways = (0 until 24).map { i -> OsmWay(1000L + i, if (i in 2 until 22) n9 + ("hgv" to "no") else n9, longArrayOf(i.toLong(), i + 1L)) } + listOf(
            OsmWay(20, mapOf("highway" to "secondary"), longArrayOf(2, 100, 101, 22)),
            OsmWay(21, mapOf("highway" to "residential"), longArrayOf(8, 102)),
            OsmWay(22, mapOf("highway" to "residential"), longArrayOf(15, 103)),
        )
        val (built, stats) = build(dir, nodes, ways)
        built.use { rg ->
            val results = DetourScan.run(rg, stats.truckBlocks)
            val banned = results.filter { it.block.kind == TruckBlock.Kind.ACCESS }
            assertEquals(20, banned.size)
            for (r in banned) {
                // da 2 a 22 per l'auto ~15,2 km; il camion per la secondaria ~19,6 km
                assertEquals(15200.0, r.carM, 300.0, "la strada dell'auto per la way ${r.block.osmId}")
                assertEquals(19600.0, r.detourM, 600.0, "la deviazione del camion per la way ${r.block.osmId}")
            }
            val file = java.io.File(dir, "lunga.tsv")
            DetourScan.write(file, results)
            val lines = file.readLines()
            assertEquals(2, lines.size, lines.joinToString("\n"))
            assertEquals(19, lines[1].substringAfterLast('\t').split(',').size, lines[1])
        }
    }

    /**
     * La N 9 vietata ai camion fra a e c senza un'altra strada nel grafo (come al confine, dove la
     * deviazione passa dal Paese vicino): il rapporto dice «nessuna nel Paese», non «entro 60 min».
     */
    @Test
    fun `the report tells a stretch with no truck road in the country`() {
        val dir = Files.createTempDirectory("nme-barrier-u").toFile().also { it.deleteOnExit() }
        val n9 = mapOf("highway" to "primary", "ref" to "N 9")
        val nodes = listOf(Triple(0L, 47.0, 10.0), Triple(1L, 47.0, 10.01), Triple(2L, 47.0, 10.02), Triple(3L, 47.0, 10.03),
            Triple(4L, 47.0, 10.04), Triple(10L, 47.01, 10.01), Triple(11L, 47.01, 10.03))
        val ways = listOf(
            OsmWay(1, n9, longArrayOf(0, 1)), OsmWay(2, n9 + ("hgv" to "no"), longArrayOf(1, 2, 3)), OsmWay(3, n9, longArrayOf(3, 4)),
            OsmWay(4, mapOf("highway" to "residential"), longArrayOf(1, 10)), OsmWay(5, mapOf("highway" to "residential"), longArrayOf(3, 11)),
        )
        val (built, stats) = build(dir, nodes, ways)
        built.use { rg ->
            val r = DetourScan.run(rg, stats.truckBlocks).single()
            assertTrue(r.detourM.isNaN() && r.through, "nessuna strada del camion: ${r.detourM}")
            assertEquals(DetourScan.Miss.UNREACHABLE, r.miss)
            val file = java.io.File(dir, "confine.tsv")
            DetourScan.write(file, listOf(r))
            assertTrue(file.readLines()[1].contains("\tnessuna nel Paese\t"), file.readLines()[1])
        }
    }

    /**
     * La N 9 vietata ai camion fra a e b e poi interrotta in c (come una corsia delle auto che finisce al
     * confine, dove il grafo del Paese è tagliato): «strada interrotta», e nel rapporto viene dopo le
     * deviazioni trovate e dopo quelle senza strada entro l'ora.
     */
    @Test
    fun `a banned road cut at the edge of the graph is told apart and listed last`() {
        val dir = Files.createTempDirectory("nme-barrier-k").toFile().also { it.deleteOnExit() }
        val n9 = mapOf("highway" to "trunk", "ref" to "N 9")
        val nodes = listOf(Triple(0L, 47.0, 10.0), Triple(1L, 47.0, 10.01), Triple(2L, 47.0, 10.02), Triple(3L, 47.0, 10.03), Triple(10L, 47.01, 10.01))
        val ways = listOf(
            OsmWay(1, n9, longArrayOf(0, 1)), OsmWay(2, n9 + ("hgv" to "no"), longArrayOf(1, 2)), OsmWay(3, n9, longArrayOf(2, 3)),
            OsmWay(4, mapOf("highway" to "residential"), longArrayOf(1, 10)),
        )
        val (built, stats) = build(dir, nodes, ways)
        val cut = built.use { rg -> DetourScan.run(rg, stats.truckBlocks).single() }
        assertTrue(cut.through && cut.detourM.isNaN(), "nessuna strada del camion: ${cut.detourM}")
        assertEquals(DetourScan.Miss.CUT, cut.miss)
        // l'ordine del rapporto: le deviazioni trovate (dalla più lunga), poi per motivo, i confini in fondo
        fun block(id: Long) = TruckBlock(TruckBlock.Kind.ACCESS, id, 47.0, 10.0, "primary", "N 1", "hgv=no", 0, 1, 100.0)
        val rows = listOf(
            cut,
            DetourScan.Result(block(11), Double.NaN, Double.NaN, 100.0, miss = DetourScan.Miss.LIMIT),
            DetourScan.Result(block(12), 3000.0, 200.0, 100.0),
            DetourScan.Result(block(13), 9000.0, 600.0, 100.0),
        )
        assertEquals(listOf(13L, 12L, 11L, 2L), DetourScan.reported(rows).map { it.block.osmId })
    }
}
