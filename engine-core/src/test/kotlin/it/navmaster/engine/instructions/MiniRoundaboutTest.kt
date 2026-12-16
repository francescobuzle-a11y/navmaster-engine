package it.navmaster.engine.instructions

import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.osm.OsmGraphImporter
import it.navmaster.engine.osm.OsmSink
import it.navmaster.engine.osm.OsmSource
import it.navmaster.engine.osm.OsmWay
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.profile.HgvProfile
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.profile.VehicleProfileOptions
import it.navmaster.engine.routing.PathEdge
import it.navmaster.engine.routing.RoutePath
import it.navmaster.engine.storage.BaseGraph
import it.navmaster.engine.storage.GraphDirectory
import it.navmaster.engine.storage.GraphEncoding
import it.navmaster.engine.storage.MiniRoundabouts
import it.navmaster.engine.storage.PointList
import java.io.File
import java.nio.file.Files
import kotlin.math.abs
import kotlin.test.Test
import kotlin.test.assertContentEquals
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/**
 * Mini-roundabouts (`highway=mini_roundabout`, a roundabout drawn as one point): announced as a
 * roundabout with its exit, never as a turn. The case that showed it: Roverbella (MN), where the SP17
 * from Goito meets the ex SS249 at a mini-roundabout and the voice said "Gira a destra" (December 2026).
 */
class MiniRoundaboutTest {
    /** The arms around the centre C (45.0, 9.0), by OSM node id: W, E, N, S, NE. */
    private val nodes = mapOf(
        1L to (45.0 to 9.0),           // C: the mini-roundabout
        2L to (45.0 to 8.997),         // W
        3L to (45.0 to 9.003),         // E
        4L to (45.002 to 9.0),         // N
        5L to (44.998 to 9.0),         // S
        6L to (45.0015 to 9.002),      // NE
    )

    private class Arm(val to: Long, val oneway: String? = null, val name: String, val highway: String = "secondary")

    private fun source(arms: List<Arm>, mini: Boolean): OsmSource {
        val wayList = arms.mapIndexed { i, a ->
            val tags = HashMap(mapOf("highway" to a.highway, "name" to a.name, "maxspeed" to "50"))
            a.oneway?.let { tags["oneway"] = "yes" }
            // "in": drawn towards the centre, "out": from it
            val ids = if (a.oneway == "in") longArrayOf(a.to, 1) else longArrayOf(1, a.to)
            OsmWay(100L + i, tags, ids)
        }
        val used = setOf(1L) + arms.map { it.to }
        return object : OsmSource {
            override val nodeCount = used.size.toLong()
            override val wayCount = wayList.size.toLong()
            override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
                if (nodes) for ((id, p) in this@MiniRoundaboutTest.nodes) if (id in used)
                    sink.node(id, p.first, p.second, if (id == 1L && mini) mapOf("highway" to "mini_roundabout") else null)
                if (ways) for (w in wayList) sink.way(w)
            }
        }
    }

    private val profiles = listOf(
        CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "IT")),
        HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "IT")),
    )

    /** The instructions from arm [from] through C to arm [to]: (sign, exit) of each, and the step text in Italian. */
    private fun drive(arms: List<Arm>, from: Long, to: Long, mini: Boolean = true, useMini: Boolean = true, leftHand: Boolean = false,
                      fromTwin: Int = 0, toTwin: Int = 0): Pair<List<Pair<Int, Int>>, List<String>> {
        val encoding = GraphEncoding(profiles)
        val dir = Files.createTempDirectory("nme-mini").toFile().also { it.deleteOnExit() }
        return BaseGraph(GraphDirectory(dir), encoding.registry).use { graph ->
            val importer = OsmGraphImporter(graph, encoding)
            importer.import(source(arms, mini))
            fun node(id: Long) = nodes.getValue(id).let { (la, lo) -> (0 until graph.nodeCount).first { abs(graph.lat(it) - la) < 1e-7 && abs(graph.lon(it) - lo) < 1e-7 } }
            val c = node(1); val a = node(from); val b = node(to)
            // the n-th edge between x and y (a way drawn twice gives two)
            fun edge(x: Int, y: Int, n: Int) = (0 until graph.edgeCount).filter { e -> graph.nodeA(e) == x && graph.nodeB(e) == y || graph.nodeA(e) == y && graph.nodeB(e) == x }[n]
            fun pathEdge(x: Int, y: Int, n: Int): PathEdge {
                val e = edge(x, y, n)
                val pl = PointList(); pl.add(graph.lat(x), graph.lon(x)); pl.add(graph.lat(y), graph.lon(y))
                return PathEdge(e, graph.nodeA(e) != x, x, y, pl, graph.distance(e), 1000L, 1.0, graph.name(e))
            }
            val path = RoutePath(listOf(pathEdge(a, c, fromTwin), pathEdge(c, b, toTwin)), 0.0, 2000L, 2.0)
            val builder = InstructionsBuilder(graph, encoding, encoding.profile("heavyvehicle"), true,
                miniRoundabouts = if (useMini) importer.miniRoundabouts else IntArray(0), leftHandTraffic = leftHand)
            val ins = builder.build(path)
            val steps = OrsStepBuilder(StepOptions(language = "it", maneuvers = true)).build(ins, 0, nodes.getValue(to))
            ins.map { it.sign to it.exitNumber } to steps.map { it.instruction }
        }
    }

    /** Roverbella: SP17 from the west, the ex SS249 to the south-east both ways, its northern arm only coming in. */
    private val roverbella = listOf(Arm(2, name = "Via Custoza"), Arm(5, name = "SPexSS249"), Arm(6, "in", "Via M. Custoza"))

    @Test
    fun `Roverbella - from Goito to the ex SS249 south is the first exit of a roundabout, not a right turn`() {
        val (signs, texts) = drive(roverbella, from = 2, to = 5)
        println(texts)
        assertEquals(Sign.USE_ROUNDABOUT, signs[1].first, "a roundabout, not a turn: $signs")
        assertEquals(1, signs[1].second, "the arm that only comes in is no exit: $signs")
        assertEquals("Entra nella rotatoria e prendi la prima uscita su SPexSS249", texts[1])
        // the same graph without the mini-roundabouts (graphs before December 2026): the old right turn
        val (old, _) = drive(roverbella, from = 2, to = 5, useMini = false)
        assertTrue(old[1].first in Sign.TURN_SLIGHT_RIGHT..Sign.TURN_SHARP_RIGHT, "before: a right turn ($old)")
    }

    private val cross = listOf(Arm(2, name = "Ovest"), Arm(3, name = "Est"), Arm(4, name = "Nord"), Arm(5, name = "Sud"))

    @Test
    fun `a crossroads - right is the first exit, straight on the second, left the third, back the fourth`() {
        assertEquals(Sign.USE_ROUNDABOUT to 1, drive(cross, 2, 5).first[1], "W → S (right)")
        assertEquals(Sign.USE_ROUNDABOUT to 2, drive(cross, 2, 3).first[1], "W → E (straight on)")
        assertEquals(Sign.USE_ROUNDABOUT to 3, drive(cross, 2, 4).first[1], "W → N (left)")
        assertEquals(Sign.USE_ROUNDABOUT to 1, drive(cross, 4, 2).first[1], "N → W (right)")
        assertEquals(Sign.USE_ROUNDABOUT to 2, drive(cross, 5, 4).first[1], "S → N (straight on)")
        // going straight through is announced too: the driver sees a roundabout
        assertEquals("Entra nella rotatoria e prendi la seconda uscita su Est", drive(cross, 2, 3).second[1])
    }

    @Test
    fun `a one-way arm out of the roundabout counts, one that only comes in does not`() {
        val arms = listOf(Arm(2, name = "Ovest"), Arm(3, name = "Est"), Arm(5, "in", "Sud"), Arm(4, "out", "Nord"))
        assertEquals(Sign.USE_ROUNDABOUT to 1, drive(arms, 2, 3).first[1], "W → E: the south arm only comes in")
        assertEquals(Sign.USE_ROUNDABOUT to 2, drive(arms, 2, 4).first[1], "W → N: E first, then N")
        assertEquals(Sign.USE_ROUNDABOUT to 1, drive(arms, 5, 3).first[1], "S → E: anticlockwise from S, E comes first")
        assertEquals(Sign.USE_ROUNDABOUT to 3, drive(arms, 5, 2).first[1], "S → W: E, N, then W")
    }

    @Test
    fun `traffic on the left goes round clockwise`() {
        assertEquals(Sign.USE_ROUNDABOUT to 1, drive(cross, 2, 4, leftHand = true).first[1], "W → N (left, the first one there)")
        assertEquals(Sign.USE_ROUNDABOUT to 2, drive(cross, 2, 3, leftHand = true).first[1], "W → E (straight on)")
        assertEquals(Sign.USE_ROUNDABOUT to 3, drive(cross, 2, 5, leftHand = true).first[1], "W → S (right)")
    }

    @Test
    fun `a node tagged mini-roundabout with only two roads is no junction - nothing is said`() {
        val (signs, _) = drive(listOf(Arm(2, name = "Strada"), Arm(3, name = "Strada")), 2, 3)
        assertEquals(listOf(Sign.CONTINUE_ON_STREET, Sign.FINISH), signs.map { it.first })
    }

    @Test
    fun `the graph keeps its mini-roundabouts in their own file and reads them back`() {
        val dir = Files.createTempDirectory("nme-mini-rg").toFile().also { it.deleteOnExit() }
        val (rg, _) = RoutingGraph.build(source(roverbella, true), dir, profiles)
        val c = rg.use { g ->
            assertEquals(1, g.miniRoundabouts.size)
            g.miniRoundabouts[0]
        }
        assertTrue(File(dir, MiniRoundabouts.FILE).exists())
        RoutingGraph.load(dir, mmap = false).use {
            assertContentEquals(intArrayOf(c), it.miniRoundabouts)
            // the check of the roundabouts: W→SE, W→… the northern arm only comes in; SE→W; NE→W, NE→SE
            val r = RoundaboutAudit(it).run()
            println(r)
            assertEquals(1, r.miniJunctions)
            assertEquals(4, r.miniPairs)
            assertEquals(r.miniPairs, r.miniPairsOk)
        }
        // a graph without the file (built before): no mini-roundabouts, nothing else changes
        File(dir, MiniRoundabouts.FILE).delete()
        RoutingGraph.load(dir, mmap = false).use { assertEquals(0, it.miniRoundabouts.size) }
    }

    /** The crossroads with its southern road drawn twice in OSM (a service road laid over it, as in Sidcup and near Metz). */
    private val crossTwin = cross + Arm(5, name = "Doppione", highway = "service")

    @Test
    fun `a road drawn twice is one arm - its twin edge is no extra exit`() {
        for (t in 0..1) assertEquals(Sign.USE_ROUNDABOUT to 1, drive(crossTwin, 2, 5, toTwin = t).first[1], "W → S (right) by edge $t")
        assertEquals(Sign.USE_ROUNDABOUT to 2, drive(crossTwin, 2, 3).first[1], "W → E (straight on): S counted once")
        assertEquals(Sign.USE_ROUNDABOUT to 3, drive(crossTwin, 2, 4).first[1], "W → N (left)")
        for (t in 0..1) assertEquals(Sign.USE_ROUNDABOUT to 1, drive(crossTwin, 5, 3, fromTwin = t).first[1], "S → E (right) from edge $t")
        // back the way one came, onto the twin: the last of the four roads, not the fifth
        assertEquals(Sign.USE_ROUNDABOUT to 4, drive(crossTwin, 5, 5, fromTwin = 0, toTwin = 1).first[1], "S → S by the twin")
        assertEquals(Sign.USE_ROUNDABOUT to 4, drive(crossTwin, 5, 5, fromTwin = 1, toTwin = 0).first[1], "S → S by the twin, the other way")
    }

    @Test
    fun `the check counts a road drawn twice once`() {
        val dir = Files.createTempDirectory("nme-mini-twin").toFile().also { it.deleteOnExit() }
        val (rg, _) = RoutingGraph.build(source(crossTwin, true), dir, profiles)
        rg.use {
            val r = RoundaboutAudit(it).run()
            println(r)
            assertEquals(1, r.miniJunctions)
            assertEquals(20, r.miniPairs) // 5 edges, each to the 4 others
            assertEquals(r.miniPairs, r.miniPairsOk, r.findings.joinToString("\n") { f -> f.tsv() })
        }
    }
}
