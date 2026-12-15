package it.navmaster.engine.instructions

import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.osm.OsmSink
import it.navmaster.engine.osm.OsmSource
import it.navmaster.engine.osm.OsmWay
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.profile.HgvProfile
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.profile.VehicleProfileOptions
import it.navmaster.engine.routing.PathEdge
import it.navmaster.engine.routing.RoutePath
import it.navmaster.engine.storage.FetchMode
import java.io.File
import java.nio.file.Files
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos
import kotlin.math.sin
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/**
 * A roundabout drawn as a closed one-way way without `junction=roundabout` (Via Dario Campana in
 * Rimini and many more): recognised when the graph is built and announced as a roundabout.
 */
class UntaggedRingTest {
    private val c = 45.0 to 9.0
    private val r = 18.0 // metres
    private fun ringPoint(deg: Double): Pair<Double, Double> {
        val a = deg * PI / 180
        return (c.first + r * sin(a) / 110_540.0) to (c.second + r * cos(a) / (111_320.0 * cos(c.first * PI / 180)))
    }

    /** A ring of 16 points drawn anticlockwise; arms at 180° (W), 270° (S), 0° (E), 90° (N, only in). */
    private fun source(tagged: Boolean, square: Boolean = false): OsmSource {
        val nodes = LinkedHashMap<Long, Pair<Double, Double>>()
        val ring = ArrayList<Long>()
        val steps = if (square) listOf(45.0, 135.0, 225.0, 315.0) else (0 until 16).map { it * 22.5 }
        for ((i, d) in steps.withIndex()) { nodes[100L + i] = ringPoint(d); ring.add(100L + i) }
        ring.add(ring[0])
        fun armEnd(deg: Double) = (c.first + 200 * sin(deg * PI / 180) / 110_540.0) to (c.second + 200 * cos(deg * PI / 180) / (111_320.0 * cos(c.first * PI / 180)))
        nodes[1] = armEnd(180.0); nodes[2] = armEnd(270.0); nodes[3] = armEnd(0.0); nodes[4] = armEnd(90.0)
        val ringTags = HashMap(mapOf("highway" to "residential", "name" to "Piazza Tonda", "oneway" to "yes"))
        if (tagged) ringTags["junction"] = "roundabout"
        val road = { n: String -> mapOf("highway" to "secondary", "name" to n) }
        val ringNodeAt = { deg: Double -> if (square) 100L + steps.indexOfFirst { abs(it - deg) <= 45.0 } else 100L + (deg / 22.5).toInt() }
        val ways = listOf(
            OsmWay(10, ringTags, ring.toLongArray()),
            OsmWay(11, road("Ovest"), longArrayOf(1, ringNodeAt(180.0))),
            OsmWay(12, road("Sud"), longArrayOf(ringNodeAt(270.0), 2)),
            OsmWay(13, road("Est"), longArrayOf(3, ringNodeAt(0.0))),
            OsmWay(14, road("Nord") + ("oneway" to "yes"), longArrayOf(4, ringNodeAt(90.0))),
        )
        val nodeList = nodes.toList(); val wayList = ways
        return object : OsmSource {
            override val nodeCount = nodeList.size.toLong()
            override val wayCount = wayList.size.toLong()
            override fun read(sink: OsmSink, nodes: Boolean, ways: Boolean, relations: Boolean) {
                if (nodes) for ((id, p) in nodeList) sink.node(id, p.first, p.second, null)
                if (ways) for (w in wayList) sink.way(w)
            }
        }
    }

    private val profiles = listOf(
        CarProfile(VehicleProfileOptions(useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "IT")),
        HgvProfile(VehicleProfileOptions(maximumGradeLevel = 1, useAcceleration = false, blockFords = false, speedModel = SpeedModel.NAVMASTER, country = "IT")),
    )

    /** From the western arm into the ring and out by the arm named [out]: the roundabout instructions (exit numbers). */
    private fun drive(rg: RoutingGraph, out: String): List<Int> {
        val g = rg.graph
        val it = g.createEdgeIterator()
        val west = (0 until g.edgeCount).first { g.name(it) == "Ovest" }
        val westFar = if (abs(g.lon(g.nodeA(west)) - c.second) > abs(g.lon(g.nodeB(west)) - c.second)) g.nodeA(west) else g.nodeB(west)
        fun pe(e: Int, from: Int): PathEdge { it.setEdge(e, from); return PathEdge(e, g.nodeA(e) != from, from, it.adjNode, it.fetchWayGeometry(FetchMode.ALL), g.distance(e), 1000, 1.0, g.name(e)) }
        val path = ArrayList<PathEdge>()
        path.add(pe(west, westFar))
        var cur = path.last().adjNode
        val hgv = rg.encoding.profile("heavyvehicle")
        for (step in 0 until 40) {
            // leave by [out] if it is here
            it.setBaseNode(cur)
            var exit = -1; var ring = -1
            while (it.next()) {
                if (g.name(it.edge) == out && it.get(hgv.access)) exit = it.edge
                if (g.name(it.edge) == "Piazza Tonda" && it.get(hgv.access)) ring = it.edge
            }
            if (exit >= 0 && step > 0) { path.add(pe(exit, cur)); break }
            path.add(pe(ring, cur)); cur = path.last().adjNode
        }
        val b = InstructionsBuilder(g, rg.encoding, hgv, true, miniRoundabouts = rg.miniRoundabouts, untaggedRingEdges = rg.untaggedRingEdges)
        return b.build(RoutePath(path, 0.0, 1000, 1.0)).filter { it.sign == Sign.USE_ROUNDABOUT }.map { it.exitNumber }
    }

    private fun build(src: OsmSource): RoutingGraph {
        val dir = Files.createTempDirectory("nme-ring").toFile().also { it.deleteOnExit() }
        RoutingGraph.build(src, dir, profiles).first.close()
        return RoutingGraph.load(dir, mmap = false)
    }

    @Test
    fun `a round one-way loop without the tag is a roundabout, its exits counted as on a tagged one`() {
        build(source(tagged = false)).use { rg ->
            assertTrue(rg.untaggedRingEdges.isNotEmpty(), "the loop is recognised")
            assertEquals(listOf(1), drive(rg, "Sud"), "W → S: first exit")
            assertEquals(listOf(2), drive(rg, "Est"), "W → E: second exit (the northern arm only comes in)")
            val audit = RoundaboutAudit(rg).run()
            println(audit)
            assertEquals(1, audit.untaggedLoops)
            assertEquals(audit.ringPairs, audit.ringPairsOk)
        }
        // the same with the tag: the same exits, nothing recognised in addition
        build(source(tagged = true)).use { rg ->
            assertEquals(0, rg.untaggedRingEdges.size)
            assertEquals(listOf(1), drive(rg, "Sud")); assertEquals(listOf(2), drive(rg, "Est"))
        }
    }

    @Test
    fun `a square block of one-way streets is no roundabout`() {
        build(source(tagged = false, square = true)).use { rg -> assertEquals(0, rg.untaggedRingEdges.size) }
    }
}
