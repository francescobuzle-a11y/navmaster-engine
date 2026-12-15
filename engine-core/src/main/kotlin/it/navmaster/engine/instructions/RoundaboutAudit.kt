package it.navmaster.engine.instructions

import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.profile.RoadClass
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.routing.PathEdge
import it.navmaster.engine.routing.RoutePath
import it.navmaster.engine.storage.FetchMode
import java.util.BitSet
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos

/**
 * The check of every roundabout of a graph (command `rotonde` of the engine's CLI, run after each
 * graph is built): that the guidance announces it as a roundabout with its exit, never as a turn.
 *
 * - rings of ways (`junction=roundabout|circular`): from every entry to every exit, the instructions
 *   of the short path through it must hold one roundabout with the exit counted as the engine counts
 *   it (each node of the ring with a road one can leave by); a ring that stops (a piece of it not
 *   tagged) or goes both ways is listed;
 * - mini-roundabouts (`highway=mini_roundabout`, one point): from every arm in to every arm out, a
 *   roundabout with its exit (the case of Roverbella, where the voice said "Gira a destra");
 * - roundabouts drawn without a tag: small round loops of one-way roads with three roads or more on
 *   them; the guidance cannot know them, they are listed to be tagged in OpenStreetMap.
 *
 * The findings go to a TSV (kind, lat, lon, detail), the counts to [Result].
 */
class RoundaboutAudit(private val rg: RoutingGraph, profileName: String = "heavyvehicle") {
    private val graph = rg.graph
    private val pe = rg.encoding.profile(profileName)
    private val sh = rg.encoding.shared
    private val it1 = graph.createEdgeIterator()
    private val it2 = graph.createEdgeIterator()
    private val leftHand = rg.country?.uppercase() in InstructionsBuilder.LEFT_HAND_TRAFFIC
    private val builder = InstructionsBuilder(graph, rg.encoding, pe,
        navmasterSpeeds = rg.speedModel == SpeedModel.NAVMASTER.id, miniRoundabouts = rg.miniRoundabouts, leftHandTraffic = leftHand)

    class Finding(val kind: String, val lat: Double, val lon: Double, val detail: String) {
        fun tsv() = "$kind\t${"%.6f".format(java.util.Locale.ROOT, lat)}\t${"%.6f".format(java.util.Locale.ROOT, lon)}\t$detail"
    }

    class Result {
        var ringNodes = 0; var ringEntries = 0
        var ringPairs = 0; var ringPairsOk = 0
        /** Pairs whose count holds an exit that is only a service road or a track (the driver may not count it). */
        var ringPairsWithMinorExit = 0
        var miniNodes = 0; var miniJunctions = 0
        var miniPairs = 0; var miniPairsOk = 0
        var untaggedLoops = 0
        val findings = ArrayList<Finding>()
        val counts = LinkedHashMap<String, Int>()

        fun add(f: Finding, keep: Int = 5000) { counts.merge(f.kind, 1, Int::plus); if (findings.size < keep) findings.add(f) }

        override fun toString() = buildString {
            appendLine("rotonde ad anello: $ringNodes nodi, $ringEntries entrate, $ringPairs passaggi entrata→uscita, $ringPairsOk annunciati come rotonda con l'uscita giusta")
            appendLine("  passaggi con un'uscita contata che è solo una strada di servizio o una carrareccia: $ringPairsWithMinorExit")
            appendLine("mini-rotatorie: $miniNodes nodi, $miniJunctions incroci, $miniPairs passaggi, $miniPairsOk annunciati come rotonda")
            appendLine("anelli senza etichetta (rotonde da segnare in OSM): $untaggedLoops")
            for ((k, v) in counts) appendLine("  $k: $v")
        }
    }

    private fun isRing(edge: Int): Boolean { it2.setEdge(edge, graph.nodeA(edge)); return it2.get(sh.roundabout) }
    private fun roadClass(edge: Int): RoadClass { it2.setEdge(edge, graph.nodeA(edge)); return it2.get(sh.roadClass) }

    /** The edge [edge] driven from [from]. */
    private fun pathEdge(edge: Int, from: Int): PathEdge {
        it2.setEdge(edge, from)
        val geo = it2.fetchWayGeometry(FetchMode.ALL)
        return PathEdge(edge, graph.nodeA(edge) != from, from, it2.adjNode, geo, graph.distance(edge), 1000L, 1.0, graph.name(edge))
    }

    private fun roundabouts(path: List<PathEdge>): List<Instruction> =
        builder.build(RoutePath(path, path.sumOf { it.distance }, 1000L * path.size, path.size.toDouble())).filter { it.sign == Sign.USE_ROUNDABOUT }

    fun run(): Result {
        val r = Result()
        rings(r)
        minis(r)
        untagged(r)
        return r
    }

    // --- rings of ways ---------------------------------------------------------------------------

    private fun rings(r: Result) {
        val ringNode = BitSet(graph.nodeCount)
        for (e in 0 until graph.edgeCount) if (isRing(e)) { ringNode.set(graph.nodeA(e)); ringNode.set(graph.nodeB(e)) }
        r.ringNodes = ringNode.cardinality()
        val ringOut = IntArray(2)
        fun ringOuts(n: Int): Int {
            var k = 0
            it1.setBaseNode(n)
            while (it1.next()) if (it1.get(sh.roundabout) && it1.get(pe.access)) { if (k < 2) ringOut[k] = it1.edge; k++ }
            return k
        }
        /** The node has a road out of the ring one can take (its arms only coming in do not count). */
        fun exitsAt(n: Int, except: Int = -1): List<Int> {
            val out = ArrayList<Int>(2)
            it1.setBaseNode(n)
            while (it1.next()) if (!it1.get(sh.roundabout) && it1.get(pe.access) && it1.adjNode != except && it1.adjNode != n) out.add(it1.edge)
            return out
        }
        var n = ringNode.nextSetBit(0)
        while (n >= 0) {
            val k = ringOuts(n)
            if (k == 0) {
                // a ring that stops here: a piece of it is not tagged as a roundabout (or the driving is forbidden)
                var hasRingIn = false
                it1.setBaseNode(n)
                while (it1.next()) if (it1.get(sh.roundabout) && it1.getReverse(pe.access)) hasRingIn = true
                if (hasRingIn) r.add(Finding("anello-interrotto", graph.lat(n), graph.lon(n), "l'anello della rotonda finisce qui: un pezzo non è segnato junction=roundabout?"))
            } else if (k > 1) {
                r.add(Finding("anello-a-due-sensi", graph.lat(n), graph.lon(n), "dal nodo si va sull'anello in due direzioni (anello a doppio senso o due rotonde che si toccano)"))
            }
            if (k == 1) {
                val firstRing = ringOut[0]
                // the entries: roads from which one comes into the ring at n
                val entries = ArrayList<Int>(2)
                it1.setBaseNode(n)
                while (it1.next()) if (!it1.get(sh.roundabout) && it1.getReverse(pe.access) && it1.adjNode != n) entries.add(it1.edge)
                for (entry in entries) {
                    r.ringEntries++
                    val from = graph.nodeA(entry).let { if (it == n) graph.nodeB(entry) else it }
                    val path = ArrayList<PathEdge>()
                    path.add(pathEdge(entry, from))
                    // the engine also counts a road out at the entry node itself
                    var expected = if (exitsAt(n, except = from).isNotEmpty()) 1 else 0
                    var minor = false
                    var cur = n; var ring = firstRing
                    for (step in 0 until 60) {
                        val pe1 = pathEdge(ring, cur)
                        path.add(pe1)
                        cur = pe1.adjNode
                        if (cur == n) break
                        val exits = exitsAt(cur)
                        if (exits.isNotEmpty()) {
                            expected++
                            if (exits.all { roadClass(it) in MINOR }) minor = true
                        }
                        for (ex in exits) {
                            r.ringPairs++
                            if (minor) r.ringPairsWithMinorExit++
                            path.add(pathEdge(ex, cur))
                            val ra = roundabouts(path)
                            path.removeAt(path.size - 1)
                            if (ra.size == 1 && ra[0].exitNumber == expected) r.ringPairsOk++
                            else r.add(Finding("anello-istruzione", graph.lat(cur), graph.lon(cur),
                                "entrata da ${graph.name(entry).ifEmpty { "?" }}, uscita su ${graph.name(ex).ifEmpty { "?" }}: " +
                                    (if (ra.isEmpty()) "nessuna rotonda annunciata" else "rotonde ${ra.size}, uscita ${ra.map { it.exitNumber }} invece di $expected")))
                        }
                        if (ringOuts(cur) != 1) break // the ring stops or splits: listed above
                        ring = ringOut[0]
                    }
                }
            }
            n = ringNode.nextSetBit(n + 1)
        }
    }

    // --- mini-roundabouts ------------------------------------------------------------------------

    private fun minis(r: Result) {
        r.miniNodes = rg.miniRoundabouts.size
        for (m in rg.miniRoundabouts) {
            val arms = ArrayList<Int>(5)
            var onRing = false
            it1.setBaseNode(m)
            while (it1.next()) {
                if (it1.adjNode == m) continue
                if (!it1.get(pe.access) && !it1.getReverse(pe.access)) continue
                if (it1.get(sh.roundabout)) onRing = true
                arms.add(it1.edge)
            }
            if (onRing) { r.add(Finding("mini-su-anello", graph.lat(m), graph.lon(m), "highway=mini_roundabout su un nodo di un anello junction=roundabout")); continue }
            if (arms.size < 3) continue // a point on a road: no junction, nothing to say
            r.miniJunctions++
            for (a in arms) {
                val from = graph.nodeA(a).let { if (it == m) graph.nodeB(a) else it }
                it1.setEdge(a, from); if (!it1.get(pe.access)) continue // no way in by this arm
                for (b in arms) {
                    if (b == a) continue
                    it1.setEdge(b, m); if (!it1.get(pe.access)) continue // no way out by this arm
                    r.miniPairs++
                    val ra = roundabouts(listOf(pathEdge(a, from), pathEdge(b, m)))
                    if (ra.size == 1 && ra[0].exitNumber in 1 until arms.size) r.miniPairsOk++
                    else r.add(Finding("mini-istruzione", graph.lat(m), graph.lon(m),
                        "da ${graph.name(a).ifEmpty { "?" }} a ${graph.name(b).ifEmpty { "?" }}: " +
                            (if (ra.isEmpty()) "nessuna rotonda annunciata" else "uscita ${ra.map { it.exitNumber }}")))
                }
            }
        }
    }

    // --- roundabouts drawn without a tag ---------------------------------------------------------

    private fun untagged(r: Result) {
        val seen = HashSet<List<Int>>()
        val stackNodes = IntArray(MAX_LOOP_EDGES + 1); val stackEdges = IntArray(MAX_LOOP_EDGES)
        val its = Array(MAX_LOOP_EDGES + 1) { graph.createEdgeIterator() }
        val dists = DoubleArray(MAX_LOOP_EDGES + 1)
        fun oneway(edgeIt: it.navmaster.engine.storage.BaseGraph.EdgeIterator) =
            edgeIt.get(pe.access) && !edgeIt.getReverse(pe.access) && !edgeIt.get(sh.roundabout) && edgeIt.get(sh.roadClass) in LOOP_CLASSES

        for (s in 0 until graph.nodeCount) {
            // depth-first search of the one-way roads out of s, back to s within MAX_LOOP_M
            var depth = 0
            stackNodes[0] = s; its[0].setBaseNode(s)
            while (depth >= 0) {
                val itd = its[depth]
                if (!itd.next()) { depth--; continue }
                if (!oneway(itd)) continue
                val adj = itd.adjNode
                val d = dists[depth] + itd.distance
                if (d > MAX_LOOP_M) continue
                if (adj < s) continue // each loop is found once, from its smallest node
                if (adj == s) {
                    if (depth + 1 >= 3) {
                        stackEdges[depth] = itd.edge
                        val edges = stackEdges.copyOf(depth + 1).sorted()
                        if (seen.add(edges)) loopFound(r, stackNodes.copyOf(depth + 1), stackEdges.copyOf(depth + 1), d)
                    }
                    continue
                }
                var onStack = false
                for (i in 0..depth) if (stackNodes[i] == adj) { onStack = true; break }
                if (onStack || depth + 1 >= MAX_LOOP_EDGES) continue
                stackEdges[depth] = itd.edge
                depth++
                stackNodes[depth] = adj; dists[depth] = d; its[depth].setBaseNode(adj)
            }
        }
        r.untaggedLoops = r.counts["anello-senza-etichetta"] ?: 0
    }

    private fun loopFound(r: Result, nodes: IntArray, edges: IntArray, perimeter: Double) {
        if (perimeter < MIN_LOOP_M) return
        // roundness: 4πA/P² (1 a circle, 0.785 a square, a thin block much less)
        val lat0 = graph.lat(nodes[0]); val kx = 111_320.0 * cos(lat0 * PI / 180); val ky = 110_540.0
        var area = 0.0
        val pts = ArrayList<Pair<Double, Double>>()
        for (i in nodes.indices) {
            it1.setEdge(edges[i], nodes[i])
            val g = it1.fetchWayGeometry(FetchMode.BASE_AND_PILLAR)
            for (j in 0 until g.size) pts.add((g.lon(j) - graph.lon(nodes[0])) * kx to (g.lat(j) - lat0) * ky)
        }
        for (i in pts.indices) { val (x1, y1) = pts[i]; val (x2, y2) = pts[(i + 1) % pts.size]; area += x1 * y2 - x2 * y1 }
        area = abs(area) / 2
        // a roundabout drawn by hand is a curve of many points; a block of one-way streets has a few corners
        if (pts.size < MIN_LOOP_POINTS) return
        val roundness = 4 * PI * area / (perimeter * perimeter)
        if (roundness < MIN_ROUNDNESS) return
        // the roads on the loop: three or more (a junction, not a turning loop at a road's end)
        val loopEdges = edges.toHashSet()
        var arms = 0
        for (n in nodes) {
            it1.setBaseNode(n)
            while (it1.next()) if (it1.edge !in loopEdges && (it1.get(pe.access) || it1.getReverse(pe.access))) arms++
        }
        if (arms < 3) return
        val lat = nodes.sumOf { graph.lat(it) } / nodes.size; val lon = nodes.sumOf { graph.lon(it) } / nodes.size
        val names = edges.map { graph.name(it) }.filter { it.isNotEmpty() }.distinct().joinToString("/")
        r.add(Finding("anello-senza-etichetta", lat, lon,
            "giro a senso unico di ${perimeter.toInt()} m, rotondità ${"%.2f".format(java.util.Locale.ROOT, roundness)}, $arms strade, ${names.ifEmpty { "senza nome" }}: manca junction=roundabout?"))
    }

    companion object {
        private val MINOR = setOf(RoadClass.SERVICE, RoadClass.TRACK)
        private val LOOP_CLASSES = setOf(RoadClass.TRUNK, RoadClass.PRIMARY, RoadClass.SECONDARY, RoadClass.TERTIARY,
            RoadClass.UNCLASSIFIED, RoadClass.RESIDENTIAL, RoadClass.ROAD)
        private const val MAX_LOOP_EDGES = 10
        /** A roundabout's ring: up to ~70 m across. */
        private const val MAX_LOOP_M = 220.0
        private const val MIN_LOOP_M = 30.0
        private const val MIN_ROUNDNESS = 0.85
        private const val MIN_LOOP_POINTS = 8
    }
}
