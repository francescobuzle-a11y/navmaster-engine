package it.navmaster.engine.instructions

import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.profile.RoadClass
import it.navmaster.engine.profile.SpeedModel
import it.navmaster.engine.routing.PathEdge
import it.navmaster.engine.routing.RoutePath
import it.navmaster.engine.storage.FetchMode
import java.util.BitSet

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
        navmasterSpeeds = rg.speedModel == SpeedModel.NAVMASTER.id, miniRoundabouts = rg.miniRoundabouts, leftHandTraffic = leftHand,
        untaggedRingEdges = rg.untaggedRingEdges)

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
            appendLine("rotonde disegnate senza etichetta (riconosciute dal motore, da segnare in OSM): $untaggedLoops")
            for ((k, v) in counts) appendLine("  $k: $v")
        }
    }

    private fun ringIt(e: it.navmaster.engine.storage.BaseGraph.EdgeIterator) =
        e.get(sh.roundabout) || java.util.Arrays.binarySearch(rg.untaggedRingEdges, e.edge) >= 0
    private fun isRing(edge: Int): Boolean { it2.setEdge(edge, graph.nodeA(edge)); return ringIt(it2) }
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
            while (it1.next()) if (ringIt(it1) && it1.get(pe.access)) { if (k < 2) ringOut[k] = it1.edge; k++ }
            return k
        }
        /** The node has a road out of the ring one can take (its arms only coming in do not count). */
        fun exitsAt(n: Int, except: Int = -1): List<Int> {
            val out = ArrayList<Int>(2)
            it1.setBaseNode(n)
            while (it1.next()) if (!ringIt(it1) && it1.get(pe.access) && it1.adjNode != except && it1.adjNode != n) out.add(it1.edge)
            return out
        }
        var n = ringNode.nextSetBit(0)
        while (n >= 0) {
            val k = ringOuts(n)
            if (k == 0) {
                // a ring that stops here: a piece of it is not tagged as a roundabout (or the driving is forbidden)
                var hasRingIn = false
                it1.setBaseNode(n)
                while (it1.next()) if (ringIt(it1) && it1.getReverse(pe.access)) hasRingIn = true
                if (hasRingIn) r.add(Finding("anello-interrotto", graph.lat(n), graph.lon(n), "l'anello della rotonda finisce qui: un pezzo non è segnato junction=roundabout?"))
            } else if (k > 1) {
                r.add(Finding("anello-a-due-sensi", graph.lat(n), graph.lon(n), "dal nodo si va sull'anello in due direzioni (anello a doppio senso o due rotonde che si toccano)"))
            }
            if (k == 1) {
                val firstRing = ringOut[0]
                // the entries: roads from which one comes into the ring at n
                val entries = ArrayList<Int>(2)
                it1.setBaseNode(n)
                while (it1.next()) if (!ringIt(it1) && it1.getReverse(pe.access) && it1.adjNode != n) entries.add(it1.edge)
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
                if (ringIt(it1)) onRing = true
                arms.add(it1.edge)
            }
            if (onRing) { r.add(Finding("mini-su-anello", graph.lat(m), graph.lon(m), "highway=mini_roundabout su un nodo di un anello junction=roundabout")); continue }
            // one arm per direction, as the guidance counts them: a way drawn twice is one road
            val dirs = builder.miniArms(m) ?: continue
            if (dirs.size < 3) continue // a point on a road: no junction, nothing to say
            r.miniJunctions++
            for (a in arms) {
                val from = graph.nodeA(a).let { if (it == m) graph.nodeB(a) else it }
                it1.setEdge(a, from); if (!it1.get(pe.access)) continue // no way in by this arm
                for (b in arms) {
                    if (b == a) continue
                    it1.setEdge(b, m); if (!it1.get(pe.access)) continue // no way out by this arm
                    r.miniPairs++
                    val ra = roundabouts(listOf(pathEdge(a, from), pathEdge(b, m)))
                    // the exit is one of the other directions; back by the twin of the arrival it is the last one
                    val back = dirs.any { a in it.edges && b in it.edges }
                    val last = if (back) dirs.size else dirs.size - 1
                    if (ra.size == 1 && ra[0].exitNumber in 1..last) r.miniPairsOk++
                    else r.add(Finding("mini-istruzione", graph.lat(m), graph.lon(m),
                        "da ${graph.name(a).ifEmpty { "?" }} a ${graph.name(b).ifEmpty { "?" }}: " +
                            (if (ra.isEmpty()) "nessuna rotonda annunciata" else "uscita ${ra.map { it.exitNumber }}")))
                }
            }
        }
    }

    // --- roundabouts drawn without a tag ---------------------------------------------------------

    private fun untagged(r: Result) {
        for (l in UntaggedRings.find(graph, rg.encoding, pe)) {
            r.untaggedLoops++
            val known = l.edges.all { java.util.Arrays.binarySearch(rg.untaggedRingEdges, it) >= 0 }
            r.add(Finding(if (known) "rotonda-senza-etichetta" else "rotonda-senza-etichetta-non-riconosciuta", l.lat, l.lon,
                "giro a senso unico di ${l.perimeter.toInt()} m, rotondità ${"%.2f".format(java.util.Locale.ROOT, l.roundness)}, ${l.arms} strade, " +
                    "${l.names.ifEmpty { "senza nome" }}: " + (if (known) "annunciata come rotonda; " else "grafo di prima: annunciata come svolta; ") + "in OSM manca junction=roundabout"))
        }
    }

    companion object {
        private val MINOR = setOf(RoadClass.SERVICE, RoadClass.TRACK)
    }
}
