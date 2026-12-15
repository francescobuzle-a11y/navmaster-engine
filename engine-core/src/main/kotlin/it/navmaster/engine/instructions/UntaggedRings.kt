package it.navmaster.engine.instructions

import it.navmaster.engine.GRAPH_FORMAT_VERSION
import it.navmaster.engine.isReadableGraphFormat
import it.navmaster.engine.profile.RoadClass
import it.navmaster.engine.storage.BaseGraph
import it.navmaster.engine.storage.FetchMode
import it.navmaster.engine.storage.GraphDirectory
import it.navmaster.engine.storage.GraphEncoding
import it.navmaster.engine.storage.ProfileEncoding
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.cos

/**
 * Roundabouts drawn without their tag: a small round loop of one-way road (a closed way with
 * `oneway=yes` and no `junction=roundabout`) with three roads or more on it. Many in OpenStreetMap
 * (15 in the test area of Rimini and San Marino alone: Via Dario Campana, Piazza della Musica…);
 * without them the guidance said "Gira a destra" there too. Found when the graph is built, their
 * edges go to the file `ring_edges` (optional: older graphs have none, older engines ignore it) and
 * [InstructionsBuilder] takes them as a ring of a roundabout.
 *
 * Round means a circle drawn by hand: many points (a block of one-way streets has a few corners)
 * and 4πA/P² of at least [MIN_ROUNDNESS] (1 a circle, 0.785 a square).
 */
object UntaggedRings {
    const val FILE = "ring_edges"

    class Loop(val nodes: IntArray, val edges: IntArray, val perimeter: Double, val roundness: Double, val arms: Int, val lat: Double, val lon: Double, val names: String)

    private val LOOP_CLASSES = setOf(RoadClass.TRUNK, RoadClass.PRIMARY, RoadClass.SECONDARY, RoadClass.TERTIARY,
        RoadClass.UNCLASSIFIED, RoadClass.RESIDENTIAL, RoadClass.ROAD)
    private const val MAX_LOOP_EDGES = 10
    /** A roundabout's ring: up to ~70 m across. */
    private const val MAX_LOOP_M = 220.0
    private const val MIN_LOOP_M = 30.0
    const val MIN_ROUNDNESS = 0.85
    private const val MIN_LOOP_POINTS = 8

    /** The profile whose one-way roads are looked at: the lorry's, else the first. */
    fun profileOf(encoding: GraphEncoding): ProfileEncoding =
        encoding.profiles.firstOrNull { it.profile.name == InstructionsBuilder.TERRAIN_PROFILE } ?: encoding.profiles.first()

    fun find(graph: BaseGraph, encoding: GraphEncoding, pe: ProfileEncoding = profileOf(encoding)): List<Loop> {
        val sh = encoding.shared
        val found = ArrayList<Loop>()
        val seen = HashSet<List<Int>>()
        val stackNodes = IntArray(MAX_LOOP_EDGES + 1); val stackEdges = IntArray(MAX_LOOP_EDGES)
        val its = Array(MAX_LOOP_EDGES + 1) { graph.createEdgeIterator() }
        val dists = DoubleArray(MAX_LOOP_EDGES + 1)
        val it1 = graph.createEdgeIterator()
        fun oneway(e: BaseGraph.EdgeIterator) =
            e.get(pe.access) && !e.getReverse(pe.access) && !e.get(sh.roundabout) && e.get(sh.roadClass) in LOOP_CLASSES

        fun loopFound(nodes: IntArray, edges: IntArray, perimeter: Double) {
            if (perimeter < MIN_LOOP_M) return
            val lat0 = graph.lat(nodes[0]); val lon0 = graph.lon(nodes[0])
            val kx = 111_320.0 * cos(lat0 * PI / 180); val ky = 110_540.0
            val xs = ArrayList<Double>(); val ys = ArrayList<Double>()
            for (i in nodes.indices) {
                it1.setEdge(edges[i], nodes[i])
                val g = it1.fetchWayGeometry(FetchMode.BASE_AND_PILLAR)
                for (j in 0 until g.size) { xs.add((g.lon(j) - lon0) * kx); ys.add((g.lat(j) - lat0) * ky) }
            }
            if (xs.size < MIN_LOOP_POINTS) return
            var area = 0.0
            for (i in xs.indices) { val k = (i + 1) % xs.size; area += xs[i] * ys[k] - xs[k] * ys[i] }
            val roundness = 4 * PI * (abs(area) / 2) / (perimeter * perimeter)
            if (roundness < MIN_ROUNDNESS) return
            // the roads on the loop: three or more (a junction, not a turning loop at a road's end)
            val loopEdges = edges.toHashSet()
            var arms = 0
            for (n in nodes) {
                it1.setBaseNode(n)
                while (it1.next()) if (it1.edge !in loopEdges && (it1.get(pe.access) || it1.getReverse(pe.access))) arms++
            }
            if (arms < 3) return
            val names = edges.map { graph.name(it) }.filter { it.isNotEmpty() }.distinct().joinToString("/")
            found.add(Loop(nodes, edges, perimeter, roundness, arms, nodes.sumOf { graph.lat(it) } / nodes.size, nodes.sumOf { graph.lon(it) } / nodes.size, names))
        }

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
                        if (seen.add(stackEdges.copyOf(depth + 1).sorted())) loopFound(stackNodes.copyOf(depth + 1), stackEdges.copyOf(depth + 1), d)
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
        return found
    }

    fun edgesOf(loops: List<Loop>): IntArray = loops.flatMap { it.edges.asList() }.distinct().sorted().toIntArray()

    fun save(dir: GraphDirectory, edges: IntArray) {
        val da = dir.create(FILE)
        da.ensureCapacity(edges.size * 4L + 4)
        for (i in edges.indices) da.setInt(i * 4L, edges[i])
        da.setHeader(0, GRAPH_FORMAT_VERSION); da.setHeader(1, edges.size)
        da.flush(); da.close()
    }

    /** The sorted edge ids; empty when the graph has no such file. */
    fun load(dir: GraphDirectory): IntArray {
        val da = dir.open(FILE) ?: return IntArray(0)
        try {
            if (!isReadableGraphFormat(da.getHeader(0))) return IntArray(0)
            return IntArray(da.getHeader(1)) { da.getInt(it * 4L) }
        } finally { da.close() }
    }
}
