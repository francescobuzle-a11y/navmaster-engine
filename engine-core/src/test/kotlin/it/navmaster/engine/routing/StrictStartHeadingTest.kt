package it.navmaster.engine.routing

import it.navmaster.engine.index.LocationIndex
import it.navmaster.engine.index.SnapPosition
import it.navmaster.engine.storage.BaseGraph
import it.navmaster.engine.storage.BooleanEncodedValue
import it.navmaster.engine.storage.EncodedValueRegistry
import it.navmaster.engine.storage.GraphDirectory
import it.navmaster.engine.storage.TurnCostEncoding
import it.navmaster.engine.storage.TurnCostStorage
import it.navmaster.engine.util.DistanceCalc
import it.navmaster.engine.weighting.EdgeFilter
import it.navmaster.engine.weighting.TurnCostProvider
import it.navmaster.engine.weighting.Weighting
import java.nio.file.Files
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotEquals
import kotlin.test.assertTrue

/**
 * NavMaster `start_heading: "strict"` ([Router.route] con `strictStart`, [Router.snap] con
 * `strictTolerance`) su piccoli grafi: la partenza segue la direzione di marcia anche quando
 * tornare indietro costerebbe molto meno (fino a [Router.STRICT_HEADING_PENALTY]), anche da una
 * torre; da un vicolo cieco si torna comunque indietro; senza l'opzione tutto resta come ORS.
 * Con la ricerca node-based e con quella edge-based (inversioni a U vietate, come sul tablet);
 * il core-ALT edge-based è provato su Heidelberg (`StrictStartHeadingHeidelbergTest`).
 */
class StrictStartHeadingTest {
    private fun tmp() = Files.createTempDirectory("nme-strict").toFile().also { it.deleteOnExit() }

    /** Peso = distanza (metri); gli archi di [oneway] solo nel verso A→B in cui sono stati aggiunti. */
    private class DistanceWeighting(private val oneway: Set<Int> = emptySet()) : Weighting {
        override val name = "distance"
        override fun minWeight(distanceMeters: Double) = distanceMeters
        override fun edgeWeight(edge: BaseGraph.EdgeIterator, reverse: Boolean): Double {
            val aToB = edge.reverse == reverse
            return if (edge.edge in oneway && !aToB) Double.POSITIVE_INFINITY else edge.distance
        }
        override fun edgeMillis(edge: BaseGraph.EdgeIterator, reverse: Boolean) = (edge.distance * 100).toLong()
    }

    private fun newGraph(): BaseGraph = BaseGraph(GraphDirectory(tmp()), EncodedValueRegistry.Builder().add(BooleanEncodedValue("x")).build())

    private fun BaseGraph.link(a: Int, b: Int): Int = addEdge(a, b, DistanceCalc.haversine(lat(a), lon(a), lat(b), lon(b)))

    /**
     * Una strada est-ovest (lat 0) W—A—B—E, un anello da E a nord fino sopra W (E—NE—NW—W), la
     * destinazione D a ovest di W e un vicolo cieco a sud di B (B—S1—S2):
     *
     *   NW ——————————————————————— NE
     *   |                           |
     *   D — W —— A — x — B ———————— E        x: la partenza (0, 0.003), verso est
     *                    |
     *                    S1 — S2 (fine)
     *
     * Da x verso D: tornando indietro (ovest) ~555 m, proseguendo verso est e l'anello ~3000 m:
     * più dei 300 s di ORS, meno dei 3600 della partenza stretta.
     */
    private class Net(val g: BaseGraph, val w: Int, val a: Int, val b: Int, val e: Int, val d: Int, val s1: Int, val s2: Int, val tc: TurnCostProvider)

    private fun net(): Net {
        val g = newGraph()
        val d = g.addNode(0.0, -0.002); val w = g.addNode(0.0, 0.0); val a = g.addNode(0.0, 0.002); val b = g.addNode(0.0, 0.004)
        val e = g.addNode(0.0, 0.012); val ne = g.addNode(0.002, 0.012); val nw = g.addNode(0.002, 0.0)
        val s1 = g.addNode(-0.001, 0.004); val s2 = g.addNode(-0.002, 0.004)
        g.link(d, w); g.link(w, a); g.link(a, b); g.link(b, e); g.link(e, ne); g.link(ne, nw); g.link(nw, w)
        g.link(b, s1); g.link(s1, s2)
        val tc = TurnCostProvider(TurnCostStorage(GraphDirectory(tmp()), TurnCostEncoding(listOf("p"))), "p")
        return Net(g, w, a, b, e, d, s1, s2, tc)
    }

    /** I due router del grafo: node-based e edge-based (inversioni vietate). */
    private fun routers(n: Net, oneway: Set<Int> = emptySet()): List<Router> {
        val index = LocationIndex.build(n.g)
        val wt = DistanceWeighting(oneway)
        return listOf(Router(n.g, index, wt, EdgeFilter.ALL), Router(n.g, index, wt, EdgeFilter.ALL, n.tc))
    }

    /** Il nodo da cui il percorso lascia la partenza: quello d'arrivo del primo arco. */
    private fun firstNode(p: RoutePath) = p.edges.first().adjNode

    /** La direzione del primo tratto (gradi), dal primo punto. */
    private fun firstBearing(p: RoutePath): Double {
        val g = p.edges.first().geometry
        return DistanceCalc.bearing(g.lat(0), g.lon(0), g.lat(1), g.lon(1))
    }

    private fun angle(a: Double, b: Double) = Math.abs(((a - b + 540.0) % 360.0) - 180.0)

    @Test
    fun `mid-edge start against the heading goes forward even when much longer`() {
        val n = net()
        for (r in routers(n)) {
            val from = r.snap(0.0, 0.003, 400.0, 0, heading = 90.0)
            val fromStrict = r.snap(0.0, 0.003, 400.0, 0, heading = 90.0, strictTolerance = Router.STRICT_HEADING_SNAP_TOLERANCE)
            assertNotEquals(SnapPosition.TOWER, from.position)
            assertEquals(from.edge, fromStrict.edge)
            val to = r.snap(0.0, -0.002, 400.0, 1)
            // la ricerca node-based (senza costi di svolta) inverte gratis in ogni nodo, come ORS: proseguire fino a B
            // e tornare indietro (~777 m) batte sia l'anello sia la partenza all'indietro, con o senza l'opzione
            val edgeBased = r.algorithm.endsWith("edge_based")
            // ORS: tornare indietro (~555 m + 300) costa meno che proseguire (~3000 m)
            val ors = r.route(from, to, fromHeading = 90.0)
            if (edgeBased) {
                assertEquals(n.a, firstNode(ors), "${r.algorithm}: ORS dovrebbe tornare indietro verso A")
                assertTrue(ors.distance < 700, "${r.algorithm}: ${ors.distance} m")
                assertEquals(ors.distance + Router.HEADING_PENALTY, ors.weight, 1.0)
            }
            // strict: si prosegue verso est (B) e, edge-based, si fa l'anello
            val strict = r.route(fromStrict, to, fromHeading = 90.0, strictStart = true)
            assertEquals(n.b, firstNode(strict), "${r.algorithm}: la partenza stretta dovrebbe proseguire verso B")
            if (edgeBased) assertTrue(strict.distance in 2800.0..3200.0, "${r.algorithm}: ${strict.distance} m")
            assertEquals(strict.distance, strict.weight, 1.0, "${r.algorithm}: nessuna penalità proseguendo")
            assertTrue(angle(firstBearing(strict), 90.0) < 10)
            // senza direzione l'opzione non cambia nulla
            val none = r.route(from, to)
            val noneStrict = r.route(from, to, strictStart = true)
            assertEquals(none.weight, noneStrict.weight, 1e-9)
            assertEquals(none.edges.map { it.edge }, noneStrict.edges.map { it.edge })
        }
    }

    @Test
    fun `strict start still turns around when the forward route costs more than the penalty`() {
        // la stessa rete con l'anello lungo ~11 km (E molto più a est): proseguire costa più di 3600 in più
        val g = newGraph()
        val d = g.addNode(0.0, -0.002); val w = g.addNode(0.0, 0.0); val a = g.addNode(0.0, 0.002); val b = g.addNode(0.0, 0.004)
        val e = g.addNode(0.0, 0.05); val ne = g.addNode(0.002, 0.05); val nw = g.addNode(0.002, 0.0)
        g.link(d, w); g.link(w, a); g.link(a, b); g.link(b, e); g.link(e, ne); g.link(ne, nw); g.link(nw, w)
        val tc = TurnCostProvider(TurnCostStorage(GraphDirectory(tmp()), TurnCostEncoding(listOf("p"))), "p")
        val index = LocationIndex.build(g)
        val r = Router(g, index, DistanceWeighting(), EdgeFilter.ALL, tc)
        val from = r.snap(0.0, 0.003, 400.0, 0, heading = 90.0, strictTolerance = 45.0)
        val p = r.route(from, r.snap(0.0, -0.002, 400.0, 1), fromHeading = 90.0, strictStart = true)
        assertEquals(a, firstNode(p), "${r.algorithm}: oltre la penalità si torna indietro")
        assertEquals(p.distance + Router.STRICT_HEADING_PENALTY, p.weight, 1.0)
        // node-based: avanti fino a B e inversione lì (gratis, come ORS), mai la partenza all'indietro
        val nb = Router(g, index, DistanceWeighting(), EdgeFilter.ALL)
        val q = nb.route(nb.snap(0.0, 0.003, 400.0, 0, heading = 90.0, strictTolerance = 45.0), nb.snap(0.0, -0.002, 400.0, 1), fromHeading = 90.0, strictStart = true)
        assertEquals(b, firstNode(q)); assertEquals(q.distance, q.weight, 1.0)
    }

    @Test
    fun `strict start turns around at the roundabout ahead and comes back past the start`() {
        // D — W — A — x — B — C, in C una rotatoria a senso unico (C→L1→L2→C): verso D si prosegue fino
        // alla rotatoria e si torna passando di nuovo da B e dalla partenza (un percorso che ripassa dagli stessi nodi)
        val g = newGraph()
        val d = g.addNode(0.0, -0.002); val w = g.addNode(0.0, 0.0); val a = g.addNode(0.0, 0.002); val b = g.addNode(0.0, 0.004)
        val c = g.addNode(0.0, 0.006); val l1 = g.addNode(0.0005, 0.0065); val l2 = g.addNode(-0.0005, 0.0065)
        g.link(d, w); g.link(w, a); g.link(a, b); g.link(b, c)
        val ring = setOf(g.link(c, l1), g.link(l1, l2), g.link(l2, c))
        val tc = TurnCostProvider(TurnCostStorage(GraphDirectory(tmp()), TurnCostEncoding(listOf("p"))), "p")
        val r = Router(g, LocationIndex.build(g), DistanceWeighting(ring), EdgeFilter.ALL, tc)
        val from = r.snap(0.0, 0.003, 400.0, 0, heading = 90.0, strictTolerance = 45.0)
        val to = r.snap(0.0, -0.002, 400.0, 1)
        assertEquals(a, firstNode(r.route(from, to, fromHeading = 90.0)), "ORS: indietro")
        val p = r.route(from, to, fromHeading = 90.0, strictStart = true)
        assertEquals(b, firstNode(p), "strict: avanti fino alla rotatoria")
        assertEquals(p.distance, p.weight, 1.0)
        assertTrue(p.edges.any { it.edge in ring }, "il percorso dovrebbe fare il giro della rotatoria")
        assertTrue(r.isLegal(p))
        for (k in 1 until p.edges.size) assertEquals(p.edges[k - 1].adjNode, p.edges[k].baseNode)
    }

    @Test
    fun `tower start applies the heading to the edges leaving the tower`() {
        val n = net()
        for (r in routers(n)) {
            // esattamente sul nodo A, verso est
            val from = r.snap(0.0, 0.002, 400.0, 0, heading = 90.0, strictTolerance = 45.0)
            assertEquals(SnapPosition.TOWER, from.position, "${r.algorithm}: la partenza dovrebbe essere la torre A")
            assertEquals(n.a, from.closestNode)
            val to = r.snap(0.0, -0.002, 400.0, 1)
            // ORS su una torre ignora la direzione: verso W
            val ors = r.route(from, to, fromHeading = 90.0)
            assertEquals(n.w, firstNode(ors), "${r.algorithm}: ORS parte verso W")
            assertEquals(ors.distance, ors.weight, 1.0)
            // strict: verso B
            val strict = r.route(from, to, fromHeading = 90.0, strictStart = true)
            assertEquals(n.b, firstNode(strict), "${r.algorithm}: la partenza stretta dalla torre prosegue verso B")
            assertEquals(strict.distance, strict.weight, 1.0)
            for (k in 1 until strict.edges.size) assertEquals(strict.edges[k - 1].adjNode, strict.edges[k].baseNode)
            assertTrue(r.isLegal(strict))
            // la direzione verso ovest: la torre parte verso W senza penalità
            val west = r.route(from, to, fromHeading = 270.0, strictStart = true)
            assertEquals(n.w, firstNode(west))
            assertEquals(ors.weight, west.weight, 1e-6)
            // arrivo su un arco della torre (fra A e B), davanti: il tratto diretto
            val ahead = r.route(from, r.snap(0.0, 0.003, 400.0, 1), fromHeading = 90.0, strictStart = true)
            assertEquals(1, ahead.edges.size); assertEquals(ahead.distance, ahead.weight, 1.0)
            assertTrue(ahead.distance in 100.0..125.0, "${ahead.distance}")
            // arrivo sull'arco alle spalle (fra W e A): proseguire e fare l'anello (~3400 m) costa meno della penalità
            val behind = r.route(from, r.snap(0.0, 0.001, 400.0, 1), fromHeading = 90.0, strictStart = true)
            assertEquals(n.b, firstNode(behind), "${r.algorithm}: dietro la torre si arriva facendo l'anello")
            // arrivo sulla torre stessa: percorso vuoto
            assertEquals(0.0, r.route(from, r.snap(0.0, 0.002, 400.0, 1), fromHeading = 90.0, strictStart = true).distance)
        }
    }

    @Test
    fun `dead end start still finds a route`() {
        val n = net()
        for (r in routers(n)) {
            // a metà del vicolo cieco B—S1—S2, verso sud (verso la fine)
            val mid = r.snap(-0.0015, 0.004, 400.0, 0, heading = 180.0, strictTolerance = 45.0)
            assertNotEquals(SnapPosition.TOWER, mid.position)
            val to = r.snap(0.0, -0.002, 400.0, 1)
            val p = r.route(mid, to, fromHeading = 180.0, strictStart = true)
            assertTrue(p.found && p.edges.isNotEmpty(), "${r.algorithm}: nessun percorso dal vicolo cieco")
            for (k in 1 until p.edges.size) assertEquals(p.edges[k - 1].adjNode, p.edges[k].baseNode)
            // sulla torre S1 in mezzo al vicolo, verso sud
            val tower = r.snap(-0.001, 0.004, 400.0, 0, heading = 180.0, strictTolerance = 45.0)
            assertEquals(SnapPosition.TOWER, tower.position)
            val q = r.route(tower, to, fromHeading = 180.0, strictStart = true)
            assertTrue(q.found && q.edges.isNotEmpty(), "${r.algorithm}: nessun percorso dalla torre nel vicolo cieco")
            for (k in 1 until q.edges.size) assertEquals(q.edges[k - 1].adjNode, q.edges[k].baseNode)
            assertTrue(r.isLegal(q))
            // in fondo al vicolo (la torre S2, un solo arco, contro la direzione): si torna indietro
            val end = r.snap(-0.002, 0.004, 400.0, 0, heading = 180.0, strictTolerance = 45.0)
            assertEquals(SnapPosition.TOWER, end.position)
            val z = r.route(end, to, fromHeading = 180.0, strictStart = true)
            assertEquals(n.s1, firstNode(z))
            assertEquals(z.distance + Router.STRICT_HEADING_PENALTY, z.weight, 1.0)
        }
    }

    @Test
    fun `strict snap looks for the carriageway going the given way within 40 m`() {
        // due carreggiate a senso unico 30 m l'una dall'altra: quella a sud va verso ovest, quella a nord verso est
        val g = newGraph()
        val sE = g.addNode(0.0, 0.004); val sW = g.addNode(0.0, 0.0)
        val nW = g.addNode(0.00027, 0.0); val nE = g.addNode(0.00027, 0.004)
        val south = g.link(sE, sW); val north = g.link(nW, nE)
        g.link(sW, nW); g.link(nE, sE)
        val index = LocationIndex.build(g)
        val r = Router(g, index, DistanceWeighting(setOf(south, north)), EdgeFilter.ALL)
        // il mezzo è sulla carreggiata sud, ma va verso est
        val ors = r.snap(0.0, 0.002, 400.0, 0, heading = 90.0)
        assertEquals(south, ors.edge, "ORS: entro 20 m nessuna strada verso est, la più vicina")
        val strict = r.snap(0.0, 0.002, 400.0, 0, heading = 90.0, strictTolerance = 45.0)
        assertEquals(north, strict.edge, "strict: entro 40 m la carreggiata verso est")
        // il raggio chiesto minore dei 40 m limita la ricerca
        assertEquals(south, r.snap(0.0, 0.002, 25.0, 0, heading = 90.0, strictTolerance = 45.0).edge)
        // la tolleranza: una direzione a 40° dalla strada va bene con 45°, non con 30°
        assertEquals(north, r.snap(0.0, 0.002, 400.0, 0, heading = 130.0, strictTolerance = 45.0).edge)
        assertEquals(south, r.snap(0.0, 0.002, 400.0, 0, heading = 130.0, strictTolerance = 30.0).edge)
    }
}
