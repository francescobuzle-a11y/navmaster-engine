package it.navmaster.engine.api

import it.navmaster.engine.RouteOptions
import it.navmaster.engine.index.SnapPosition
import it.navmaster.engine.routing.PointNotFoundException
import it.navmaster.engine.routing.RouteNotFoundException
import it.navmaster.engine.routing.RoutePath
import it.navmaster.engine.routing.Router
import it.navmaster.engine.storage.FetchMode
import it.navmaster.engine.util.DistanceCalc
import it.navmaster.engine.weighting.VehicleParameters
import it.navmaster.engine.weighting.WeightingFactory
import it.navmaster.engine.weighting.WeightingMethod
import java.util.Random
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertTrue

/**
 * NavMaster `{"navmaster": {"start_heading": "strict"}}` su Heidelberg (camion, core-ALT
 * edge-based come sul tablet): la richiesta, le risposte identiche senza l'opzione (o con un altro
 * valore), e partenze a caso (torri e metà arco) che con l'opzione lasciano il punto nella
 * direzione di marcia, col core e con la ricerca piena edge-based.
 */
class StrictStartHeadingHeidelbergTest {
    private val g get() = Heidelberg.graph

    @Test
    fun `the option is read only as start_heading strict`() {
        val pts = listOf(49.4094 to 8.6937, 49.4036 to 8.6757)
        fun req(extra: String) = DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(pts, extra))
        val strict = req(""","bearings":[[90,20],[]],"navmaster":{"start_heading":"strict"}""")
        assertTrue(strict.strictStartHeading); assertTrue(strict.strictStart)
        assertEquals(20.0, strict.strictSnapTolerance(0)); assertTrue(strict.strictSnapTolerance(1).isNaN())
        // senza la deviazione: 45°
        assertEquals(Router.STRICT_HEADING_SNAP_TOLERANCE, req(""","bearings":[[90],[]],"navmaster":{"start_heading":"strict"}""").strictSnapTolerance(0))
        // altri valori, assente, o senza direzione al primo punto: come ORS
        for (extra in listOf(""","bearings":[[90,20],[]],"navmaster":{"start_heading":"soft"}""", ""","bearings":[[90,20],[]],"navmaster":{"start_heading":true}""",
                ""","bearings":[[90,20],[]]""", ""","bearings":[[],[90,20]],"navmaster":{"start_heading":"strict"}""", ""","navmaster":{"start_heading":"strict"}""")) {
            val r = req(extra)
            assertFalse(r.strictStart, extra); assertTrue(r.strictSnapTolerance(0).isNaN(), extra)
        }
        // i pezzi di un viaggio tra Paesi: solo quello che parte dalla partenza (con la sua direzione)
        val first = strict.withPoints(listOf(pts[0], 49.40 to 8.68), null, null, listOf(90.0, null))
        assertTrue(first.strictStart); assertEquals(20.0, first.strictSnapTolerance(0))
        assertFalse(strict.withPoints(listOf(49.40 to 8.68, pts[1]), null, null, listOf(90.0, null)).strictStart)
        assertFalse(strict.withPoints(listOf(pts[0], pts[1]), null, null, listOf(null, null)).strictStart)
        assertTrue(strict.withAvoidPenalty(true).strictStart)
    }

    @Test
    fun `without the option the answers do not change`() {
        val service = DirectionsService(g)
        val pool = Heidelberg.points(6, 7)
        val rnd = Random(7)
        for (k in 0 until 12) {
            val a = pool[rnd.nextInt(pool.size)]; val b = pool.filter { it != a }[rnd.nextInt(pool.size - 1)]
            val bearings = ""","bearings":[[${rnd.nextInt(360)},${30 + rnd.nextInt(60)}],[]]"""
            val base = service.handle(DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(listOf(a, b), bearings)), ResponseFormat.GEOJSON)
            val other = service.handle(DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(listOf(a, b), """$bearings,"navmaster":{"start_heading":"ors"}""")), ResponseFormat.GEOJSON)
            assertEquals(Heidelberg.features(base), Heidelberg.features(other))
            // l'opzione senza direzione al primo punto non cambia nulla
            val plain = service.handle(DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(listOf(a, b))), ResponseFormat.GEOJSON)
            val noBearing = service.handle(DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(listOf(a, b), ""","navmaster":{"start_heading":"strict"}""")), ResponseFormat.GEOJSON)
            assertEquals(Heidelberg.features(plain), Heidelberg.features(noBearing))
            // con l'opzione la risposta c'è (la cache dei tratti non confonde le due)
            val strict = service.handle(DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(listOf(a, b), """$bearings,"navmaster":{"start_heading":"strict"}""")), ResponseFormat.GEOJSON)
            assertTrue(Heidelberg.features(strict).isNotEmpty())
            val again = service.handle(DirectionsRequest.fromJson("driving-hgv", Heidelberg.body(listOf(a, b), bearings)), ResponseFormat.GEOJSON)
            assertEquals(Heidelberg.features(base), Heidelberg.features(again))
        }
    }

    private fun angle(a: Double, b: Double) = Math.abs(((a - b + 540.0) % 360.0) - 180.0)

    /** La direzione con cui il percorso lascia la partenza (verso il primo punto ad almeno 5 m). */
    private fun leaving(p: RoutePath): Double? {
        val pts = p.points()
        if (pts.size < 2) return null
        var j = 1
        while (j < pts.size - 1 && DistanceCalc.haversine(pts.lat(0), pts.lon(0), pts.lat(j), pts.lon(j)) < 5.0) j++
        return DistanceCalc.bearing(pts.lat(0), pts.lon(0), pts.lat(j), pts.lon(j))
    }

    @Test
    fun `strict start leaves in the direction of travel with the core and the full search`() {
        val params = VehicleParameters(height = 4.0, weight = 12.0)
        val core = g.router(RouteOptions(profile = "driving-hgv", vehicleParameters = params, hasBearings = true))
        assertEquals("core_alt_edge_based", core.algorithm)
        val eb = g.router(RouteOptions(profile = "driving-hgv", vehicleParameters = params, hasBearings = true, allowCH = false))
        assertEquals("dijkstra_edge_based", eb.algorithm)
        val bg = g.graph
        val weighting = WeightingFactory.create(g.encoding, g.encoding.profile("heavyvehicle"), WeightingMethod.RECOMMENDED)
        val iter = bg.createEdgeIterator()
        val dests = Heidelberg.points(5, 11)
        val rnd = Random(5)
        var cases = 0; var towers = 0; var orsForward = 0; var strictForward = 0; var strictBack = 0
        var coreUturnOrs = 0; var fullForward = 0
        repeat(1000) {
            // un camion su una strada: un punto su un arco (o sulla sua torre) e la direzione dell'arco in uno dei due versi
            val edge = rnd.nextInt(bg.edgeCount)
            val geo = bg.fetchWayGeometry(edge, false, FetchMode.ALL)
            if (geo.size < 2 || bg.distance(edge) < 30) return@repeat
            val i = rnd.nextInt(geo.size - 1)
            val onTower = rnd.nextInt(3) == 0
            val t = if (onTower) 0.0 else 0.2 + 0.6 * rnd.nextDouble()
            val lat = geo.lat(i) + (geo.lat(i + 1) - geo.lat(i)) * t; val lon = geo.lon(i) + (geo.lon(i + 1) - geo.lon(i)) * t
            val b = DistanceCalc.bearing(geo.lat(i), geo.lon(i), geo.lat(i + 1), geo.lon(i + 1))
            // un verso in cui il camion può percorrere l'arco (non contromano su un senso unico)
            val forward = rnd.nextBoolean()
            iter.setEdge(edge, bg.nodeA(edge))
            if (weighting.edgeWeight(iter, !forward).isInfinite()) return@repeat
            val heading = if (forward) b else (b + 180.0) % 360.0
            val dest = dests[rnd.nextInt(dests.size)]
            val sOrs = try { core.snap(lat, lon, 400.0, 0, heading = heading) } catch (e: PointNotFoundException) { return@repeat }
            val sStrict = core.snap(lat, lon, 400.0, 0, heading = heading, strictTolerance = Router.STRICT_HEADING_SNAP_TOLERANCE)
            val to = core.snap(dest.first, dest.second, 400.0, 1)
            val label = "da (%.7f, %.7f) verso %.0f° a (%.5f, %.5f)".format(lat, lon, heading, dest.first, dest.second)
            val ors = try { core.route(sOrs, to, fromHeading = heading) } catch (e: RouteNotFoundException) { null }
            val strict = try { core.route(sStrict, to, fromHeading = heading, strictStart = true) } catch (e: RouteNotFoundException) { null }
            // mai «nessun percorso» dove ORS ne trova uno (stesso aggancio: la direzione è solo una penalità)
            val orsSameSnap = try { core.route(sStrict, to, fromHeading = heading) } catch (e: RouteNotFoundException) { null }
            if (orsSameSnap != null) assertNotNull(strict, "$label: nessun percorso con start_heading strict")
            if (ors == null || strict == null) return@repeat
            val full = eb.route(sStrict, to, fromHeading = heading, strictStart = true)
            assertTrue(eb.isLegal(full), "$label: svolta vietata nella ricerca piena")
            for (k in 1 until strict.edges.size) assertEquals(strict.edges[k - 1].adjNode, strict.edges[k].baseNode, "$label: percorso spezzato")
            // senza l'opzione il core (CH node-based fuori dal core) a volte arriva alla torre alle spalle con
            // uno shortcut che fa inversione poco dopo la partenza (più leggero dei 300 s): così da sempre, si conta
            // soltanto; con l'opzione mai (CoreDijkstra.phase1NoUturns)
            if (orsSameSnap != null && !core.isLegal(orsSameSnap)) coreUturnOrs++
            assertTrue(core.isLegal(strict), "$label: svolta vietata o inversione col core (inversione a ${uturnAt(strict)} m)")
            // la ricerca piena è esatta: mai più pesante del core (anche con la penalità della partenza); più leggera
            // solo per i giri che il core non rappresenta (EdgeBasedVsCoreTest), ma parte nello stesso verso (sotto)
            assertTrue(full.weight <= strict.weight + 0.05 + strict.weight * 1e-4, "$label: ricerca piena ${full.weight} vs core ${strict.weight}")
            val lf = leaving(full)
            val lo = leaving(ors) ?: return@repeat
            val ls = leaving(strict) ?: return@repeat
            cases++
            if (lf != null && angle(lf, heading) <= Router.HEADING_TOLERANCE) fullForward++
            if (sStrict.position == SnapPosition.TOWER) towers++
            if (angle(lo, heading) <= Router.HEADING_TOLERANCE) orsForward++
            if (angle(ls, heading) <= Router.HEADING_TOLERANCE) strictForward++
            else {
                strictBack++
                // contro la direzione solo pagando la penalità forte, e solo se anche la ricerca piena (esatta) lo fa:
                // davanti c'è un vicolo cieco per il camion (inversioni vietate) o ogni via in avanti costa di più
                assertTrue(strict.weight >= Router.STRICT_HEADING_PENALTY - 1, "$label: parte contro la direzione senza la penalità (peso ${strict.weight})")
                assertTrue(lf == null || angle(lf, heading) > Router.HEADING_TOLERANCE, "$label: il core parte contro la direzione, la ricerca piena no (core ${strict.weight}, piena ${full.weight})")
            }
        }
        println("start_heading strict: $cases partenze ($towers su una torre): nella direzione di marcia ORS $orsForward, strict $strictForward " +
            "($strictBack contro: avanti nessuna via entro la penalità), ricerca piena strict $fullForward; percorsi ORS del core con un'inversione su un arco: $coreUturnOrs")
        assertTrue(cases >= 100, "poche partenze: $cases")
        assertTrue(towers > 0, "nessuna partenza su una torre")
        assertTrue(strictForward > orsForward, "la partenza stretta dovrebbe cambiare qualche percorso: strict $strictForward, ORS $orsForward")
        assertEquals(fullForward, strictForward, "core e ricerca piena dovrebbero partire nello stesso verso")
    }

    /** I metri dalla partenza alla prima inversione su un arco (lo stesso arco due volte di seguito), null se nessuna. */
    private fun uturnAt(p: RoutePath): Double? {
        var m = 0.0
        for (k in 1 until p.edges.size) {
            m += p.edges[k - 1].distance
            if (p.edges[k].edge == p.edges[k - 1].edge) return m
        }
        return null
    }
}
