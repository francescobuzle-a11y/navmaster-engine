package it.navmaster.engine.routing

import it.navmaster.engine.ch.CHGraph
import it.navmaster.engine.ch.CoreDijkstra
import it.navmaster.engine.ch.CoreManyToOne
import it.navmaster.engine.ch.DijkstraBidirectionCH
import it.navmaster.engine.index.LocationIndex
import it.navmaster.engine.index.Snap
import it.navmaster.engine.index.SnapPosition
import it.navmaster.engine.storage.BaseGraph
import it.navmaster.engine.storage.FetchMode
import it.navmaster.engine.storage.PointList
import it.navmaster.engine.util.DistanceCalc
import it.navmaster.engine.weighting.EdgeFilter
import it.navmaster.engine.weighting.TurnCostProvider
import it.navmaster.engine.weighting.Weighting

/** Un arco percorso in una certa direzione, con la geometria effettivamente usata (anche parziale). */
class PathEdge(val edge: Int, val reverse: Boolean, val baseNode: Int, val adjNode: Int, val geometry: PointList, val distance: Double, val millis: Long, val weight: Double, val name: String)

/** Percorso completo fra due coordinate agganciate alla rete. */
class RoutePath(val edges: List<PathEdge>, val distance: Double, val millis: Long, val weight: Double) {
    val found get() = edges.isNotEmpty() || distance == 0.0

    /** Geometria concatenata senza punti duplicati ai raccordi. */
    fun points(): PointList {
        val pl = PointList()
        for (e in edges) {
            val start = if (pl.size > 0) 1 else 0
            for (i in start until e.geometry.size) pl.add(e.geometry.lat(i), e.geometry.lon(i), e.geometry.ele(i))
        }
        return pl
    }
}

class RouteNotFoundException(message: String) : RuntimeException(message)
class PointNotFoundException(message: String, val pointIndex: Int) : RuntimeException(message)

/**
 * Calcola un percorso fra coordinate: aggancio, ricerca bidirezionale fra le torri degli archi
 * agganciati con i costi dei tratti parziali, ricostruzione della geometria.
 *
 * Un punto a metà arco viene gestito senza nodi virtuali: la ricerca parte (o arriva) da entrambe
 * le torri dell'arco con il costo del tratto parziale, e il caso "stesso arco" è valutato a parte.
 */
class Router(
    private val graph: BaseGraph,
    private val index: LocationIndex,
    private val weighting: Weighting,
    private val filter: EdgeFilter = EdgeFilter.ALL,
    /** Se presente, la ricerca è edge-based e rispetta divieti di svolta e inversioni a U. */
    private val turnCosts: TurnCostProvider? = null,
    /** Se presente, la ricerca usa la Contraction Hierarchy (ignora filtri e costi di svolta, come la modalità "static" di ORS). */
    private val ch: CHGraph? = null,
    /** Se presente (e [ch] è assente), la ricerca usa il Core: CH fuori dal core, filtri e costi di svolta dentro. */
    private val core: CHGraph? = null,
    /** Landmark del core: la fase 2 diventa un A* bidirezionale (core-ALT). */
    private val landmarks: it.navmaster.engine.ch.CoreLandmarks? = null,
    private val maxVisitedNodes: Int = Int.MAX_VALUE,
    /** The times of the path (normally the weighting's; with maximumSpeedTimeOnly the limited speed). */
    private val timeWeighting: Weighting = weighting,
    /** The quick search to try first (see RoutingGraph.router: avoid_features), and what its path must pass. */
    private val quick: Router? = null,
    private val quickAccepts: EdgeFilter? = null,
    /** Il peso ha le penalità di una variante (`RoutingGraph.router(options, penalties)`): i suoi tratti non vanno in cache. */
    val penalized: Boolean = false,
) {
    /** Quale algoritmo verrà usato: utile per diagnostica e test. */
    /** The phases of the last core search (diagnostics). */
    var lastStats = ""; private set

    /**
     * L'annullamento delle ricerche di questo router (e della sua ricerca rapida): ognuna lancia
     * [SearchCancelledException] alla prima verifica dopo l'annullamento. Un router serve una richiesta sola.
     */
    var cancel: CancelToken = CancelToken.NEVER
        set(v) { field = v; quick?.cancel = v }

    /**
     * La ricerca che ha deciso l'ultimo [route] (diagnostica): `rapida <algoritmo>` quando il percorso
     * della ricerca rapida è stato preso, altrimenti [algorithm]. [lastSearch]: le sue fasi, con quelle
     * della rapida scartata (il suo percorso usava una strada da evitare) quando c'è stata.
     */
    var lastAlgorithm = ""; private set
    var lastSearch = ""; private set

    /** Vero se il router prova prima una ricerca rapida senza `avoid_features` (core ridotto). */
    val hasQuick: Boolean get() = quick != null && quickAccepts != null

    /**
     * Vero se il peso di [edge] entra nelle ricerche di questo router così com'è al momento della
     * richiesta, quindi una penalità su di esso è esatta: con la ricerca piena sempre; col core solo
     * gli archi con entrambi i nodi nel core (mai dentro uno shortcut); con la CH mai. Con la
     * ricerca rapida vale la sua regola (la piena è esatta ovunque). Due letture di livello per arco.
     */
    fun isCoreExposed(edge: Int): Boolean {
        if (quick != null && quickAccepts != null) return quick.isCoreExposed(edge)
        if (ch != null) return false
        val c = core ?: return true
        val n = graph.nodeCount
        return c.storage.level(graph.nodeA(edge)) >= n && c.storage.level(graph.nodeB(edge)) >= n
    }

    val algorithm: String get() = when {
        ch != null -> "ch"
        core != null -> (if (landmarks != null) "core_alt" else "core") + (if (turnCosts != null) "_edge_based" else "")
        turnCosts != null -> "dijkstra_edge_based"
        else -> "dijkstra"
    }
    private val it = graph.createEdgeIterator()

    /**
     * L'aggancio di una coordinata, come il `DefaultSnapFilter` di ORS: solo archi che il profilo può
     * percorrere in almeno un verso e che non stanno in una piccola rete isolata (ORS
     * `min_network_size`: 200), cioè da cui si raggiungono e da cui sono raggiungibili almeno
     * [MIN_NETWORK_SIZE] nodi. Altrimenti un punto in una zona pedonale o su un tratto staccato
     * dal resto delle strade non avrebbe nessun percorso.
     *
     * [strictTolerance]: NavMaster `start_heading: "strict"` (solo per la partenza): la strada nella
     * direzione [heading] si cerca entro [STRICT_HEADING_SNAP_DISTANCE] m (o il raggio chiesto, se
     * minore) con questa tolleranza in gradi, invece dei 20 m / 30° di ORS; NaN = come ORS.
     */
    fun snap(lat: Double, lon: Double, maxDistance: Double, pointIndex: Int, checkNetwork: Boolean = true, heading: Double = Double.NaN,
             strictTolerance: Double = Double.NaN): Snap {
        val excluded = HashSet<Int>()
        val snapFilter = EdgeFilter { e ->
            e.edge !in excluded && filter.accept(e) && (weighting.edgeWeight(e, false).isFinite() || weighting.edgeWeight(e, true).isFinite())
        }
        // GraphHopper `HeadingEdgeFilter` (ORS bearings): first a road within 20 m that goes the
        // given way (30°) in a direction the vehicle may drive; else the nearest road, as without
        // (a lorry on the motorway: its own carriageway, not the opposite one a few metres nearer)
        if (!heading.isNaN()) {
            val strict = !strictTolerance.isNaN()
            val near = minOf(maxDistance, if (strict) STRICT_HEADING_SNAP_DISTANCE else HEADING_SNAP_DISTANCE)
            val tolerance = if (strict) strictTolerance else HEADING_SNAP_TOLERANCE
            val withHeading = EdgeFilter { e -> snapFilter.accept(e) && headingMatches(e, lat, lon, heading, near, tolerance) }
            for (attempt in 0 until 4) {
                val s = index.findClosest(lat, lon, withHeading, maxDistance = near)
                if (!s.isValid || s.distance > near) break
                if (!checkNetwork) return s
                val small = smallNetwork(s.edge) ?: return s
                excluded.addAll(small)
            }
        }
        // le piccole reti isolate scartate prima di arrendersi: 8 entro i 400 m di ORS; con un raggio
        // largo (una tappa in un centro chiuso ai camion: entro 5 km tratti con hgv=delivery chiusi ai
        // due capi, piazzali, strade con maxweight in uscita) possono essere di più
        val attempts = if (maxDistance > WIDE_SNAP_RADIUS) WIDE_SNAP_ATTEMPTS else SNAP_ATTEMPTS
        for (attempt in 0 until attempts) {
            val s = index.findClosest(lat, lon, snapFilter, maxDistance = maxDistance)
            if (!s.isValid || s.distance > maxDistance) break
            if (!checkNetwork) return s
            val small = smallNetwork(s.edge) ?: return s
            excluded.addAll(small)
        }
        throw PointNotFoundException("Nessuna strada percorribile entro %.0f m dal punto %d (%.6f, %.6f)".format(maxDistance, pointIndex, lon, lat), pointIndex)
    }

    /** L'arco, vicino al punto (entro [near] m: 20 come ORS), va nella direzione [heading] (entro [tolerance] gradi: 30) in un verso percorribile. */
    private fun headingMatches(e: it.navmaster.engine.storage.BaseGraph.EdgeIterator, lat: Double, lon: Double, heading: Double,
                               near: Double, tolerance: Double): Boolean {
        val g = graph.fetchWayGeometry(e.edge, false, FetchMode.ALL)
        val k = Math.cos(Math.toRadians(lat))
        var best = near
        var bearing = Double.NaN
        for (i in 0 until g.size - 1) {
            val ax = (g.lon(i) - lon) * k * DistanceCalc.METERS_PER_DEGREE; val ay = (g.lat(i) - lat) * DistanceCalc.METERS_PER_DEGREE
            val bx = (g.lon(i + 1) - lon) * k * DistanceCalc.METERS_PER_DEGREE; val by = (g.lat(i + 1) - lat) * DistanceCalc.METERS_PER_DEGREE
            val dx = bx - ax; val dy = by - ay
            val l2 = dx * dx + dy * dy
            val t = if (l2 > 0) (-(ax * dx + ay * dy) / l2).coerceIn(0.0, 1.0) else 0.0
            val d = Math.hypot(ax + dx * t, ay + dy * t)
            if (d < best) { best = d; bearing = DistanceCalc.bearing(g.lat(i), g.lon(i), g.lat(i + 1), g.lon(i + 1)) }
        }
        if (bearing.isNaN()) return false
        // il verso A→B dell'arco rispetto all'iteratore
        val aToB = e.baseNode == graph.nodeA(e.edge)
        val forwardOk = weighting.edgeWeight(e, !aToB).isFinite()
        val backwardOk = weighting.edgeWeight(e, aToB).isFinite()
        return (angle(bearing, heading) < tolerance && forwardOk) || (angle((bearing + 180.0) % 360.0, heading) < tolerance && backwardOk)
    }

    /** Gli archi della piccola rete isolata di [edge], o null quando l'arco è nella rete principale. */
    private fun smallNetwork(edge: Int): Set<Int>? {
        val fwd = explore(edge, forward = true)
        if (fwd != null) return fwd
        return explore(edge, forward = false)
    }

    /**
     * Gli archi raggiunti da [edge] (o che lo raggiungono), o null appena si superano [MIN_NETWORK_SIZE]
     * nodi. Si parte dai capi nel verso in cui l'arco si percorre: in avanti dal capo d'arrivo, all'indietro
     * da quello di partenza (come i sottografi per arco di GraphHopper). Un'autostrada che entra
     * nell'estratto dal bordo si percorre ma non vi si arriva: il suo capo a monte non è raggiunto da
     * nessuno, e un punto agganciato lì non avrebbe percorso.
     */
    private fun explore(edge: Int, forward: Boolean): Set<Int>? {
        val e = graph.createEdgeIterator()
        val visited = HashSet<Int>()
        val edges = HashSet<Int>().also { it += edge }
        val queue = ArrayDeque<Int>()
        it.setEdge(edge, graph.nodeA(edge))
        val ab = weighting.edgeWeight(it, false).isFinite(); val ba = weighting.edgeWeight(it, true).isFinite()
        val starts = ArrayList<Int>(2)
        if (ab) starts += if (forward) graph.nodeB(edge) else graph.nodeA(edge)
        if (ba) starts += if (forward) graph.nodeA(edge) else graph.nodeB(edge)
        if (starts.isEmpty()) { starts += graph.nodeA(edge); starts += graph.nodeB(edge) }
        for (n in starts) if (visited.add(n)) queue.addLast(n)
        while (queue.isNotEmpty()) {
            val n = queue.removeFirst()
            e.setBaseNode(n)
            while (e.next()) {
                if (!filter.accept(e)) continue
                // avanti: da n verso il nodo adiacente; indietro: dal nodo adiacente verso n
                if (weighting.edgeWeight(e, !forward).isInfinite()) continue
                edges += e.edge
                if (visited.add(e.adjNode)) {
                    // in un grafo piccolo (prove) la rete principale è quella con almeno metà dei nodi
                    if (visited.size >= minOf(MIN_NETWORK_SIZE, maxOf(2, graph.nodeCount / 2))) return null
                    queue.addLast(e.adjNode)
                }
            }
        }
        return edges
    }

    companion object {
        /** La geometria (vuota, condivisa: nessuno la modifica) degli archi interni di un percorso leggero. */
        private val NO_GEOMETRY = PointList(0)
        /** ORS `min_network_size`. */
        const val MIN_NETWORK_SIZE = 200
        /** GraphHopper `heading_penalty` (ORS `DEFAULT_HEADING_PENALTY`): 300 s. */
        const val HEADING_PENALTY = 300.0
        /** Oltre questa differenza (gradi) un tratto non va nella direzione chiesta (GraphHopper: 100°). */
        const val HEADING_TOLERANCE = 100.0
        /** GraphHopper `HeadingEdgeFilter`: entro 30° e 20 m. */
        const val HEADING_SNAP_TOLERANCE = 30.0
        const val HEADING_SNAP_DISTANCE = 20.0
        /**
         * NavMaster `start_heading: "strict"` (il ricalcolo del camion uscito dal percorso): partire
         * nel verso opposto alla direzione di marcia costa un'ora invece dei 300 s di ORS. Resta una
         * penalità, non un divieto: da un vicolo cieco si torna indietro.
         */
        const val STRICT_HEADING_PENALTY = 3600.0
        /** `start_heading: "strict"`: la strada nella direzione di marcia si cerca entro 40 m (ORS: 20). */
        const val STRICT_HEADING_SNAP_DISTANCE = 40.0
        /** `start_heading: "strict"`: la tolleranza dell'aggancio quando `bearings` non dà la sua (ORS: 30°, fissa). */
        const val STRICT_HEADING_SNAP_TOLERANCE = 45.0
        /** `start_heading: "strict"`: gli stati al più della ricerca in avanti che ripara una partenza all'indietro ([repairForward]). */
        const val REPAIR_MAX_SETTLED = 30_000
        /** Piccole reti isolate scartate in un aggancio entro i 400 m di ORS ([WIDE_SNAP_RADIUS]) e oltre. */
        const val SNAP_ATTEMPTS = 8
        const val WIDE_SNAP_ATTEMPTS = 24
        const val WIDE_SNAP_RADIUS = 400.0
    }

    /**
     * Percorso fra due punti agganciati. [arrival]: con `continue_straight`, l'arco (e verso) con cui
     * il tratto precedente è arrivato in [from]: il nuovo tratto riparte nello stesso verso, senza
     * invertire sull'arco. Per un aggancio esatto su una torre l'arco d'arrivo è già alle spalle e
     * nessuna parte viene esclusa.
     */
    /**
     * [maxWeight]: only a path lighter than this (none found otherwise): a search that cannot beat
     * a known path stops there instead of exploring all it can reach. [exact] false: the quick
     * search's path is taken even when it uses a road to avoid (an estimate, for choosing).
     * [light]: gli archi interni senza geometria né nome (un candidato da valutare; [materialize]
     * li completa). [relaxRetry] false: con `continue_straight` senza percorso nel verso d'arrivo
     * nessun secondo tentativo col verso opposto penalizzato (i candidati delle varianti).
     *
     * [strictStart]: NavMaster `start_heading: "strict"` (solo il primo tratto di una richiesta, con
     * [fromHeading]): partire contro la direzione di marcia costa [STRICT_HEADING_PENALTY] invece di
     * [HEADING_PENALTY], anche quando [from] è una torre (lì ORS ignora la direzione: qui la ricerca
     * parte lungo gli archi della torre, penalizzati quelli che vanno contro, vedi [towerStart]).
     * Falso: esattamente ORS. [toHeading] resta sempre come ORS.
     */
    fun route(from: Snap, to: Snap, arrival: PathEdge? = null, fromHeading: Double = Double.NaN, toHeading: Double = Double.NaN,
              maxWeight: Double = Double.POSITIVE_INFINITY, exact: Boolean = true, relaxDirection: Boolean = false,
              light: Boolean = false, relaxRetry: Boolean = true, strictStart: Boolean = false): RoutePath {
        var discarded: String? = null
        if (quick != null && quickAccepts != null) {
            val p = try { quick.route(from, to, arrival, fromHeading, toHeading, maxWeight, relaxDirection = relaxDirection, light = light, relaxRetry = relaxRetry, strictStart = strictStart) } catch (e: RouteNotFoundException) { null }
            lastAlgorithm = "rapida ${quick.algorithm}"; lastSearch = quick.lastSearch
            if (p != null && (!exact || p.edges.all { e -> it.setEdge(e.edge, e.baseNode); quickAccepts.accept(it) })) return p
            // no path even without the filter (or none under the limit): none with it either
            if (p == null) throw RouteNotFoundException("Nessun percorso trovato fra i punti richiesti")
            discarded = "rapida ${quick.algorithm} scartata: ${quick.lastSearch}"
        }
        val strict = strictStart && !fromHeading.isNaN()
        val startPenalty = if (strict) STRICT_HEADING_PENALTY else HEADING_PENALTY
        // start_heading strict su una torre: si parte lungo i suoi archi, quelli contro la direzione penalizzati
        // (non quando anche l'arrivo è quella torre: il percorso vuoto)
        val towerParts = if (strict && from.position == SnapPosition.TOWER && !(to.position == SnapPosition.TOWER && to.closestNode == from.closestNode))
            towerStart(from, fromHeading) else emptyList()
        var fromParts = towerParts.ifEmpty { splitEdge(from, asTarget = false).map { penalised(it, from, fromHeading, asTarget = false, startPenalty) } }
        val toParts = splitEdge(to, asTarget = true).map { penalised(it, to, toHeading, asTarget = true, HEADING_PENALTY) }
        var best: RoutePath? = null
        // continue_straight: si riparte nel verso d'arrivo; se così non c'è percorso (un vicolo cieco),
        // [relaxDirection]: il verso opposto paga la penalità di direzione (300 s), come il pass_through
        // di GraphHopper, invece di «nessun percorso»
        val keepDirection = arrival != null && from.position != SnapPosition.TOWER && arrival.edge == from.edge
        if (keepDirection && !relaxDirection) {
            val same = fromParts.filter { part -> part.reverse == arrival!!.reverse }
            if (same.isNotEmpty()) fromParts = same
        } else if (keepDirection) fromParts = fromParts.map { part ->
            if (part.reverse == arrival!!.reverse) part else EdgePart(part.node, part.weight + HEADING_PENALTY, part.distance, part.millis, part.geometry, part.edge, part.reverse, part.snapEdge)
        }

        // caso speciale: stesso arco, tratto diretto fra i due punti
        if (towerParts.isNotEmpty()) {
            // dalla torre direttamente al punto d'arrivo su uno dei suoi archi
            if (to.position != SnapPosition.TOWER) best = towerDirect(from, to, fromHeading, toHeading)
        } else if (from.edge == to.edge && from.position != SnapPosition.TOWER || (from.edge == to.edge && to.position != SnapPosition.TOWER)) {
            best = sameEdgeRoute(from, to)
            // la direzione chiesta (ORS bearings) vale anche per il tratto diretto sullo stesso arco
            if (best != null && best.edges.isNotEmpty() && (!fromHeading.isNaN() || !toHeading.isNaN())) {
                val dir = travelBearing(from, !best.edges[0].reverse)
                val fromBad = !fromHeading.isNaN() && angle(dir, fromHeading) > HEADING_TOLERANCE
                val toBad = !toHeading.isNaN() && angle(dir, toHeading) > HEADING_TOLERANCE
                // una penalità sola, come ORS; quella forte se è la partenza ad andare contro (strict)
                val penalty = if (fromBad) startPenalty else if (toBad) HEADING_PENALTY else 0.0
                if (penalty > 0.0) best = RoutePath(best.edges, best.distance, best.millis, best.weight + penalty)
            }
            // continue_straight: il tratto diretto nel verso opposto a quello d'arrivo non vale (o paga la penalità)
            if (keepDirection && best != null && best.edges.isNotEmpty() && best.edges[0].reverse != arrival!!.reverse)
                best = if (relaxDirection) RoutePath(best.edges, best.distance, best.millis, best.weight + HEADING_PENALTY) else null
        }

        // strict col core: niente inversioni nemmeno negli shortcut della fase 1 (vedi CoreDijkstra.phase1NoUturns);
        // se così nessun percorso, la ricerca di sempre
        var found = search(fromParts, toParts, maxWeight, noUturns = strict)
        if (found == null && best == null && strict && core != null) found = search(fromParts, toParts, maxWeight)
        // dagli archi della torre nessun percorso (solo vicoli ciechi senza inversione): come ORS, dalla torre
        if (found == null && best == null && towerParts.isNotEmpty()) {
            fromParts = splitEdge(from, asTarget = false)
            found = search(fromParts, toParts, maxWeight)
        }
        val sp = found
        lastAlgorithm = algorithm; lastSearch = if (discarded != null) "$lastStats; $discarded" else lastStats
        if (sp != null) {
            val startPart = fromParts.first { it.node == sp.startNode }
            val endPart = toParts.first { it.node == sp.endNode }
            val candidate = assemble(sp, startPart, endPart, light)
            if (best == null || candidate.weight < best.weight) best = candidate
            // strict edge-based: si parte contro la direzione (penalità pagata), ma magari in avanti si torna sul
            // percorso con un giro che ripassa da un nodo (dopo una rotatoria, attorno a un isolato), che il core non
            // rappresenta: la riparazione locale lo cerca. Parti nuove: [assemble] gira sul posto le loro geometrie
            if (strict && turnCosts != null && startPart.penalised && best === candidate) {
                val freshFrom = if (towerParts.isNotEmpty()) towerStart(from, fromHeading) else splitEdge(from, asTarget = false).map { penalised(it, from, fromHeading, asTarget = false, startPenalty) }
                val freshEnd = splitEdge(to, asTarget = true).map { penalised(it, to, toHeading, asTarget = true, HEADING_PENALTY) }.first { it.node == endPart.node }
                repairForward(sp, startPart.weight, freshFrom.filter { !it.penalised }, freshEnd, light)?.let { if (it.weight < candidate.weight) best = it }
            }
        }
        if (best == null && keepDirection && !relaxDirection && relaxRetry) return route(from, to, arrival, fromHeading, toHeading, maxWeight, exact, relaxDirection = true, light = light, strictStart = strictStart)
        return best ?: throw RouteNotFoundException("Nessun percorso trovato fra i punti richiesti")
    }

    /**
     * I pesi fra [root] e ciascuno di [others] trovati insieme (vedi [CoreManyToOne]):
     * dagli altri alla radice quando [rootIsTarget], altrimenti dalla radice agli altri. Gli stessi
     * pesi di [route] (con la ricerca rapida quando c'è, come `route(exact = false)`); null quando
     * questo router non cerca sul core.
     */
    fun manyToOne(root: Snap, others: List<Snap>, rootIsTarget: Boolean): CoreManyToOne? = manyToOne(listOf(root to 0.0), others, rootIsTarget)

    /**
     * Vero se i pesi di [manyToOne] sono quelli esatti di [route] (stessi pesi, filtri e svolte); falso
     * quando passano dalla ricerca rapida senza `avoid_features` (core ridotto): allora sono solo limiti inferiori.
     */
    val searchesExact: Boolean get() = quick == null || quickAccepts == null

    /**
     * Come [manyToOne] con più radici, ognuna con un peso di partenza: per ogni altro punto il minimo
     * fra le radici del peso di partenza più quello del percorso (una radice con peso infinito non conta).
     */
    fun manyToOne(roots: List<Pair<Snap, Double>>, others: List<Snap>, rootIsTarget: Boolean): CoreManyToOne? {
        if (quick != null && quickAccepts != null) return quick.manyToOne(roots, others, rootIsTarget)
        val c = core ?: return null
        val m = CoreManyToOne(c, weighting, filter, turnCosts, landmarks, rootIsTarget, others.size, cancel)
        val live = roots.filter { it.second.isFinite() }
        for ((root, offset) in live) for (p in splitEdge(root, asTarget = rootIsTarget)) m.addRoot(p.node, p.weight + offset, p.snapEdge)
        for ((i, s) in others.withIndex()) {
            // sullo stesso arco di una radice vale anche il tratto diretto (come in route)
            for ((root, offset) in live) if (s.edge == root.edge && (s.position != SnapPosition.TOWER || root.position != SnapPosition.TOWER)) {
                (if (rootIsTarget) sameEdgeRoute(s, root) else sameEdgeRoute(root, s))?.let { m.addDirect(i, it.weight + offset) }
            }
            for (p in splitEdge(s, asTarget = !rootIsTarget)) m.addOther(i, p.node, p.weight, p.snapEdge)
        }
        m.prepare()
        return m
    }

    /**
     * La ricerca fra i capi dati (coi pesi dei tratti parziali) con l'algoritmo del router. Le
     * ricerche edge-based ricevono anche l'arco agganciato: la prima svolta (dal tratto agganciato
     * al primo arco) e l'ultima (dall'ultimo arco al tratto agganciato) rispettano divieti e
     * inversioni, come il tratto virtuale di GraphHopper (`QueryGraphWeighting.calcTurnWeight`).
     * [noUturns]: col core, `CoreDijkstra.phase1NoUturns` (solo `start_heading: "strict"`).
     */
    private fun search(sources: List<EdgePart>, targets: List<EdgePart>, maxWeight: Double, noUturns: Boolean = false): SearchPath? = if (ch != null) {
        val algo = DijkstraBidirectionCH(ch, weighting, cancel = cancel)
        if (maxWeight.isFinite()) algo.bestWeight = maxWeight
        for (p in sources) algo.addSource(p.node, p.weight)
        for (p in targets) algo.addTarget(p.node, p.weight)
        val found = algo.run()
        lastStats = "${algo.visitedNodes} nodi"
        if (found) algo.extractPath() else null
    } else if (core != null) {
        val algo = CoreDijkstra(core, weighting, filter, turnCosts, landmarks, cancel, phase1NoUturns = noUturns)
        if (maxWeight.isFinite()) algo.bestWeight = maxWeight
        for (p in sources) algo.addSource(p.node, p.weight, p.snapEdge)
        for (p in targets) algo.addTarget(p.node, p.weight, p.snapEdge)
        val found = algo.run()
        lastStats = algo.stats
        if (found) algo.extractPath() else null
    } else if (turnCosts != null) {
        val algo = EdgeBasedBidirectionalDijkstra(graph, weighting, turnCosts, filter, maxVisitedNodes, cancel = cancel)
        if (maxWeight.isFinite()) algo.bestWeight = maxWeight
        for (p in sources) algo.addSource(p.node, p.weight, p.snapEdge)
        for (p in targets) algo.addTarget(p.node, p.weight, p.snapEdge)
        val found = algo.run()
        lastStats = "${algo.visitedNodes} nodi"
        if (found) algo.extractPath() else null
    } else {
        val algo = BidirectionalDijkstra(graph, weighting, filter, maxVisitedNodes, cancel = cancel)
        if (maxWeight.isFinite()) algo.bestWeight = maxWeight
        for (p in sources) algo.addSource(p.node, p.weight)
        for (p in targets) algo.addTarget(p.node, p.weight)
        val found = algo.run()
        lastStats = "${algo.visitedNodes} nodi"
        if (found) algo.extractPath() else null
    }

    /**
     * Il percorso migliore e fino a [targetCount] − 1 alternative (metodo dei plateau, vedi
     * [AlternativeRoutes]) con la ricerca bidirezionale node-based piena, come la modalità
     * flessibile di ORS: niente CH, costi di svolta non considerati.
     */
    fun alternatives(from: Snap, to: Snap, targetCount: Int, weightFactor: Double, shareFactor: Double): List<RoutePath> {
        // il percorso migliore con l'algoritmo normale (divieti di svolta compresi)
        val best = route(from, to)
        val out = ArrayList<RoutePath>().also { it += best }
        if (targetCount <= 1) return out
        val fromParts = splitEdge(from, asTarget = false)
        val toParts = splitEdge(to, asTarget = true)
        // le alternative dalla ricerca piena (edge-based con i divieti di svolta, altrimenti node-based):
        // valgono solo se non ricalcano il percorso migliore
        val candidates = if (turnCosts != null) {
            val algo = EdgeBasedBidirectionalDijkstra(graph, weighting, turnCosts, filter, maxVisitedNodes, explorationFactor = weightFactor, cancel = cancel)
            for (p in fromParts) algo.addSource(p.node, p.weight, p.snapEdge)
            for (p in toParts) algo.addTarget(p.node, p.weight, p.snapEdge)
            EdgeBasedAlternatives(algo, targetCount + 2, weightFactor, shareFactor).run()
        } else {
            val algo = BidirectionalDijkstra(graph, weighting, filter, maxVisitedNodes, explorationFactor = weightFactor, cancel = cancel)
            for (p in fromParts) algo.addSource(p.node, p.weight)
            for (p in toParts) algo.addTarget(p.node, p.weight)
            AlternativeRoutes(algo, targetCount + 2, weightFactor, shareFactor).run()
        }
        val bestEdges = best.edges.map { it.edge }.toHashSet()
        for (sp in candidates) {
            if (out.size >= targetCount) break
            val startPart = fromParts.firstOrNull { it.node == sp.startNode } ?: continue
            val endPart = toParts.firstOrNull { it.node == sp.endNode } ?: continue
            val path = assemble(sp, startPart, endPart)
            if (!isLegal(path)) continue
            if (path.weight > best.weight * weightFactor) continue
            var shared = 0.0
            for (e in path.edges) if (e.edge in bestEdges) shared += e.distance
            if (shared > shareFactor * path.distance) continue
            if (out.drop(1).any { o -> val oe = o.edges.map { it.edge }.toHashSet(); path.edges.sumOf { e -> if (e.edge in oe) e.distance else 0.0 } > shareFactor * path.distance }) continue
            out += path
        }
        return out
    }

    /**
     * Vero se ogni svolta del percorso è consentita (con i costi di svolta del profilo; sempre vero
     * senza), anche fra i tratti agganciati e la loro torre. Due archi uguali di seguito sono
     * un'inversione a U sulla torre: vietata, salvo il profilo non la permetta.
     */
    fun isLegal(path: RoutePath): Boolean {
        val tc = turnCosts ?: return true
        for (i in 1 until path.edges.size) {
            val prev = path.edges[i - 1]; val cur = path.edges[i]
            if (tc.turnWeight(prev.edge, prev.adjNode, cur.edge).isInfinite()) return false
        }
        return true
    }

    /**
     * ORS `bearings` (GraphHopper `heading`): un tratto iniziale che parte (o finale che arriva) in
     * una direzione diversa di oltre [HEADING_TOLERANCE] gradi da quella chiesta costa
     * [HEADING_PENALTY] in più (`heading_penalty`, 300 s): si parte nel verso del mezzo, salvo non
     * ci sia altra via. [penalty]: [STRICT_HEADING_PENALTY] per la partenza con `start_heading: "strict"`.
     */
    private fun penalised(p: EdgePart, s: Snap, heading: Double, asTarget: Boolean, penalty: Double): EdgePart {
        if (heading.isNaN() || s.position == SnapPosition.TOWER) return p
        // la direzione di marcia sul tratto: verso B (A→B) se la torre è B, verso A altrimenti; un
        // arrivo percorre il tratto dalla torre verso il punto (il verso opposto)
        val towardB = (p.node == graph.nodeB(s.edge)) != asTarget
        val dir = travelBearing(s, towardB)
        return if (angle(dir, heading) > HEADING_TOLERANCE) EdgePart(p.node, p.weight + penalty, p.distance, p.millis, p.geometry, p.edge, p.reverse, p.snapEdge, penalised = true) else p
    }

    /**
     * `start_heading: "strict"` con la partenza [from] esattamente su una torre: le parti di partenza
     * sono gli archi che lasciano la torre (interi, fino al nodo all'altro capo, con l'arco come arco
     * agganciato per la prima svolta), quelli la cui direzione iniziale differisce da [heading] di
     * oltre [HEADING_TOLERANCE] gradi con [STRICT_HEADING_PENALTY] in più. Gli archi che il mezzo non
     * può percorrere dalla torre (o che il filtro del router esclude, come fa la ricerca) non ci sono;
     * per nodo d'arrivo il più leggero. Vuota se nessun arco esce: allora si parte dalla torre come ORS.
     */
    private fun towerStart(from: Snap, heading: Double): List<EdgePart> {
        val t = from.closestNode
        val e = graph.createEdgeIterator().setBaseNode(t)
        val byNode = LinkedHashMap<Int, EdgePart>()
        while (e.next()) {
            if (!filter.accept(e)) continue
            val w = weighting.edgeWeight(e, false)
            if (w.isInfinite()) continue
            val pen = if (angle(leavingBearing(e.fetchWayGeometry(FetchMode.ALL)), heading) > HEADING_TOLERANCE) STRICT_HEADING_PENALTY else 0.0
            // la geometria A→B: [assemble] la gira quando la parte va verso A (reverse)
            val part = EdgePart(e.adjNode, w + pen, e.distance, timeWeighting.edgeMillis(e, false), graph.fetchWayGeometry(e.edge, reverse = false, FetchMode.ALL), e.edge, e.reverse, e.edge, penalised = pen > 0.0)
            val old = byNode[part.node]
            if (old == null || part.weight < old.weight) byNode[part.node] = part
        }
        return byNode.values.toList()
    }

    /** La direzione (gradi) con cui si lascia il primo punto di [geo]: verso il primo punto ad almeno 5 m (un primo segmento cortissimo non conta). */
    private fun leavingBearing(geo: PointList): Double {
        if (geo.size < 2) return 0.0
        var j = 1
        while (j < geo.size - 1 && DistanceCalc.haversine(geo.lat(0), geo.lon(0), geo.lat(j), geo.lon(j)) < 5.0) j++
        return DistanceCalc.bearing(geo.lat(0), geo.lon(0), geo.lat(j), geo.lon(j))
    }

    /**
     * `start_heading: "strict"` dalla torre [from] al punto [to] a metà di un arco della torre: il
     * tratto diretto su quell'arco (null se l'arco non tocca la torre o non si percorre in quel verso),
     * con [STRICT_HEADING_PENALTY] se parte contro [fromHeading] (altrimenti, come ORS, [HEADING_PENALTY]
     * se va contro [toHeading]).
     */
    private fun towerDirect(from: Snap, to: Snap, fromHeading: Double, toHeading: Double): RoutePath? {
        val t = from.closestNode
        val a = graph.nodeA(to.edge); val b = graph.nodeB(to.edge)
        if (t != a && t != b) return null
        val size = graph.fetchWayGeometry(to.edge, reverse = false, FetchMode.ALL).size
        // la torre come aggancio sull'arco di [to]: sul primo segmento da A, sull'ultimo da B
        val s = Snap(from.queryLat, from.queryLon).also {
            it.edge = to.edge; it.closestNode = t; it.position = SnapPosition.TOWER
            it.wayIndex = if (t == a) 0 else maxOf(0, size - 2)
            it.snappedLat = graph.lat(t); it.snappedLon = graph.lon(t); it.distance = from.distance
        }
        val p = sameEdgeRoute(s, to) ?: return null
        if (p.edges.isEmpty()) return p
        val dir = leavingBearing(p.edges[0].geometry)
        val penalty = if (angle(dir, fromHeading) > HEADING_TOLERANCE) STRICT_HEADING_PENALTY
            else if (!toHeading.isNaN() && angle(dir, toHeading) > HEADING_TOLERANCE) HEADING_PENALTY else 0.0
        return if (penalty > 0.0) RoutePath(p.edges, p.distance, p.millis, p.weight + penalty) else p
    }

    /** Uno stato di [repairForward]: l'arco con cui si arriva in [node] (chiave d'arco e verso), il peso, da dove. */
    private class RepairLabel(val key: Int, val node: Int, val edge: Int, val weight: Double, val parent: RepairLabel?, val part: EdgePart?)

    /**
     * `start_heading: "strict"` con la ricerca edge-based (inversioni vietate): il percorso trovato
     * ([sp], con la parte di partenza di peso [startWeight] penalizzata e quella d'arrivo [end]) parte
     * contro la direzione. Una ricerca in avanti, dalle parti nella direzione di marcia [forward], con
     * le svolte della ricerca, cerca di rientrare in un nodo del percorso entro la sua prima ora (pesi,
     * [STRICT_HEADING_PENALTY]) e di proseguire da lì. Trova i giri che ripassano da un nodo (fino alla
     * rotatoria più avanti e indietro, attorno a un isolato fino alla strada di partenza) che il core
     * non rappresenta (fuori dal core la CH è node-based). Il percorso così, o null se non ce n'è uno
     * più leggero; al più [REPAIR_MAX_SETTLED] stati.
     */
    private fun repairForward(sp: SearchPath, startWeight: Double, forward: List<EdgePart>, end: EdgePart, light: Boolean): RoutePath? {
        val tc = turnCosts ?: return null
        if (forward.isEmpty()) return null
        val n = sp.edges.size
        val e = graph.createEdgeIterator()
        // il peso del percorso fino al suo nodo k (parte di partenza compresa) e in tutto
        val cum = DoubleArray(n + 1); cum[0] = startWeight
        for (i in 0 until n) { e.setEdge(sp.edges[i], sp.nodes[i]); cum[i + 1] = cum[i] + weighting.edgeWeight(e, false) }
        val total = cum[n] + end.weight
        // dove si può rientrare: i nodi del percorso nella sua prima ora
        val at = HashMap<Int, Int>()
        var kMax = 0
        for (k in 0..n) { if (cum[k] - startWeight > STRICT_HEADING_PENALTY) break; at.putIfAbsent(sp.nodes[k], k); kMax = k }
        val minRest = total - cum[kMax]
        fun key(edge: Int, node: Int) = (edge shl 1) or (if (node == graph.nodeB(edge)) 0 else 1)
        val heap = java.util.PriorityQueue<RepairLabel>(compareBy { it.weight })
        val bestAt = HashMap<Int, Double>()
        val settled = HashSet<Int>()
        for (p in forward) if (p.snapEdge >= 0) heap.add(RepairLabel(key(p.snapEdge, p.node), p.node, p.snapEdge, p.weight, null, p))
        var best = total; var bestLabel: RepairLabel? = null; var bestK = -1
        var count = 0
        while (heap.isNotEmpty()) {
            val l = heap.poll()
            // nessun rientro può più battere il migliore
            if (l.weight + minRest >= best || count >= REPAIR_MAX_SETTLED) break
            if (!settled.add(l.key)) continue
            if ((++count and 255) == 0) cancel.check()
            at[l.node]?.let { k ->
                val next = if (k < n) sp.edges[k] else end.snapEdge
                if ((next < 0 || tc.turnWeight(l.edge, l.node, next).isFinite()) && l.weight + total - cum[k] < best - 1e-9) {
                    best = l.weight + total - cum[k]; bestLabel = l; bestK = k
                }
            }
            e.setBaseNode(l.node)
            while (e.next()) {
                if (!filter.accept(e)) continue
                val w = weighting.edgeWeight(e, false)
                if (w.isInfinite() || tc.turnWeight(l.edge, l.node, e.edge).isInfinite()) continue
                val k2 = key(e.edge, e.adjNode)
                if (k2 in settled) continue
                val nw = l.weight + w
                if (nw >= (bestAt[k2] ?: Double.POSITIVE_INFINITY)) continue
                bestAt[k2] = nw
                heap.add(RepairLabel(k2, e.adjNode, e.edge, nw, l, null))
            }
        }
        val found = bestLabel ?: return null
        // la catena dalla parte di partenza al nodo del percorso, poi il resto del percorso
        val chain = ArrayList<RepairLabel>()
        var c: RepairLabel? = found
        while (c != null) { chain += c; c = c.parent }
        chain.reverse()
        val rest = n - bestK
        val nodes = IntArray(chain.size + rest); val edges = IntArray(chain.size - 1 + rest)
        for (i in chain.indices) nodes[i] = chain[i].node
        for (i in 1 until chain.size) edges[i - 1] = chain[i].edge
        for (j in 0 until rest) { nodes[chain.size + j] = sp.nodes[bestK + 1 + j]; edges[chain.size - 1 + j] = sp.edges[bestK + j] }
        return assemble(SearchPath(nodes, edges, best), chain[0].part!!, end, light)
    }

    /** La direzione (gradi) del segmento dell'arco su cui sta [s], nel verso A→B ([towardB]) o B→A. */
    private fun travelBearing(s: Snap, towardB: Boolean): Double {
        val all = graph.fetchWayGeometry(s.edge, reverse = false, FetchMode.ALL)
        val i = s.wayIndex.coerceIn(0, maxOf(0, all.size - 2))
        if (all.size < 2) return 0.0
        val b = DistanceCalc.bearing(all.lat(i), all.lon(i), all.lat(i + 1), all.lon(i + 1))
        return if (towardB) b else (b + 180.0) % 360.0
    }

    private fun angle(a: Double, b: Double): Double = Math.abs(((a - b + 540.0) % 360.0) - 180.0)

    /**
     * Tratto parziale di un arco agganciato: dal punto agganciato alla torre [node] (o viceversa).
     * [snapEdge]: l'arco con cui il viaggio arriva alla torre (partenza) o ne riparte (arrivo), per
     * la svolta col primo o l'ultimo arco del percorso; -1 per un aggancio esatto su una torre.
     */
    private class EdgePart(val node: Int, val weight: Double, val distance: Double, val millis: Long, val geometry: PointList, val edge: Int, val reverse: Boolean, val snapEdge: Int,
                           /** Il peso ha la penalità di direzione (`bearings`) della partenza o dell'arrivo. */
                           val penalised: Boolean = false)

    /**
     * Vero se da [s] si riparte in un verso solo, qualunque sia l'arrivo: [s] è una torre, oppure
     * l'arco agganciato si percorre in un verso soltanto. Allora `continue_straight` (o
     * `pass_through`) in [s] non lega il tratto che parte da lì a quello che ci arriva.
     */
    fun directionFree(s: Snap): Boolean {
        if (s.position == SnapPosition.TOWER) return true
        it.setEdge(s.edge, graph.nodeA(s.edge))
        return weighting.edgeWeight(it, false).isFinite() != weighting.edgeWeight(it, true).isFinite()
    }

    /**
     * Quanto di [arrival] (l'ultimo arco del tratto che arriva in [from]) conta per [route] da
     * [from]: -1 se nulla (nessun arrivo, una torre, un altro arco, un verso solo: [directionFree]),
     * altrimenti il verso d'arrivo (1 = B→A). Il tratto da [from] dipende dall'arrivo solo per questo valore.
     */
    fun arrivalKey(from: Snap, arrival: PathEdge?): Int =
        if (arrival == null || from.position == SnapPosition.TOWER || arrival.edge != from.edge || directionFree(from)) -1
        else if (arrival.reverse) 1 else 0

    /**
     * Le due estremità raggiungibili da un punto agganciato. Per uno snap su torre c'è un solo
     * elemento a costo zero. Per uno snap a metà arco: verso nodeB nella direzione A→B e verso
     * nodeA nella direzione inversa, ciascuna con peso proporzionale alla frazione di arco.
     * [asTarget]: il punto è un arrivo, quindi i tratti parziali vengono percorsi verso lo snap
     * (dalla torre B in direzione B→A con il peso inverso, dalla torre A in direzione A→B): conta per
     * i sensi unici. `reverse` resta "la torre della parte è A".
     */
    private fun splitEdge(s: Snap, asTarget: Boolean = false): List<EdgePart> {
        // su una torre la ricerca parte (o arriva) senza arco: nessuna svolta da controllare
        if (s.position == SnapPosition.TOWER) return listOf(EdgePart(s.closestNode, 0.0, 0.0, 0L, PointList().also { it.add(graph.lat(s.closestNode), graph.lon(s.closestNode)) }, s.edge, false, -1))
        val a = graph.nodeA(s.edge); val b = graph.nodeB(s.edge)
        val all = graph.fetchWayGeometry(s.edge, reverse = false, FetchMode.ALL)
        val total = graph.distance(s.edge)
        // geometria A→snap e snap→B
        val toSnap = PointList(); val fromSnap = PointList()
        for (i in 0..s.wayIndex) toSnap.add(all.lat(i), all.lon(i))
        toSnap.add(s.snappedLat, s.snappedLon)
        fromSnap.add(s.snappedLat, s.snappedLon)
        for (i in s.wayIndex + 1 until all.size) fromSnap.add(all.lat(i), all.lon(i))
        val dA = length(toSnap); val dB = length(fromSnap)
        val fracA = if (total > 0) dA / total else 0.5; val fracB = if (total > 0) dB / total else 0.5
        it.setEdge(s.edge, a)
        val wFwd = weighting.edgeWeight(it, false); val wBwd = weighting.edgeWeight(it, true)
        val msFwd = timeWeighting.edgeMillis(it, false); val msBwd = timeWeighting.edgeMillis(it, true)
        val parts = ArrayList<EdgePart>(2)
        // partenza: verso B percorrendo A→B (peso diretto); arrivo: da B verso lo snap percorrendo B→A (peso inverso)
        val wToB = if (asTarget) wBwd else wFwd; val msToB = if (asTarget) msBwd else msFwd
        if (!wToB.isInfinite()) parts += EdgePart(b, wToB * fracB, dB, (msToB * fracB).toLong(), fromSnap, s.edge, false, s.edge)
        // partenza: verso A percorrendo B→A (peso inverso); arrivo: da A verso lo snap percorrendo A→B (peso diretto)
        val wToA = if (asTarget) wFwd else wBwd; val msToA = if (asTarget) msFwd else msBwd
        if (!wToA.isInfinite()) parts += EdgePart(a, wToA * fracA, dA, (msToA * fracA).toLong(), toSnap, s.edge, true, s.edge)
        if (parts.isEmpty()) {
            // arco non percorribile in nessuna direzione per questo peso: la ricerca parte comunque dalle
            // torri a costo zero, come da una torre (senza svolta dall'arco, che il mezzo non percorre)
            parts += EdgePart(a, 0.0, dA, 0L, toSnap, s.edge, true, -1)
            parts += EdgePart(b, 0.0, dB, 0L, fromSnap, s.edge, false, -1)
        }
        return parts
    }

    private fun length(pl: PointList): Double {
        var d = 0.0
        for (i in 1 until pl.size) d += DistanceCalc.haversine(pl.lat(i - 1), pl.lon(i - 1), pl.lat(i), pl.lon(i))
        return d
    }

    private fun sameEdgeRoute(from: Snap, to: Snap): RoutePath? {
        val all = graph.fetchWayGeometry(from.edge, reverse = false, FetchMode.ALL)
        val total = graph.distance(from.edge)
        it.setEdge(from.edge, graph.nodeA(from.edge))
        // posizione lungo l'arco (indice del segmento + frazione) per decidere il verso
        val posFrom = alongPosition(all, from); val posTo = alongPosition(all, to)
        if (posFrom == posTo) return RoutePath(emptyList(), 0.0, 0L, 0.0)
        val forward = posTo > posFrom
        val w = weighting.edgeWeight(it, !forward)
        if (w.isInfinite()) return null
        val geom = PointList()
        geom.add(from.snappedLat, from.snappedLon)
        if (forward) for (i in from.wayIndex + 1..to.wayIndex) geom.add(all.lat(i), all.lon(i))
        else for (i in from.wayIndex downTo to.wayIndex + 1) geom.add(all.lat(i), all.lon(i))
        geom.add(to.snappedLat, to.snappedLon)
        val d = length(geom)
        val frac = if (total > 0) d / total else 1.0
        val ms = (timeWeighting.edgeMillis(it, !forward) * frac).toLong()
        val base = if (forward) graph.nodeA(from.edge) else graph.nodeB(from.edge)
        val adj = if (forward) graph.nodeB(from.edge) else graph.nodeA(from.edge)
        return RoutePath(listOf(PathEdge(from.edge, !forward, base, adj, geom, d, ms, w * frac, graph.name(from.edge))), d, ms, w * frac)
    }

    private fun alongPosition(all: PointList, s: Snap): Double {
        if (s.position == SnapPosition.TOWER) return if (s.closestNode == graph.nodeA(s.edge)) 0.0 else (all.size - 1).toDouble()
        val i = s.wayIndex
        if (i >= all.size - 1) return i.toDouble()
        val segLen = DistanceCalc.planeDistance(all.lat(i), all.lon(i), all.lat(i + 1), all.lon(i + 1))
        val part = DistanceCalc.planeDistance(all.lat(i), all.lon(i), s.snappedLat, s.snappedLon)
        return i + if (segLen > 0) (part / segLen).coerceIn(0.0, 1.0) else 0.0
    }

    /**
     * Il percorso [p] con la geometria e il nome degli archi interni che un percorso leggero
     * (`route(light = true)`) non ha letto; pesi, tempi e distanze restano quelli. Lo stesso
     * oggetto se non manca nulla.
     */
    fun materialize(p: RoutePath): RoutePath {
        if (p.edges.none { it.geometry.size == 0 }) return p
        val edges = ArrayList<PathEdge>(p.edges.size)
        for (e in p.edges) edges += if (e.geometry.size != 0) e else {
            it.setEdge(e.edge, e.baseNode)
            PathEdge(e.edge, e.reverse, e.baseNode, e.adjNode, it.fetchWayGeometry(FetchMode.ALL), e.distance, e.millis, e.weight, it.name)
        }
        return RoutePath(edges, p.distance, p.millis, p.weight)
    }

    /**
     * Quello che la rete autostradale delle varianti ([MotorwayNet.build]) legge con le regole di
     * questo router: grafo, peso, tempi, filtro, svolte; [shared] per la classe degli archi.
     */
    internal fun access(shared: it.navmaster.engine.storage.SharedEncoding): DetourAccess = DetourAccess(graph, weighting, timeWeighting, filter, turnCosts, shared)

    /**
     * Un pezzo di tratto sostituito: gli archi dopo la posizione [fromPos] fino a [toPos] compresa
     * (posizioni come in [BestTrace]: il nodo `edges[p].adjNode`) lasciano il posto agli archi
     * [edges], ognuno percorso dal suo nodo [baseNodes].
     */
    class Cut(val fromPos: Int, val toPos: Int, val edges: IntArray, val baseNodes: IntArray)

    /**
     * [leg] con i pezzi [cuts] (disgiunti) cuciti al posto dei suoi: `edges[0..fromPos]` + gli archi
     * della deviazione (peso, tempi e, se non [light], geometria e nome letti qui) + `edges[toPos+1..]`;
     * somme ricalcolate. Nessuna ricerca: le svolte di raccordo le ha già controllate chi ha trovato la deviazione.
     */
    fun splice(leg: RoutePath, cuts: List<Cut>, light: Boolean = false): RoutePath {
        if (cuts.isEmpty()) return leg
        val sorted = cuts.sortedBy { it.fromPos }
        val edges = ArrayList<PathEdge>(leg.edges.size + sorted.sumOf { it.edges.size })
        var next = 0
        for (c in sorted) {
            require(c.fromPos >= next && c.toPos > c.fromPos && c.toPos <= leg.edges.size - 2) { "pezzo fuori dal tratto o sovrapposto: ${c.fromPos}..${c.toPos}" }
            for (i in next..c.fromPos) edges += leg.edges[i]
            for (k in c.edges.indices) {
                it.setEdge(c.edges[k], c.baseNodes[k])
                val w = weighting.edgeWeight(it, false); val ms = timeWeighting.edgeMillis(it, false)
                edges += if (light) PathEdge(it.edge, it.reverse, it.baseNode, it.adjNode, NO_GEOMETRY, it.distance, ms, w, "")
                    else PathEdge(it.edge, it.reverse, it.baseNode, it.adjNode, it.fetchWayGeometry(FetchMode.ALL), it.distance, ms, w, it.name)
            }
            next = c.toPos + 1
        }
        for (i in next until leg.edges.size) edges += leg.edges[i]
        var distance = 0.0; var millis = 0L; var weight = 0.0
        for (e in edges) { distance += e.distance; millis += e.millis; weight += e.weight }
        return RoutePath(edges, distance, millis, weight)
    }

    /** [light]: gli archi interni senza geometria (PointList vuota) né nome (vedi [materialize]). */
    private fun assemble(sp: SearchPath, start: EdgePart, end: EdgePart, light: Boolean = false): RoutePath {
        val edges = ArrayList<PathEdge>(sp.edges.size + 2)
        var distance = 0.0; var millis = 0L; var weight = 0.0
        if (start.geometry.size > 1) {
            val base = if (start.reverse) graph.nodeB(start.edge) else graph.nodeA(start.edge)
            edges += PathEdge(start.edge, start.reverse, base, start.node, start.geometry.also { if (start.reverse) it.reverse() }, start.distance, start.millis, start.weight, graph.name(start.edge))
            distance += start.distance; millis += start.millis; weight += start.weight
        }
        for (i in sp.edges.indices) {
            val e = sp.edges[i]; val base = sp.nodes[i]
            it.setEdge(e, base)
            val w = weighting.edgeWeight(it, false); val ms = timeWeighting.edgeMillis(it, false)
            edges += if (light) PathEdge(e, it.reverse, base, it.adjNode, NO_GEOMETRY, it.distance, ms, w, "")
                else PathEdge(e, it.reverse, base, it.adjNode, it.fetchWayGeometry(FetchMode.ALL), it.distance, ms, w, it.name)
            distance += it.distance; millis += ms; weight += w
        }
        if (end.geometry.size > 1) {
            // il tratto finale va dalla torre al punto agganciato
            val geom = end.geometry
            if (!end.reverse) geom.reverse() // fromSnap era snap→B: lo percorriamo B→snap
            val adj = if (end.reverse) graph.nodeB(end.edge) else graph.nodeA(end.edge)
            edges += PathEdge(end.edge, !end.reverse, end.node, adj, geom, end.distance, end.millis, end.weight, graph.name(end.edge))
            distance += end.distance; millis += end.millis; weight += end.weight
        }
        return RoutePath(edges, distance, millis, weight)
    }
}
