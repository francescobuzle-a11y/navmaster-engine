package it.navmaster.engine.routing

import com.carrotsearch.hppc.IntDoubleHashMap
import com.carrotsearch.hppc.IntHashSet
import com.carrotsearch.hppc.IntIntHashMap
import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.osm.TruckBlock
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.storage.BaseGraph
import it.navmaster.engine.util.DistanceCalc
import it.navmaster.engine.weighting.Weighting
import it.navmaster.engine.weighting.WeightingFactory
import it.navmaster.engine.weighting.WeightingMethod
import java.io.File
import java.util.PriorityQueue

/**
 * Il controllo delle deviazioni del camion, nel rapporto dell'import: per ogni punto di una strada
 * principale chiuso al camion ([TruckBlock]: una barriera chiusa per lui, una way vietata a lui ma non
 * all'auto) la strada più veloce del camion da dove lascia la strada principale a dove la riprende. Una
 * deviazione lunga è quasi sempre un dato da guardare in OSM: a Passy le sbarre delle corsie dei camion
 * dell'Aire de Régulation mandavano il camion diretto al Monte Bianco per le stradine di Passy e la D13
 * (+13 minuti).
 *
 * Dove il camion lascia e riprende la strada principale: dal punto chiuso si segue la strada dell'auto
 * all'indietro e in avanti, sugli archi della stessa strada (le ref della way, altrimenti il nome), fino
 * agli incroci in cui il camion arriva sulla strada principale e ha un'altra uscita (all'indietro) o può
 * arrivarci da un'altra strada e continuare sulla principale (in avanti). Si seguono tutti i rami: le
 * catene di way vietate (la N 28 fra Bous e Oetrange), le carreggiate separate, gli incroci in cui la
 * strada vietata continua da due parti (la N 10 sulla N 11 a Remich). Poi un Dijkstra sui nodi coi tempi
 * del camion da tutti i punti d'uscita al primo punto di rientro (A*, verso il rientro più vicino in linea
 * d'aria); la strada dell'auto è quella fra i due punti trovati. Le catene lunghe si seguono tutte: i
 * [WALK_M] contano solo sugli archi aperti al camion (la vecchia A1 Panoramica, 26 km vietati, prima finiva
 * tutta in «nessuna entro 60 min»). Senza divieti di svolta né misure del mezzo: la deviazione è un limite
 * inferiore di quella vera.
 */
object DetourScan {
    /**
     * [detourM], [detourS]: la strada del camion fra i due punti; NaN se non ce n'è una entro [MAX_SECONDS],
     * o se non è stata cercata ([searched] falso: finito il tempo del rapporto, [BUDGET_MS]). [through] falso:
     * il punto chiuso è in fondo a una strada senza uscita per l'auto (non è un passaggio, fuori dal rapporto).
     */
    class Result(val block: TruckBlock, val detourM: Double, val detourS: Double, val carM: Double, val searched: Boolean = true,
                 /** I nodi fra cui è stata cercata la strada del camion (dove lascia e dove riprende la strada principale). */
                 val fromNode: Int = -1, val toNode: Int = -1, val through: Boolean = true,
                 /** Perché non c'è la strada del camion ([detourM] NaN dopo la ricerca). */
                 val miss: Miss? = null,
                 /** Il tratto: i punti chiusi con la stessa chiave sono una riga sola del rapporto (null: una riga per sé). */
                 val stretch: Any? = null) {
        /** I metri in più del camion rispetto alla strada dell'auto fra gli stessi due punti (+∞ senza strada, −1 non cercata). */
        val extraM: Double get() = if (!searched) -1.0 else if (detourM.isNaN()) Double.POSITIVE_INFINITY else detourM - carM
    }

    /** Perché la strada del camion non c'è, come lo scrive il rapporto. */
    enum class Miss(val label: String) {
        /** Oltre un'ora di camion, o la ricerca troppo grande ([MAX_NODES]). */
        LIMIT("nessuna entro 60 min"),
        /** Il camion non arriva in nessun modo dove riprende la strada, nel grafo del Paese: un confine, un'isola, una zona chiusa. */
        UNREACHABLE("nessuna nel Paese"),
        /** Seguendo la strada non si trova dove il camion la lascia o dove la riprende. */
        NO_POINTS("uscita o rientro non trovati"),
        /**
         * Come [NO_POINTS], ma la strada finisce nel grafo: quasi sempre un confine (le corsie delle auto alla
         * dogana di Vaalimaa, il ponte di Kipoi), dove la deviazione passa dal Paese vicino.
         */
        CUT("strada interrotta (confine o fine dei dati)"),
    }

    /** Il tratto di un punto chiuso: dove il camion lascia e riprende la strada principale ([found]: la strada trovata fra i due). */
    private data class StretchKey(val kind: TruckBlock.Kind, val from: Int, val to: Int, val found: Boolean)

    /** Oltre un'ora di strada per il camion la deviazione non si cerca più. */
    const val MAX_SECONDS = 3600.0
    private const val MAX_NODES = 200_000
    /** Il tempo del rapporto per un Paese: oltre, i punti restanti non si cercano (la Germania ha migliaia di divieti). */
    const val BUDGET_MS = 15 * 60_000L
    /**
     * Quanto si segue la strada principale da ogni parte del punto chiuso per trovare dove il camion può
     * scegliere, contando solo gli archi aperti al camion: una catena di way vietate si segue tutta.
     */
    private const val WALK_M = 10_000.0
    /** I nodi visitati da ogni parte, al massimo (una rete di strade vietate). */
    private const val WALK_NODES = 2000
    /** Sotto questi metri in più una way vietata non entra nel rapporto (rampe parallele, corsie vicine). */
    const val ACCESS_MIN_EXTRA_M = 1000.0

    /** I pezzi del nome di un arco («Rue de Bous, N 28»), come li scrive l'import. */
    private fun parts(name: String): List<String> = if (name.isEmpty()) emptyList() else name.split(", ")

    /**
     * I punti trovati da una parte del punto chiuso: nodo → metri dell'auto dal punto chiuso; [deadEnd]: nessun
     * arco dell'auto dal punto chiuso; [cut]: la camminata è arrivata dove la strada dell'auto finisce.
     */
    private class Side(val points: IntDoubleHashMap, val deadEnd: Boolean, val cut: Boolean)

    private class Scan(val graph: BaseGraph, val truck: Weighting, val car: Weighting) {
        val it = graph.createEdgeIterator()
        private val arrive = IntHashSet()
        private val leave = IntHashSet()

        /**
         * Il nodo [node], raggiunto dall'arco [inEdge] venendo dal punto chiuso, è dove il camion lascia la
         * strada principale ([upstream]: ci arriva sulla principale e può uscire da un altro arco) o la riprende
         * (in avanti: ci arriva da un altro arco e continua sulla principale)? Senza archi della stessa strada
         * ([road], o nessuna strada nota) ogni arco vale come principale: basta arrivare da un arco e ripartire
         * da un altro (non l'inversione a U).
         */
        fun isPoint(node: Int, inEdge: Int, upstream: Boolean, road: Set<String>): Boolean {
            var anyMain = road.isEmpty()
            if (!anyMain) {
                anyMain = true
                it.setBaseNode(node)
                while (it.next()) if (it.edge != inEdge && parts(it.name).any { p -> p in road }) { anyMain = false; break }
            }
            arrive.clear(); leave.clear()
            it.setBaseNode(node)
            while (it.next()) {
                if (it.edge == inEdge || it.adjNode == node) continue
                val main = anyMain || parts(it.name).any { p -> p in road }
                // all'indietro il camion arriva sulla principale; in avanti ci riparte
                if ((main || !upstream) && !truck.edgeWeight(it, true).isInfinite()) arrive.add(it.adjNode)
                if ((main || upstream) && !truck.edgeWeight(it, false).isInfinite()) leave.add(it.adjNode)
            }
            if (arrive.isEmpty || leave.isEmpty) return false
            return arrive.size() > 1 || leave.size() > 1 || arrive.iterator().next().value != leave.iterator().next().value
        }

        /**
         * Da [start] (dall'arco [startEdge] del punto chiuso) lungo la strada dell'auto, all'indietro o in avanti:
         * i punti del camion ([isPoint]) coi metri dell'auto. Fra gli archi dell'auto si seguono quelli della
         * stessa strada, se ce ne sono, altrimenti tutti; mai oltre [WALK_M] né [WALK_NODES] nodi.
         */
        fun side(start: Int, startEdge: Int, upstream: Boolean, road: Set<String>): Side {
            val points = IntDoubleHashMap()
            val dist = IntDoubleHashMap()
            // i metri sugli archi aperti al camion: il limite della camminata
            val open = IntDoubleHashMap()
            val inEdge = IntIntHashMap()
            val done = IntHashSet()
            val heap = PriorityQueue<DoubleArray>(compareBy { it[0] })
            dist.put(start, 0.0); inEdge.put(start, startEdge); open.put(start, 0.0)
            heap.add(doubleArrayOf(0.0, start.toDouble()))
            var deadEnd = false; var cut = false
            while (heap.isNotEmpty() && done.size() < WALK_NODES) {
                val top = heap.poll()
                val node = top[1].toInt()
                if (!done.add(node)) continue
                val m = top[0]
                val from = inEdge.get(node)
                if (isPoint(node, from, upstream, road)) { points.put(node, m); continue }
                val o = open.get(node)
                if (o >= WALK_M) continue
                // gli archi dell'auto nel senso della marcia; quelli della stessa strada, se ci sono
                var same = false; var any = false
                it.setBaseNode(node)
                while (it.next()) {
                    if (it.edge == from || it.adjNode == node || car.edgeWeight(it, upstream).isInfinite()) continue
                    any = true
                    if (road.isNotEmpty() && parts(it.name).any { p -> p in road }) same = true
                }
                if (!any) { if (node == start) deadEnd = true else cut = true }
                it.setBaseNode(node)
                while (it.next()) {
                    if (it.edge == from || it.adjNode == node || car.edgeWeight(it, upstream).isInfinite()) continue
                    if (same && parts(it.name).none { p -> p in road }) continue
                    val adj = it.adjNode
                    val nm = m + it.distance
                    if (!done.contains(adj) && nm < dist.getOrDefault(adj, Double.POSITIVE_INFINITY)) {
                        dist.put(adj, nm); inEdge.put(adj, it.edge)
                        open.put(adj, o + if (truck.edgeWeight(it, upstream).isInfinite()) 0.0 else it.distance)
                        heap.add(doubleArrayOf(nm, adj.toDouble()))
                    }
                }
            }
            return Side(points, deadEnd, cut)
        }

        /** Perché l'ultima [search] non ha trovato la strada. */
        var miss = Miss.UNREACHABLE

        /**
         * La strada più veloce del camion da uno dei [sources] al primo dei [targets]: (origine, arrivo, metri,
         * secondi), o null ([miss] dice perché). A*: la stima è il tempo in linea d'aria fino al rientro più
         * vicino alla velocità massima del camion (ammissibile e consistente, quindi la strada è la più veloce).
         */
        fun search(sources: IntDoubleHashMap, targets: IntDoubleHashMap): DoubleArray? {
            val tLat = DoubleArray(targets.size()); val tLon = DoubleArray(targets.size())
            var k = 0
            for (c in targets) { tLat[k] = graph.lat(c.key); tLon[k] = graph.lon(c.key); k++ }
            val hs = IntDoubleHashMap()
            fun h(n: Int): Double {
                if (hs.containsKey(n)) return hs.get(n)
                val la = graph.lat(n); val lo = graph.lon(n)
                var d = Double.POSITIVE_INFINITY
                for (i in tLat.indices) d = minOf(d, DistanceCalc.haversine(la, lo, tLat[i], tLon[i]))
                return truck.minWeight(d).also { v -> hs.put(n, v) }
            }
            val time = IntDoubleHashMap(); val dist = IntDoubleHashMap(); val origin = IntIntHashMap()
            val heap = PriorityQueue<DoubleArray>(compareBy { it[0] })
            for (c in sources) {
                time.put(c.key, 0.0); dist.put(c.key, 0.0); origin.put(c.key, c.key)
                heap.add(doubleArrayOf(h(c.key), c.key.toDouble()))
            }
            val settled = IntHashSet()
            while (heap.isNotEmpty()) {
                if (settled.size() >= MAX_NODES) { miss = Miss.LIMIT; return null }
                val top = heap.poll()
                val node = top[1].toInt()
                if (!settled.add(node)) continue
                // la stima non supera mai il tempo vero: oltre l'ora qui, oltre l'ora ogni strada che resta
                if (top[0] > MAX_SECONDS) { miss = Miss.LIMIT; return null }
                val t = time.get(node)
                if (targets.containsKey(node)) return doubleArrayOf(origin.get(node).toDouble(), node.toDouble(), dist.get(node), t)
                it.setBaseNode(node)
                while (it.next()) {
                    val w = truck.edgeWeight(it, false)
                    if (w.isInfinite()) continue
                    val adj = it.adjNode
                    if (settled.contains(adj)) continue
                    val nt = t + w
                    if (nt < time.getOrDefault(adj, Double.POSITIVE_INFINITY)) {
                        time.put(adj, nt); dist.put(adj, dist.get(node) + it.distance); origin.put(adj, origin.get(node))
                        heap.add(doubleArrayOf(nt + h(adj), adj.toDouble()))
                    }
                }
            }
            miss = Miss.UNREACHABLE
            return null
        }
    }

    fun run(rg: RoutingGraph, blocks: List<TruckBlock>, budgetMs: Long = BUDGET_MS): List<Result> {
        if (blocks.isEmpty()) return emptyList()
        val started = System.currentTimeMillis()
        val truck = WeightingFactory.create(rg.encoding, rg.encoding.profile("heavyvehicle"), WeightingMethod.FASTEST)
        val car = rg.encoding.profiles.firstOrNull { it.profile is CarProfile }?.let { WeightingFactory.create(rg.encoding, it, WeightingMethod.FASTEST) }
            ?: return emptyList()
        val scan = Scan(rg.graph, truck, car)
        val out = ArrayList<Result>(blocks.size)
        for (b in blocks) {
            if (b.from < 0 || b.to < 0) continue
            if (System.currentTimeMillis() - started > budgetMs) { out += Result(b, Double.NaN, Double.NaN, b.lengthM, searched = false); continue }
            val up = scan.side(b.from, b.fromEdge, upstream = true, b.roadKey)
            val down = scan.side(b.to, b.toEdge, upstream = false, b.roadKey)
            if (up.deadEnd || down.deadEnd) { out += Result(b, Double.NaN, Double.NaN, b.lengthM, through = false); continue }
            // un nodo da tutte e due le parti (la strada vietata gira attorno): né uscita né rientro
            val both = up.points.keys().filter { c -> down.points.containsKey(c.value) }.map { c -> c.value }
            for (n in both) { up.points.remove(n); down.points.remove(n) }
            val sides = !up.points.isEmpty && !down.points.isEmpty
            val found = if (sides) scan.search(up.points, down.points) else null
            if (found != null) {
                val from = found[0].toInt(); val to = found[1].toInt()
                out += Result(b, found[2], found[3], up.points.get(from) + b.lengthM + down.points.get(to), fromNode = from, toNode = to,
                    stretch = StretchKey(b.kind, from, to, true))
                continue
            }
            val miss = if (sides) scan.miss
                else if ((up.points.isEmpty && up.cut) || (down.points.isEmpty && down.cut)) Miss.CUT else Miss.NO_POINTS
            // nessun incrocio di uscita o di rientro distinto (un anello piccolo attorno al punto chiuso):
            // la strada del camion fra i due capi del punto chiuso, anche tornando indietro
            val direct = scan.search(IntDoubleHashMap().apply { put(b.from, 0.0) }, IntDoubleHashMap().apply { put(b.to, 0.0) })
            out += if (direct != null) Result(b, direct[2], direct[3], b.lengthM, fromNode = b.from, toNode = b.to, stretch = StretchKey(b.kind, b.from, b.to, true))
                else if (sides) {
                    // senza strada: il tratto sono i punti più vicini d'uscita e di rientro (le way di una catena hanno gli stessi)
                    val from = nearest(up.points); val to = nearest(down.points)
                    Result(b, Double.NaN, Double.NaN, up.points.get(from) + b.lengthM + down.points.get(to), fromNode = from, toNode = to,
                        miss = miss, stretch = StretchKey(b.kind, from, to, false))
                } else Result(b, Double.NaN, Double.NaN, b.lengthM, fromNode = b.from, toNode = b.to, miss = miss)
        }
        return out
    }

    /** Il punto più vicino (a pari metri il nodo più basso, perché ogni way di una catena scelga lo stesso). */
    private fun nearest(points: IntDoubleHashMap): Int {
        var best = -1; var bm = Double.POSITIVE_INFINITY
        for (c in points) if (c.value < bm || (c.value == bm && c.key < best)) { best = c.key; bm = c.value }
        return best
    }

    /** La deviazione come la scrive il rapporto quando non è un numero: non cercata, o perché non c'è; null se c'è. */
    fun missText(r: Result): String? = if (!r.searched) "non cercata" else if (r.detourM.isNaN()) (r.miss ?: Miss.LIMIT).label else null

    /**
     * Le righe del rapporto: tutte le barriere chiuse al camion e le way vietate con più di
     * [ACCESS_MIN_EXTRA_M] in più (o senza strada); mai i punti in fondo a una strada senza uscita. Prima
     * le deviazioni trovate, dalla più lunga; poi quelle senza strada, per motivo ([Miss], i confini in
     * fondo); ultime quelle non cercate.
     */
    fun reported(results: List<Result>): List<Result> =
        results.filter { it.through && (it.block.kind == TruckBlock.Kind.BARRIER || !it.searched || it.extraM >= ACCESS_MIN_EXTRA_M) }
            .sortedWith(compareBy<Result> { r -> if (!r.searched) Miss.entries.size + 1 else if (r.detourM.isNaN()) 1 + (r.miss ?: Miss.LIMIT).ordinal else 0 }
                .thenByDescending { r -> r.extraM })

    /**
     * Le righe del rapporto raggruppate per tratto: le way vietate di fila con gli stessi punti d'uscita e
     * di rientro del camion sono un tratto solo (la N 17 a Diekirch: 11 way, una deviazione). Il primo di
     * ogni gruppo è la way più lunga; i gruppi nell'ordine di [reported].
     */
    fun stretches(results: List<Result>): List<List<Result>> {
        val groups = LinkedHashMap<Any, MutableList<Result>>()
        for (r in reported(results)) {
            groups.getOrPut(r.stretch ?: r) { ArrayList() } += r
        }
        return groups.values.map { g -> g.sortedByDescending { it.block.lengthM } }
    }

    /** Il rapporto come TSV (una riga d'intestazione, una riga per tratto), con il collegamento all'oggetto OSM e le altre way del tratto. */
    fun write(file: File, results: List<Result>) {
        file.parentFile?.mkdirs()
        file.bufferedWriter().use { w ->
            w.write("tipo\tosm\tstrada\tclasse\tcausa\tstrada_auto_km\tdeviazione_camion_km\tdeviazione_camion_min\tlat\tlon\tmappa\taltre_way\n")
            for (g in stretches(results)) {
                val r = g.first()
                val b = r.block
                val type = if (b.kind == TruckBlock.Kind.BARRIER) "node" else "way"
                w.write(listOf(
                    if (b.kind == TruckBlock.Kind.BARRIER) "barriera" else "divieto",
                    "https://www.openstreetmap.org/$type/${b.osmId}",
                    b.road.replace('\t', ' '), b.highway, b.cause.replace('\t', ' '),
                    "%.2f".format(java.util.Locale.ROOT, r.carM / 1000),
                    missText(r) ?: "%.2f".format(java.util.Locale.ROOT, r.detourM / 1000),
                    if (r.detourS.isNaN()) "" else "%.1f".format(java.util.Locale.ROOT, r.detourS / 60),
                    "%.6f".format(java.util.Locale.ROOT, b.lat), "%.6f".format(java.util.Locale.ROOT, b.lon),
                    "https://www.openstreetmap.org/?mlat=%.6f&mlon=%.6f#map=18/%.6f/%.6f".format(java.util.Locale.ROOT, b.lat, b.lon, b.lat, b.lon),
                    g.drop(1).joinToString(",") { it.block.osmId.toString() },
                ).joinToString("\t"))
                w.write("\n")
            }
        }
    }
}
