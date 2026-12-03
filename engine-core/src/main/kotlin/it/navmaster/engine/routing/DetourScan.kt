package it.navmaster.engine.routing

import com.carrotsearch.hppc.IntDoubleHashMap
import com.carrotsearch.hppc.IntHashSet
import com.carrotsearch.hppc.IntIntHashMap
import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.osm.TruckBlock
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.storage.BaseGraph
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
 * del camion da tutti i punti d'uscita al primo punto di rientro; la strada dell'auto è quella fra i due
 * punti trovati. Senza divieti di svolta né misure del mezzo: la deviazione è un limite inferiore di quella vera.
 */
object DetourScan {
    /**
     * [detourM], [detourS]: la strada del camion fra i due punti; NaN se non ce n'è una entro [MAX_SECONDS],
     * o se non è stata cercata ([searched] falso: finito il tempo del rapporto, [BUDGET_MS]). [through] falso:
     * il punto chiuso è in fondo a una strada senza uscita per l'auto (non è un passaggio, fuori dal rapporto).
     */
    class Result(val block: TruckBlock, val detourM: Double, val detourS: Double, val carM: Double, val searched: Boolean = true,
                 /** I nodi fra cui è stata cercata la strada del camion (dove lascia e dove riprende la strada principale). */
                 val fromNode: Int = -1, val toNode: Int = -1, val through: Boolean = true) {
        /** I metri in più del camion rispetto alla strada dell'auto fra gli stessi due punti (+∞ senza strada, −1 non cercata). */
        val extraM: Double get() = if (!searched) -1.0 else if (detourM.isNaN()) Double.POSITIVE_INFINITY else detourM - carM
    }

    /** Oltre un'ora di strada per il camion la deviazione non si cerca più. */
    const val MAX_SECONDS = 3600.0
    private const val MAX_NODES = 200_000
    /** Il tempo del rapporto per un Paese: oltre, i punti restanti non si cercano (la Germania ha migliaia di divieti). */
    const val BUDGET_MS = 15 * 60_000L
    /** Quanto si segue la strada principale da ogni parte del punto chiuso per trovare dove il camion può scegliere. */
    private const val WALK_M = 10_000.0
    /** I nodi visitati da ogni parte, al massimo (una rete di strade vietate). */
    private const val WALK_NODES = 2000
    /** Sotto questi metri in più una way vietata non entra nel rapporto (rampe parallele, corsie vicine). */
    const val ACCESS_MIN_EXTRA_M = 1000.0

    /** I pezzi del nome di un arco («Rue de Bous, N 28»), come li scrive l'import. */
    private fun parts(name: String): List<String> = if (name.isEmpty()) emptyList() else name.split(", ")

    /** I punti trovati da una parte del punto chiuso: nodo → metri dell'auto dal punto chiuso; [deadEnd]: nessun arco dell'auto. */
    private class Side(val points: IntDoubleHashMap, val deadEnd: Boolean)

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
            val inEdge = IntIntHashMap()
            val done = IntHashSet()
            val heap = PriorityQueue<DoubleArray>(compareBy { it[0] })
            dist.put(start, 0.0); inEdge.put(start, startEdge)
            heap.add(doubleArrayOf(0.0, start.toDouble()))
            var deadEnd = false
            while (heap.isNotEmpty() && done.size() < WALK_NODES) {
                val top = heap.poll()
                val node = top[1].toInt()
                if (!done.add(node)) continue
                val m = top[0]
                val from = inEdge.get(node)
                if (isPoint(node, from, upstream, road)) { points.put(node, m); continue }
                if (m >= WALK_M) continue
                // gli archi dell'auto nel senso della marcia; quelli della stessa strada, se ci sono
                var same = false; var any = false
                it.setBaseNode(node)
                while (it.next()) {
                    if (it.edge == from || it.adjNode == node || car.edgeWeight(it, upstream).isInfinite()) continue
                    any = true
                    if (road.isNotEmpty() && parts(it.name).any { p -> p in road }) same = true
                }
                if (!any && node == start) deadEnd = true
                it.setBaseNode(node)
                while (it.next()) {
                    if (it.edge == from || it.adjNode == node || car.edgeWeight(it, upstream).isInfinite()) continue
                    if (same && parts(it.name).none { p -> p in road }) continue
                    val adj = it.adjNode
                    val nm = m + it.distance
                    if (!done.contains(adj) && nm < dist.getOrDefault(adj, Double.POSITIVE_INFINITY)) {
                        dist.put(adj, nm); inEdge.put(adj, it.edge)
                        heap.add(doubleArrayOf(nm, adj.toDouble()))
                    }
                }
            }
            return Side(points, deadEnd)
        }

        /** La strada più veloce del camion da uno dei [sources] al primo dei [targets]: (origine, arrivo, metri, secondi), o null. */
        fun search(sources: IntDoubleHashMap, targets: IntDoubleHashMap): DoubleArray? {
            val time = IntDoubleHashMap(); val dist = IntDoubleHashMap(); val origin = IntIntHashMap()
            val heap = PriorityQueue<DoubleArray>(compareBy { it[0] })
            for (c in sources) {
                time.put(c.key, 0.0); dist.put(c.key, 0.0); origin.put(c.key, c.key)
                heap.add(doubleArrayOf(0.0, c.key.toDouble()))
            }
            val settled = IntHashSet()
            while (heap.isNotEmpty() && settled.size() < MAX_NODES) {
                val top = heap.poll()
                val node = top[1].toInt()
                if (!settled.add(node)) continue
                val t = top[0]
                if (t > MAX_SECONDS) return null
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
                        heap.add(doubleArrayOf(nt, adj.toDouble()))
                    }
                }
            }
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
            val found = if (up.points.isEmpty || down.points.isEmpty) null else scan.search(up.points, down.points)
            if (found != null) {
                val from = found[0].toInt(); val to = found[1].toInt()
                out += Result(b, found[2], found[3], up.points.get(from) + b.lengthM + down.points.get(to), fromNode = from, toNode = to)
                continue
            }
            // nessun incrocio di uscita o di rientro distinto (un anello piccolo attorno al punto chiuso):
            // la strada del camion fra i due capi del punto chiuso, anche tornando indietro
            val direct = scan.search(IntDoubleHashMap().apply { put(b.from, 0.0) }, IntDoubleHashMap().apply { put(b.to, 0.0) })
            out += if (direct != null) Result(b, direct[2], direct[3], b.lengthM, fromNode = b.from, toNode = b.to)
                else Result(b, Double.NaN, Double.NaN, b.lengthM, fromNode = b.from, toNode = b.to)
        }
        return out
    }

    /**
     * Le righe del rapporto: tutte le barriere chiuse al camion e le way vietate con più di
     * [ACCESS_MIN_EXTRA_M] in più (o senza strada), dalla deviazione più lunga; mai i punti in fondo a
     * una strada senza uscita.
     */
    fun reported(results: List<Result>): List<Result> =
        results.filter { it.through && (it.block.kind == TruckBlock.Kind.BARRIER || !it.searched || it.extraM >= ACCESS_MIN_EXTRA_M) }
            .sortedByDescending { it.extraM }

    /**
     * Le righe del rapporto raggruppate per tratto: le way vietate di fila con gli stessi punti d'uscita e
     * di rientro del camion sono un tratto solo (la N 17 a Diekirch: 11 way, una deviazione). Il primo di
     * ogni gruppo è la way più lunga; i gruppi nell'ordine di [reported].
     */
    fun stretches(results: List<Result>): List<List<Result>> {
        val groups = LinkedHashMap<Any, MutableList<Result>>()
        for (r in reported(results)) {
            val key: Any = if (r.searched && !r.detourM.isNaN() && r.fromNode >= 0 && r.toNode >= 0) Triple(r.block.kind, r.fromNode, r.toNode) else r
            groups.getOrPut(key) { ArrayList() } += r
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
                    if (!r.searched) "non cercata" else if (r.detourM.isNaN()) "nessuna entro 60 min" else "%.2f".format(java.util.Locale.ROOT, r.detourM / 1000),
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
