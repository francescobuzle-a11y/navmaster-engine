package it.navmaster.engine.routing

import it.navmaster.engine.profile.CarProfile
import com.carrotsearch.hppc.IntDoubleHashMap
import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.osm.TruckBlock
import it.navmaster.engine.weighting.WeightingFactory
import it.navmaster.engine.weighting.WeightingMethod
import java.io.File
import java.util.PriorityQueue

/**
 * Il controllo delle deviazioni del camion, nel rapporto dell'import: per ogni punto di una strada
 * principale chiuso al camion ([TruckBlock]: una barriera chiusa per lui, una way vietata a lui ma non
 * all'auto) la strada più veloce del camion dal nodo prima al nodo dopo, cioè quanto deve uscire dalla
 * strada principale per rientrarci. Una deviazione lunga è quasi sempre un dato da guardare in OSM: a
 * Passy le sbarre delle corsie dei camion dell'Aire de Régulation mandavano il camion diretto al Monte
 * Bianco per le stradine di Passy e la D13 (+13 minuti).
 *
 * Dijkstra sui nodi coi tempi del camion (accesso, velocità, ritardi ai nodi), senza divieti di svolta
 * né misure del mezzo: la deviazione trovata è un limite inferiore di quella vera.
 */
object DetourScan {
    /**
     * [detourM], [detourS]: la strada del camion fra i due nodi; NaN se non ce n'è una entro [MAX_SECONDS],
     * o se non è stata cercata ([searched] falso: finito il tempo del rapporto, [BUDGET_MS]).
     */
    class Result(val block: TruckBlock, val detourM: Double, val detourS: Double, val carM: Double, val searched: Boolean = true) {
        /** I metri in più del camion rispetto alla strada dell'auto fra gli stessi due punti (+∞ senza strada, −1 non cercata). */
        val extraM: Double get() = if (!searched) -1.0 else if (detourM.isNaN()) Double.POSITIVE_INFINITY else detourM - carM
    }

    /** Oltre un'ora di strada per il camion la deviazione non si cerca più. */
    const val MAX_SECONDS = 3600.0
    private const val MAX_NODES = 200_000
    /** Il tempo del rapporto per un Paese: oltre, i punti restanti non si cercano (la Germania ha migliaia di divieti). */
    const val BUDGET_MS = 15 * 60_000L
    /** Quanto si risale una corsia a senso unico (o si scende) per trovare dove il camion può scegliere. */
    private const val WALK_M = 5000.0
    /** Sotto questi metri in più una way vietata non entra nel rapporto (rampe parallele, corsie vicine). */
    const val ACCESS_MIN_EXTRA_M = 1000.0

    fun run(rg: RoutingGraph, blocks: List<TruckBlock>, budgetMs: Long = BUDGET_MS): List<Result> {
        if (blocks.isEmpty()) return emptyList()
        val started = System.currentTimeMillis()
        val truck = WeightingFactory.create(rg.encoding, rg.encoding.profile("heavyvehicle"), WeightingMethod.FASTEST)
        val car = rg.encoding.profiles.firstOrNull { it.profile is CarProfile }?.let { WeightingFactory.create(rg.encoding, it, WeightingMethod.FASTEST) }
        val graph = rg.graph
        val it = graph.createEdgeIterator()

        /**
         * Dal nodo [start] all'indietro ([upstream]) o in avanti lungo l'unico arco che l'auto può fare da lì
         * (una corsia a senso unico, una rampa), finché c'è una scelta: lì il camion può ancora prendere
         * un'altra strada. Il nodo e i metri fatti; mai oltre [WALK_M].
         */
        fun walk(start: Int, other: Int, upstream: Boolean): Pair<Int, Double> {
            if (car == null) return start to 0.0
            var node = start; var m = 0.0
            val seen = com.carrotsearch.hppc.IntHashSet()
            while (m < WALK_M && seen.add(node)) {
                var next = -1; var nextM = 0.0; var count = 0
                it.setBaseNode(node)
                while (it.next()) {
                    if (it.adjNode == other && it.distance == 0.0) continue // l'arco della barriera stessa
                    if (car.edgeWeight(it, upstream).isInfinite()) continue
                    count++; next = it.adjNode; nextM = it.distance
                }
                if (count != 1 || next == node) break
                node = next; m += nextM
            }
            return node to m
        }

        val out = ArrayList<Result>(blocks.size)
        for (b in blocks) {
            if (b.from < 0 || b.to < 0) continue
            val (from, upM) = walk(b.from, b.to, upstream = true)
            val (to, downM) = walk(b.to, b.from, upstream = false)
            val carM = upM + b.lengthM + downM
            if (System.currentTimeMillis() - started > budgetMs) { out += Result(b, Double.NaN, Double.NaN, carM, searched = false); continue }
            if (from == to) { out += Result(b, 0.0, 0.0, carM); continue }
            val time = IntDoubleHashMap(); val dist = IntDoubleHashMap()
            val heap = PriorityQueue<DoubleArray>(compareBy { it[0] })
            time.put(from, 0.0); dist.put(from, 0.0)
            heap.add(doubleArrayOf(0.0, from.toDouble()))
            val settled = com.carrotsearch.hppc.IntHashSet()
            var found: Pair<Double, Double>? = null
            while (heap.isNotEmpty() && settled.size() < MAX_NODES) {
                val top = heap.poll()
                val node = top[1].toInt()
                if (!settled.add(node)) continue
                val t = top[0]
                if (t > MAX_SECONDS) break
                if (node == to) { found = dist.get(node) to t; break }
                it.setBaseNode(node)
                while (it.next()) {
                    val w = truck.edgeWeight(it, false)
                    if (w.isInfinite()) continue
                    val adj = it.adjNode
                    if (settled.contains(adj)) continue
                    val nt = t + w
                    if (nt < time.getOrDefault(adj, Double.POSITIVE_INFINITY)) {
                        time.put(adj, nt); dist.put(adj, dist.get(node) + it.distance)
                        heap.add(doubleArrayOf(nt, adj.toDouble()))
                    }
                }
            }
            out += if (found != null) Result(b, found.first, found.second, carM) else Result(b, Double.NaN, Double.NaN, carM)
        }
        return out
    }

    /**
     * Le righe del rapporto: tutte le barriere chiuse al camion e le way vietate con più di
     * [ACCESS_MIN_EXTRA_M] in più (o senza strada), dalla deviazione più lunga.
     */
    fun reported(results: List<Result>): List<Result> =
        results.filter { it.block.kind == TruckBlock.Kind.BARRIER || !it.searched || it.extraM >= ACCESS_MIN_EXTRA_M }
            .sortedByDescending { it.extraM }

    /** Il rapporto come TSV (una riga d'intestazione), con il collegamento all'oggetto OSM. */
    fun write(file: File, results: List<Result>) {
        file.parentFile?.mkdirs()
        file.bufferedWriter().use { w ->
            w.write("tipo\tosm\tstrada\tclasse\tcausa\tstrada_auto_km\tdeviazione_camion_km\tdeviazione_camion_min\tlat\tlon\tmappa\n")
            for (r in reported(results)) {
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
                ).joinToString("\t"))
                w.write("\n")
            }
        }
    }
}
