package it.navmaster.engine.storage

import it.navmaster.engine.GRAPH_FORMAT_VERSION
import it.navmaster.engine.isReadableGraphFormat

/**
 * The graph's nodes that are a mini-roundabout (OSM `highway=mini_roundabout`: a roundabout drawn as
 * a single point, with no ring of ways). Without them the guidance said "Gira a destra" at a
 * roundabout the driver sees (the one at the entrance of Roverbella, December 2026); with them
 * [it.navmaster.engine.instructions.InstructionsBuilder] announces it as a roundabout with its exit.
 *
 * File `mini_roundabouts` of the graph's folder: header (format, count), then the node ids sorted.
 * An optional file: graphs built before it have none (empty set) and keep their format; engines
 * before it ignore the file.
 */
object MiniRoundabouts {
    const val FILE = "mini_roundabouts"

    fun save(dir: GraphDirectory, nodes: IntArray) {
        val sorted = nodes.distinct().sorted().toIntArray()
        val da = dir.create(FILE)
        da.ensureCapacity(sorted.size * 4L + 4)
        for (i in sorted.indices) da.setInt(i * 4L, sorted[i])
        da.setHeader(0, GRAPH_FORMAT_VERSION); da.setHeader(1, sorted.size)
        da.flush()
        da.close()
    }

    /** The sorted node ids; empty when the graph has no such file. */
    fun load(dir: GraphDirectory): IntArray {
        val da = dir.open(FILE) ?: return IntArray(0)
        try {
            if (!isReadableGraphFormat(da.getHeader(0))) return IntArray(0)
            val n = da.getHeader(1)
            return IntArray(n) { da.getInt(it * 4L) }
        } finally {
            da.close()
        }
    }
}
