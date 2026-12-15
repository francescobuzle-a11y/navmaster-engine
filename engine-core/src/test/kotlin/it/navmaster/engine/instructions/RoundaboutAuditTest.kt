package it.navmaster.engine.instructions

import it.navmaster.engine.RoutingGraph
import it.navmaster.engine.profile.CarProfile
import it.navmaster.engine.profile.HgvProfile
import java.io.File
import java.nio.file.Files
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertTrue

/** The check of every roundabout ([RoundaboutAudit]) on the Heidelberg extract. */
class RoundaboutAuditTest {
    @Test
    fun `Heidelberg - every roundabout is announced as a roundabout with its exit`() {
        val dir = Files.createTempDirectory("nme-audit").toFile().also { it.deleteOnExit() }
        val (rg, _) = RoutingGraph.build(File("../data/heidelberg.test.pbf"), dir, listOf(CarProfile(), HgvProfile()))
        rg.use {
            val r = RoundaboutAudit(it).run()
            println(r)
            r.findings.take(40).forEach { f -> println(f.tsv()) }
            assertTrue(r.ringPairs > 0, "Heidelberg has roundabouts")
            assertEquals(r.ringPairs, r.ringPairsOk, "ring passes announced with the right exit")
            assertEquals(r.miniPairs, r.miniPairsOk, "mini-roundabouts announced as roundabouts")
        }
    }
}
