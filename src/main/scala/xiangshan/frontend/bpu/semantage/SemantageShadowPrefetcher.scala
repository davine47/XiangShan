// Copyright (c) 2025-2026 Wangjie & XiangShan Integration
// Licensed under Mulan PSL v2.

package xiangshan.frontend.bpu.semantage

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate
import utility.sram.SRAMTemplate
import xiangshan.frontend.GuardedPc
import xiangshan.frontend.GuardedPcInit
import xiangshan.frontend.PcInit
import xiangshan.frontend.bpu.BpuModule
import xiangshan.frontend.icache.PrefetchSource

class ShadowShapeEntry(tagBits: Int) extends Bundle {
  val valid:     Bool = Bool()
  val tag:       UInt = UInt(tagBits.W)
  val condCount: UInt = UInt(2.W)
  val exitType:  UInt = UInt(2.W)
  val lastMask:  UInt = UInt(4.W)
  val useful:    UInt = UInt(2.W)
}

class ShadowDirectEntry(tagBits: Int, targetBits: Int, forkPtrBits: Int) extends Bundle {
  val valid:    Bool = Bool()
  val tag:      UInt = UInt(tagBits.W)
  val targetPc: UInt = UInt(targetBits.W)
  val conf:     UInt = UInt(2.W)
  val isFork:   Bool = Bool()
  val forkPtr:  UInt = UInt(forkPtrBits.W)
}

class ShadowForkEntry(tagBits: Int, targetBits: Int) extends Bundle {
  val valid:       Bool = Bool()
  val tag:         UInt = UInt(tagBits.W)
  val altTargetPc: UInt = UInt(targetBits.W)
  val altConf:     UInt = UInt(2.W)
}

/**
 * Wangjie SEMANTAGE ITLB-Gated Macro-Twig Shadow Prefetcher (semantage_shadow_prefetcher.sv):
 * - Out-of-band Route-B Macro-Block Control-Flow Graph Walker (1 hop/cycle, up to 8 hops ahead)
 * - Online Direct -> LeanFork synapse promotion at FTQ resolution
 * - 3-Tier Confidence & Hardware ITLB / L1I / L2 Gating:
 *   * Tier 1 (Hop 1..2 Direct, conf >= 1): L1I + L2 + ITLB Allowed (PrefetchSource.ShadowTier1)
 *   * Tier 2 (Hop 3 Direct, conf >= 2):    L1I + L2, Zero ITLB Pollution (PrefetchSource.ShadowTier2)
 *   * Tier 3 (Hop 4..8 or LeanFork):       L2 Only, Zero L1I & Zero ITLB Pollution (PrefetchSource.ShadowTier3)
 */
class SemantageShadowPrefetcher(implicit p: Parameters)
    extends BpuModule
    with HasSemantageParameters {

  class SemantageShadowPrefetcherIO extends Bundle {
    val enable:        Bool                                      = Input(Bool())
    val flushRedirect: Bool                                      = Input(Bool())
    val anchor:        SemantageShadowAnchor                     = Input(new SemantageShadowAnchor)
    val train:         SemantageShadowTrain                      = Input(new SemantageShadowTrain)
    val prefetchReq:   DecoupledIO[SemantageShadowPrefetchReq]   = DecoupledIO(new SemantageShadowPrefetchReq)
    val sramResetDone: Bool                                      = Output(Bool())
  }

  val io: SemantageShadowPrefetcherIO = IO(new SemantageShadowPrefetcherIO)

  private val forkPtrBits = log2Ceil(ShadowForkSets)

  private val shapeTbl = Module(new SRAMTemplate(
    new ShadowShapeEntry(ShadowShapeTagBits),
    set = ShadowShapeSets,
    way = ShadowShapeWays,
    singlePort = false,
    shouldReset = true,
    holdRead = true,
    bypassWrite = true,
    hasMbist = hasMbist,
    hasSramCtl = hasSramCtl,
    suffix = Option("semantage_shadow_shape")
  ))

  private val directTbl = Module(new SRAMTemplate(
    new ShadowDirectEntry(ShadowDirectTagBits, VAddrBits, forkPtrBits),
    set = ShadowDirectSets,
    way = ShadowDirectWays,
    singlePort = false,
    shouldReset = true,
    holdRead = true,
    bypassWrite = true,
    hasMbist = hasMbist,
    hasSramCtl = hasSramCtl,
    suffix = Option("semantage_shadow_direct")
  ))

  private val forkTbl = Module(new SRAMTemplate(
    new ShadowForkEntry(ShadowForkTagBits, VAddrBits),
    set = ShadowForkSets,
    way = ShadowForkWays,
    singlePort = false,
    shouldReset = true,
    holdRead = true,
    bypassWrite = true,
    hasMbist = hasMbist,
    hasSramCtl = hasSramCtl,
    suffix = Option("semantage_shadow_fork")
  ))

  io.sramResetDone := shapeTbl.io.resetDone && directTbl.io.resetDone && forkTbl.io.resetDone

  /* *** Hashing helpers *** */
  private def shapeSet(pc: UInt): UInt = pc(log2Ceil(ShadowShapeSets) + 5, 6)
  private def shapeTag(pc: UInt): UInt = pc(ShadowShapeTagBits + 5, 6) ^ pc(ShadowShapeTagBits + 13, 14)

  private def synapseHash(pc: UInt, dirMask: UInt, exitType: UInt): UInt = {
    val mix = Cat(dirMask, exitType)
    pc(20, 4) ^ Cat(mix, mix, mix)(16, 0)
  }
  private def directSet(pc: UInt, dirMask: UInt, exitType: UInt): UInt =
    synapseHash(pc, dirMask, exitType)(log2Ceil(ShadowDirectSets) - 1, 0)
  private def directTag(pc: UInt, dirMask: UInt, exitType: UInt): UInt =
    (pc(ShadowDirectTagBits + 7, 8) ^ Cat(0.U((ShadowDirectTagBits - 6).max(0).W), dirMask, exitType))(ShadowDirectTagBits - 1, 0)

  private def forkSet(pc: UInt, dirMask: UInt): UInt =
    (pc(log2Ceil(ShadowForkSets) + 5, 6) ^ dirMask.pad(log2Ceil(ShadowForkSets)))(log2Ceil(ShadowForkSets) - 1, 0)
  private def forkTag(pc: UInt): UInt = pc(ShadowForkTagBits + 6, 7)

  /* --------------------------------------------------------------------------------------------------------------
     1. Recent-8 Cacheline Prefetch Deduplication Filter
     -------------------------------------------------------------------------------------------------------------- */
  private val recentLines = RegInit(VecInit.fill(ShadowRecentFilter)(0.U((VAddrBits - 6).W)))
  private val recentValid = RegInit(VecInit.fill(ShadowRecentFilter)(false.B))
  private val recentPtr   = RegInit(0.U(log2Ceil(ShadowRecentFilter).W))

  private def isRecentLine(pc: UInt): Bool = {
    val lineAddr = pc(VAddrBits - 1, 6)
    VecInit((0 until ShadowRecentFilter).map(i => recentValid(i) && recentLines(i) === lineAddr)).asUInt.orR
  }

  /* --------------------------------------------------------------------------------------------------------------
     2. Online Macro-Twig Graph Learning at FTQ Branch Resolution
     -------------------------------------------------------------------------------------------------------------- */
  private val prevTrainValid    = RegInit(false.B)
  private val prevTrainPc       = RegInit(0.U(VAddrBits.W))
  private val prevTrainDirMask  = RegInit(0.U(4.W))
  private val prevTrainExitType = RegInit(0.U(2.W))

  // Compact 64-entry shadow target cache to detect Direct -> LeanFork divergence without stealing walker read ports
  private val recentSynTarget = RegInit(VecInit.fill(64)(0.U(VAddrBits.W)))
  private val recentSynValid  = RegInit(VecInit.fill(64)(false.B))
  private val recentSynWay    = RegInit(false.B)
  private val shapeAllocWay   = RegInit(0.U(log2Ceil(ShadowShapeWays).W))

  shapeTbl.io.w.req.valid  := false.B
  shapeTbl.io.w.req.bits   := DontCare
  directTbl.io.w.req.valid := false.B
  directTbl.io.w.req.bits  := DontCare
  forkTbl.io.w.req.valid   := false.B
  forkTbl.io.w.req.bits    := DontCare

  when(io.flushRedirect) {
    prevTrainValid := false.B
  }.elsewhen(io.train.valid && io.enable && io.sramResetDone) {
    val curPc = io.train.startPc.toUInt
    // 1) Update/Insert current macro-block into shapeTbl
    val sEntry = Wire(new ShadowShapeEntry(ShadowShapeTagBits))
    sEntry.valid     := true.B
    sEntry.tag       := shapeTag(curPc)
    sEntry.condCount := io.train.condCount
    sEntry.exitType  := io.train.exitType
    sEntry.lastMask  := io.train.dirMask
    sEntry.useful    := 2.U
    shapeTbl.io.w.apply(
      valid = true.B,
      data = sEntry,
      setIdx = shapeSet(curPc),
      waymask = UIntToOH(shapeAllocWay, ShadowShapeWays)
    )
    shapeAllocWay := shapeAllocWay + 1.U

    // 2) Link predecessor macro-block -> current macro-block in directTbl / forkTbl
    when(prevTrainValid && prevTrainPc(VAddrBits - 1, 6) =/= curPc(VAddrBits - 1, 6)) {
      val dSet      = directSet(prevTrainPc, prevTrainDirMask, prevTrainExitType)
      val dTag      = directTag(prevTrainPc, prevTrainDirMask, prevTrainExitType)
      val synIdx    = dSet(5, 0)
      val fSet      = forkSet(prevTrainPc, prevTrainDirMask)
      val seenOther = recentSynValid(synIdx) && (recentSynTarget(synIdx)(VAddrBits - 1, 6) =/= curPc(VAddrBits - 1, 6))

      val dEntry = Wire(new ShadowDirectEntry(ShadowDirectTagBits, VAddrBits, forkPtrBits))
      dEntry.valid    := true.B
      dEntry.tag      := dTag
      dEntry.targetPc := Mux(seenOther, recentSynTarget(synIdx), curPc)
      dEntry.conf     := Mux(seenOther, 2.U, 3.U)
      dEntry.isFork   := seenOther
      dEntry.forkPtr  := fSet

      val wWay = Mux(seenOther, 0.U(1.W), recentSynWay.asUInt)
      directTbl.io.w.apply(
        valid = true.B,
        data = dEntry,
        setIdx = dSet,
        waymask = UIntToOH(wWay, ShadowDirectWays)
      )

      when(seenOther) {
        val fEntry = Wire(new ShadowForkEntry(ShadowForkTagBits, VAddrBits))
        fEntry.valid       := true.B
        fEntry.tag         := forkTag(prevTrainPc)
        fEntry.altTargetPc := curPc
        fEntry.altConf     := 2.U
        forkTbl.io.w.apply(
          valid = true.B,
          data = fEntry,
          setIdx = fSet,
          waymask = 1.U(ShadowForkWays.W)
        )
      }.otherwise {
        recentSynValid(synIdx)  := true.B
        recentSynTarget(synIdx) := curPc
        recentSynWay            := !recentSynWay
      }
    }

    prevTrainValid    := true.B
    prevTrainPc       := curPc
    prevTrainDirMask  := io.train.dirMask
    prevTrainExitType := io.train.exitType
  }

  /* --------------------------------------------------------------------------------------------------------------
     3. Autonomous 1-Hop/Cycle Out-of-Band Graph Walker (Hop 1..8) + 2-Entry Emission Buffer
     -------------------------------------------------------------------------------------------------------------- */
  private val walkActive  = RegInit(false.B)
  private val walkQuerySent = RegInit(false.B)
  private val walkPc      = RegInit(0.U(VAddrBits.W))
  private val walkDirMask = RegInit(0.U(4.W))
  private val walkExit    = RegInit(0.U(2.W))
  private val walkHop     = RegInit(0.U(4.W)) // 1..8

  // 2-entry decoupled output buffer (holds primary hop + LeanFork secondary hop without stalling walker)
  private val outQueue = Module(new Queue(new SemantageShadowPrefetchReq, entries = 4, hasFlush = true))
  outQueue.io.flush.get := io.flushRedirect

  private val reAnchor = io.enable && io.sramResetDone && (io.flushRedirect || io.anchor.valid)
  private val anchorPc = Mux(io.anchor.taken, io.anchor.target.unGuard.toUInt, io.anchor.startPc.unGuard.toUInt)

  // Issue SRAM read for current walk node
  private val doWalkRead = io.enable && io.sramResetDone && !reAnchor && walkActive &&
    (walkHop < ShadowMaxHops.U) && (outQueue.io.count <= 2.U)

  shapeTbl.io.r.apply(doWalkRead, shapeSet(walkPc))
  directTbl.io.r.apply(doWalkRead, directSet(walkPc, walkDirMask, walkExit))
  forkTbl.io.r.apply(doWalkRead, forkSet(walkPc, walkDirMask))

  walkQuerySent := doWalkRead

  private val respPc  = RegEnable(walkPc, doWalkRead)
  private val respHop = RegEnable(walkHop + 1.U, doWalkRead)

  // Evaluate SRAM response 1 cycle after doWalkRead
  private val shapeHits = VecInit(shapeTbl.io.r.resp.data.map(e => e.valid && e.tag === shapeTag(respPc)))
  private val shapeHit  = shapeHits.asUInt.orR
  private val shapeNode = Mux1H(PriorityEncoderOH(shapeHits), shapeTbl.io.r.resp.data)

  // Re-evaluate direct match using learned node exitType/lastMask or fallback
  private val dTagExpected = RegEnable(directTag(walkPc, walkDirMask, walkExit), doWalkRead)
  private val directHits   = VecInit(directTbl.io.r.resp.data.map(e => e.valid && e.tag === dTagExpected))
  private val directHit    = directHits.asUInt.orR
  private val directEdge   = Mux1H(PriorityEncoderOH(directHits), directTbl.io.r.resp.data)

  private val forkHits = VecInit(forkTbl.io.r.resp.data.map(e => e.valid && e.tag === forkTag(respPc)))
  private val forkHit  = directEdge.isFork && forkHits.asUInt.orR
  private val forkEdge = Mux1H(PriorityEncoderOH(forkHits), forkTbl.io.r.resp.data)

  // Pending LeanFork secondary emission register
  private val pendingForkValid = RegInit(false.B)
  private val pendingForkAddr  = RegInit(0.U(VAddrBits.W))
  private val pendingForkHop   = RegInit(0.U(4.W))

  outQueue.io.enq.valid := false.B
  outQueue.io.enq.bits  := DontCare

  when(reAnchor) {
    pendingForkValid := false.B
    when(io.anchor.valid && !io.flushRedirect) {
      walkActive  := true.B
      walkPc      := anchorPc
      walkDirMask := io.anchor.dirMask
      walkExit    := Mux(io.anchor.taken, 1.U, 0.U)
      walkHop     := 0.U
    }.otherwise {
      walkActive := false.B
      walkHop    := 0.U
    }
  }.elsewhen(walkQuerySent && directHit && directEdge.conf >= 1.U) {
    val nextTarget = directEdge.targetPc
    val nextHop    = respHop

    // Exact 3-Tier Confidence & ITLB Gating rule from wangjie semantage_shadow_prefetcher.sv:
    // - Tier 1: Hop 1..2 Direct (!isFork), conf >= 1 -> L1I + L2 + ITLB Allowed
    // - Tier 2: Hop 3 Direct (!isFork), conf >= 2    -> L1I + L2, Zero ITLB Pollution
    // - Tier 3: Hop 4..8 Direct or any LeanFork      -> L2 Only, Zero L1I & Zero ITLB Pollution
    val tierSource = MuxCase(
      PrefetchSource.ShadowTier3,
      Seq(
        (!directEdge.isFork && nextHop <= 2.U)                      -> PrefetchSource.ShadowTier1,
        (!directEdge.isFork && nextHop === 3.U && directEdge.conf >= 2.U) -> PrefetchSource.ShadowTier2
      )
    )

    val dupFiltered = isRecentLine(nextTarget)
    when(!dupFiltered && outQueue.io.enq.ready) {
      outQueue.io.enq.valid       := true.B
      outQueue.io.enq.bits.vAddr  := GuardedPcInit(PcInit(nextTarget).signGuard.toUInt)
      outQueue.io.enq.bits.source := tierSource
      outQueue.io.enq.bits.hop    := nextHop

      recentLines(recentPtr) := nextTarget(VAddrBits - 1, 6)
      recentValid(recentPtr) := true.B
      recentPtr              := recentPtr + 1.U
    }

    when(forkHit && forkEdge.altConf >= 1.U && !isRecentLine(forkEdge.altTargetPc)) {
      pendingForkValid := true.B
      pendingForkAddr  := forkEdge.altTargetPc
      pendingForkHop   := nextHop
    }

    // Advance walker to next hop
    when(nextHop < ShadowMaxHops.U) {
      walkPc      := nextTarget
      walkDirMask := Mux(shapeHit, shapeNode.lastMask, 0.U)
      walkExit    := Mux(shapeHit, shapeNode.exitType, 1.U)
      walkHop     := nextHop
    }.otherwise {
      walkActive := false.B
    }
  }.elsewhen(pendingForkValid && outQueue.io.enq.ready) {
    outQueue.io.enq.valid       := true.B
    outQueue.io.enq.bits.vAddr  := GuardedPcInit(PcInit(pendingForkAddr).signGuard.toUInt)
    outQueue.io.enq.bits.source := PrefetchSource.ShadowTier3 // LeanFork always Tier 3 (L2 only, no ITLB/L1I pollution)
    outQueue.io.enq.bits.hop    := pendingForkHop
    pendingForkValid            := false.B

    recentLines(recentPtr) := pendingForkAddr(VAddrBits - 1, 6)
    recentValid(recentPtr) := true.B
    recentPtr              := recentPtr + 1.U
  }.elsewhen(walkQuerySent && !directHit) {
    walkActive := false.B
  }

  io.prefetchReq <> outQueue.io.deq

  /* *** Performance Counters *** */
  XSPerfAccumulate("semantage_shadow_train_nodes", io.train.valid && io.enable)
  XSPerfAccumulate("semantage_shadow_walk_queries", doWalkRead)
  XSPerfAccumulate(
    "semantage_shadow_emit_tier1_l1_itlb",
    io.prefetchReq.fire && io.prefetchReq.bits.source.isShadowTier1
  )
  XSPerfAccumulate(
    "semantage_shadow_emit_tier2_l1_no_itlb",
    io.prefetchReq.fire && io.prefetchReq.bits.source.isShadowTier2
  )
  XSPerfAccumulate(
    "semantage_shadow_emit_tier3_l2_only",
    io.prefetchReq.fire && io.prefetchReq.bits.source.isShadowTier3
  )
}
