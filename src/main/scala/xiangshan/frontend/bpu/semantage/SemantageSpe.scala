// Copyright (c) 2025-2026 Wangjie & XiangShan Integration
// Licensed under Mulan PSL v2.

package xiangshan.frontend.bpu.semantage

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.ParallelSingedExpandingAdd
import utility.XSPerfAccumulate
import utility.sram.SRAMTemplate
import xiangshan.frontend.Pc
import xiangshan.frontend.bpu.BpuModule
import xiangshan.frontend.bpu.BpuRedirect
import xiangshan.frontend.bpu.BpuTrain
import xiangshan.frontend.bpu.BranchAttribute
import xiangshan.frontend.bpu.HalfAlignHelper
import xiangshan.frontend.bpu.Prediction
import xiangshan.frontend.bpu.SaturateCounter
import xiangshan.frontend.bpu.StageCtrl
import xiangshan.frontend.bpu.tage.{TakenCounter => TageTakenCounter}

// BrOpCache & GEHL entry bundles for SEMANTAGE SPE

class SemantageBrOpEntry(tagBits: Int) extends Bundle {
  val valid:     Bool = Bool()
  val tag:       UInt = UInt(tagBits.W)
  val rs1:       UInt = UInt(5.W)
  val rs2:       UInt = UInt(5.W)
  val rs2IsZero: Bool = Bool()
}

class SemantageGehlEntry(ctrWidth: Int) extends Bundle {
  val ctr: SInt = SInt(ctrWidth.W)
}

/**
 * Wangjie SEMANTAGE Semantic Provenance Engine (SPE):
 * - Path B Zero-Backend-Value-Forwarding Provenance Propagation Unit (PPU: 68B register lineage + RV64 SLT mask)
 * - Predecode Branch Operand Cache (supplies exact rs1/rs2/zero per conditional branch way at BPU S0/S1)
 * - Unified Call-Return Context Unit (CRCU: 28b callHist + 3x12b call-stack fingerprints + RET -> a0(x10) taint)
 * - Indirect Flow Fusion Unit (IFFU: 28b folded indirect jump target history + 28b direction history)
 * - 3x3 Banked GEHL Semantic Bias Tables (PPU {16,32,60}, CRCU {12,24,48}, IFFU {12,28,56})
 */
class SemantageSpe(implicit p: Parameters)
    extends BpuModule
    with HasSemantageParameters
    with HalfAlignHelper {

  class SemantageSpeIO extends Bundle {
    val enable:            Bool                     = Input(Bool())
    val stageCtrl:         StageCtrl                = Input(new StageCtrl)
    val startPc:           Pc                       = Input(Pc())
    val s1_startPc:        Pc                       = Input(Pc())
    val s2_startPc:        Pc                       = Input(Pc())
    val s3_startPc:        Pc                       = Input(Pc())
    val s1_prediction:     Prediction               = Input(new Prediction)
    val s2_override:       Bool                     = Input(Bool())
    val s2_prediction:     Prediction               = Input(new Prediction)
    val s3_override:       Bool                     = Input(Bool())
    val s3_prediction:     Prediction               = Input(new Prediction)
    val redirect:          Valid[BpuRedirect]       = Input(Valid(new BpuRedirect))
    val mbtbResult:        Vec[Valid[Prediction]]   = Input(Vec(NumBtbResultEntries, Valid(new Prediction)))
    val providerTakenCtrs: Vec[Valid[SaturateCounter]] = Input(Vec(NumBtbResultEntries, Valid(TageTakenCounter())))
    val ghrTail:           UInt                     = Input(UInt(64.W))
    val fromIfu:           IfuToBpuSpeIO            = Input(new IfuToBpuSpeIO)
    val train:             BpuTrain                 = Input(new BpuTrain)

    val sramResetDone:  Bool                     = Output(Bool())
    val s2_wayPercsum:  Vec[SInt]                = Output(Vec(SpeGehlWays, SInt(11.W)))
    val speOverrideVec: Vec[Bool]                = Output(Vec(NumBtbResultEntries, Bool()))
    val speTakenVec:    Vec[Bool]                = Output(Vec(NumBtbResultEntries, Bool()))
    val redirectMeta:   SemantageSpeRedirectMeta = Output(new SemantageSpeRedirectMeta)
    val resolveMeta:    SemantageSpeResolveMeta  = Output(new SemantageSpeResolveMeta)
  }

  val io: SemantageSpeIO = IO(new SemantageSpeIO)

  private def getWayIdx(cfiPosition: UInt): UInt = cfiPosition(log2Ceil(SpeGehlWays), 1)
  private def pcFp9(pc: UInt): UInt              = pc(9, 1) ^ pc(17, 9)
  private def callFp12(retPc: UInt, brPc: UInt): UInt = retPc(12, 1) ^ brPc(16, 5)
  private def indTgtFp7(tgtPc: UInt): UInt       = tgtPc(7, 1) ^ tgtPc(14, 8)

  private def satUpdate(oldCtr: SInt, taken: Bool): SInt = {
    val maxVal = ((1 << (SpeGehlCtrWidth - 1)) - 1).S(SpeGehlCtrWidth.W)
    val minVal = (-(1 << (SpeGehlCtrWidth - 1))).S(SpeGehlCtrWidth.W)
    Mux(
      taken,
      Mux(oldCtr === maxVal, maxVal, oldCtr + 1.S),
      Mux(oldCtr === minVal, minVal, oldCtr - 1.S)
    )
  }

  private def foldHash(vec: UInt, span: Int, outBits: Int): UInt = {
    val w      = vec.getWidth
    val useLen = span.min(w)
    var acc    = 0.U(outBits.W)
    var offset = 0
    while (offset < useLen) {
      val hi    = (offset + outBits - 1).min(useLen - 1)
      val slice = vec(hi, offset)
      acc = acc ^ slice.pad(outBits)
      offset += outBits
    }
    acc
  }

  private def gehlIndex(pc: UInt, feat: UInt, ghist: UInt, span: Int, tblSalt: Int): UInt = {
    val idxBits  = log2Ceil(SpeGehlSets)
    val pcMix    = pc(idxBits + 1, 2) ^ pc(idxBits + 7, 8)
    val featFold = foldHash(feat, 64, idxBits)
    val histFold = foldHash(ghist, span, idxBits)
    val saltVal  = (tblSalt * 19) & ((1 << idxBits) - 1)
    pcMix ^ featFold ^ histFold ^ saltVal.U(idxBits.W)
  }

  /* --------------------------------------------------------------------------------------------------------------
     1. 68-Byte PPU Register Lineage Table (regProd[32] x 16-bit + rvSltMask 32-bit)
        Lineage 16-bit format (exact match to wangjie semantage_ppu.sv):
        [15]    directLoad
        [14]    loadChain
        [13]    retProv    (CRCU RET -> a0(x10) return-value taint)
        [12:11] srcKind    (0: Const/Imm, 1: SP/FP-rel, 2: Arg/Ret a0-a7, 3: General)
        [10:9]  prodKind   (0: ALU, 1: Shift, 2: Cmp/SLT, 3: Load)
        [8:0]   prodPcFp   (pc[9:1] ^ pc[17:9])
     -------------------------------------------------------------------------------------------------------------- */
  private val regProd   = RegInit(VecInit(Seq.fill(32)(0.U(16.W))))
  private val rvSltMask = RegInit(0.U(32.W))

  /* --------------------------------------------------------------------------------------------------------------
     2. Unified Speculative CRCU + IFFU State (with S1/S2/S3 checkpoints & redirect recovery)
     -------------------------------------------------------------------------------------------------------------- */
  private val callHist   = RegInit(0.U(CallHistLength.W))
  private val callFp0    = RegInit(0.U(CallFpWidth.W))
  private val callFp1    = RegInit(0.U(CallFpWidth.W))
  private val callFp2    = RegInit(0.U(CallFpWidth.W))
  private val indTgtHist = RegInit(0.U(IndTgtHistLength.W))
  private val flowGhist  = RegInit(0.U(FlowGhistLength.W))

  private def stepSpeHist(
      base:      SemantageSpeRedirectMeta,
      startPc:   Pc,
      pred:      Prediction
  ): SemantageSpeRedirectMeta = {
    val next    = WireDefault(base)
    val brPc    = getCfiPcFromPosition(startPc, pred.cfiPosition).toUInt
    val retPc   = brPc + 4.U
    val fp      = callFp12(retPc, brPc)
    val isTaken = pred.taken
    val isCall  = isTaken && pred.attribute.hasPush
    val isRet   = isTaken && pred.attribute.hasPop
    val isCoSwp = isCall && isRet // RISC-V coroutine swap jalr x1, 0(x5)
    val isInd   = isTaken && pred.attribute.isIndirect && !pred.attribute.hasPop

    when(isCoSwp) {
      // Atomic pop then push: replace top fingerprint f0 with new call-site fp
      next.callFp0  := fp
      next.callHist := Cat(base.callHist(CallHistLength - 5, 0), fp(3, 0))
    }.elsewhen(isCall) {
      next.callFp2  := base.callFp1
      next.callFp1  := base.callFp0
      next.callFp0  := fp
      next.callHist := Cat(base.callHist(CallHistLength - 5, 0), fp(3, 0))
    }.elsewhen(isRet) {
      next.callFp0  := base.callFp1
      next.callFp1  := base.callFp2
      next.callFp2  := 0.U
      next.callHist := Cat(base.callHist(CallHistLength - 3, 0), base.callFp0(1, 0))
    }

    when(isInd) {
      val tgtFp = indTgtFp7(pred.target.toUInt)
      next.indTgtHist := Cat(base.indTgtHist(IndTgtHistLength - 5, 0), tgtFp(3, 0))
    }

    when(pred.attribute.isConditional || isTaken) {
      next.flowGhist := Cat(base.flowGhist(FlowGhistLength - 2, 0), isTaken)
    }
    next
  }

  private val curSnap = Wire(new SemantageSpeRedirectMeta)
  curSnap.callHist   := callHist
  curSnap.callFp0    := callFp0
  curSnap.callFp1    := callFp1
  curSnap.callFp2    := callFp2
  curSnap.indTgtHist := indTgtHist
  curSnap.flowGhist  := flowGhist
  curSnap.rvSltMask  := rvSltMask
  curSnap.a0Lineage  := regProd(10)

  private val s1_baseSnap = RegEnable(curSnap, io.stageCtrl.s0_fire && io.enable)
  private val s2_baseSnap = RegEnable(s1_baseSnap, io.stageCtrl.s1_fire && io.enable)
  private val s3_baseSnap = RegEnable(s2_baseSnap, io.stageCtrl.s2_fire && io.enable)

  private val s1_postSnap = stepSpeHist(curSnap, io.s1_startPc, io.s1_prediction)
  private val s2_postSnap = stepSpeHist(s2_baseSnap, io.s2_startPc, io.s2_prediction)
  private val s3_postSnap = stepSpeHist(s3_baseSnap, io.s3_startPc, io.s3_prediction)

  // Redirect recovery Snapshot
  when(io.redirect.valid && io.enable) {
    val rMeta  = io.redirect.bits.meta.spe
    val rAttr  = io.redirect.bits.attribute
    val rTaken = io.redirect.bits.taken
    val brPc   = io.redirect.bits.cfiPc.toUInt
    val fp     = callFp12(brPc + 4.U, brPc)
    when(rTaken && rAttr.hasPush && rAttr.hasPop) {
      callFp0  := fp
      callFp1  := rMeta.callFp1
      callFp2  := rMeta.callFp2
      callHist := Cat(rMeta.callHist(CallHistLength - 5, 0), fp(3, 0))
    }.elsewhen(rTaken && rAttr.hasPush) {
      callFp2  := rMeta.callFp1
      callFp1  := rMeta.callFp0
      callFp0  := fp
      callHist := Cat(rMeta.callHist(CallHistLength - 5, 0), fp(3, 0))
    }.elsewhen(rTaken && rAttr.hasPop) {
      callFp0  := rMeta.callFp1
      callFp1  := rMeta.callFp2
      callFp2  := 0.U
      callHist := Cat(rMeta.callHist(CallHistLength - 3, 0), rMeta.callFp0(1, 0))
    }.otherwise {
      callFp0  := rMeta.callFp0
      callFp1  := rMeta.callFp1
      callFp2  := rMeta.callFp2
      callHist := rMeta.callHist
    }
    when(rTaken && rAttr.isIndirect && !rAttr.hasPop) {
      val tgtFp = indTgtFp7(io.redirect.bits.target.toUInt)
      indTgtHist := Cat(rMeta.indTgtHist(IndTgtHistLength - 5, 0), tgtFp(3, 0))
    }.otherwise {
      indTgtHist := rMeta.indTgtHist
    }
    flowGhist := Cat(rMeta.flowGhist(FlowGhistLength - 2, 0), rTaken)
  }.elsewhen(io.s3_override && io.enable) {
    callHist   := s3_postSnap.callHist
    callFp0    := s3_postSnap.callFp0
    callFp1    := s3_postSnap.callFp1
    callFp2    := s3_postSnap.callFp2
    indTgtHist := s3_postSnap.indTgtHist
    flowGhist  := s3_postSnap.flowGhist
  }.elsewhen(io.s2_override && io.enable) {
    callHist   := s2_postSnap.callHist
    callFp0    := s2_postSnap.callFp0
    callFp1    := s2_postSnap.callFp1
    callFp2    := s2_postSnap.callFp2
    indTgtHist := s2_postSnap.indTgtHist
    flowGhist  := s2_postSnap.flowGhist
  }.elsewhen(io.stageCtrl.s1_fire && io.enable) {
    callHist   := s1_postSnap.callHist
    callFp0    := s1_postSnap.callFp0
    callFp1    := s1_postSnap.callFp1
    callFp2    := s1_postSnap.callFp2
    indTgtHist := s1_postSnap.indTgtHist
    flowGhist  := s1_postSnap.flowGhist
  }

  io.redirectMeta           := s3_baseSnap
  io.redirectMeta.rvSltMask := rvSltMask
  io.redirectMeta.a0Lineage := regProd(10)

  /* --------------------------------------------------------------------------------------------------------------
     3. Path B Asynchronous IFU Expanded Instruction Provenance Propagation + BrOpCache Update
     -------------------------------------------------------------------------------------------------------------- */
  private val brOpCache = Module(new SRAMTemplate(
    new SemantageBrOpEntry(BrOpCacheTagBits),
    set = BrOpCacheSets,
    way = BrOpCacheWays,
    singlePort = false,
    shouldReset = true,
    holdRead = true,
    bypassWrite = true,
    hasMbist = hasMbist,
    hasSramCtl = hasSramCtl,
    suffix = Option("semantage_brop")
  ))

  private def getBrOpSet(pc: UInt): UInt = pc(log2Ceil(BrOpCacheSets) + 5, 6)
  private def getBrOpTag(pc: UInt): UInt =
    pc(BrOpCacheTagBits + 5, 6) ^ pc(BrOpCacheTagBits + 11, 12)

  // Path B instruction stream decoding (RV64 expanded 32-bit standard instructions from IFU S2)
  when(io.redirect.valid && io.enable) {
    rvSltMask   := io.redirect.bits.meta.spe.rvSltMask
    regProd(10) := io.redirect.bits.meta.spe.a0Lineage
    regProd(0)  := 0.U
  }.elsewhen(io.fromIfu.fire && io.enable) {
    var nextProd    = WireDefault(regProd)
    val nextSltBits = WireDefault(VecInit(rvSltMask.asBools))
    // Cap combinational chain to first 8 expanded lanes per cycle (covers standard fetch/IBuffer throughput cleanly)
    for (k <- 0 until IBufferEnqueueWidth.min(12)) {
      val lane   = io.fromIfu.lanes(k)
      val inst   = lane.instr
      val opcode = inst(6, 0)
      val rd     = inst(11, 7)
      val funct3 = inst(14, 12)
      val rs1    = inst(19, 15)
      val rs2    = inst(24, 20)

      val isLoad   = opcode === "b0000011".U
      val isOpImm  = opcode === "b0010011".U || opcode === "b0011011".U
      val isOpReg  = opcode === "b0110011".U || opcode === "b0111011".U
      val isLuiAui = opcode === "b0110111".U || opcode === "b0010111".U
      val isJal    = opcode === "b1101111".U
      val isJalr   = opcode === "b1100111".U
      val writesRd = lane.valid && (rd =/= 0.U) && (isLoad || isOpImm || isOpReg || isLuiAui || isJal || isJalr)

      val isSlt = (opcode === "b0010011".U || opcode === "b0110011".U) &&
        (funct3 === "b010".U || funct3 === "b011".U)
      val isShift = (isOpImm || isOpReg) && (funct3 === "b001".U || funct3 === "b101".U)

      val rs1Entry = nextProd(rs1)
      val rs2Entry = nextProd(rs2)
      val useRs2   = isOpReg

      val srcDirectLoad = rs1Entry(15) || (useRs2 && rs2Entry(15))
      val srcLoadChain  = rs1Entry(14) || (useRs2 && rs2Entry(14))
      val srcRetProv    = rs1Entry(13) || (useRs2 && rs2Entry(13))

      val srcKind = MuxCase(
        3.U(2.W),
        Seq(
          isLuiAui                                           -> 0.U(2.W),
          (rs1 === 2.U || rs1 === 8.U)                       -> 1.U(2.W),
          ((rs1 >= 10.U && rs1 <= 17.U) || srcRetProv)       -> 2.U(2.W)
        )
      )
      val prodKind = MuxCase(
        0.U(2.W),
        Seq(
          isLoad  -> 3.U(2.W),
          isSlt   -> 2.U(2.W),
          isShift -> 1.U(2.W)
        )
      )
      val newLineage = Cat(
        isLoad,
        (!isLoad) && (srcDirectLoad || srcLoadChain),
        (!isLoad) && srcRetProv,
        srcKind,
        prodKind,
        pcFp9(lane.pc.toUInt)
      )

      val updated = Wire(Vec(32, UInt(16.W)))
      for (r <- 0 until 32) {
        if (r == 0) {
          updated(r) := 0.U
        } else if (r == 10) {
          // CRCU RET -> a0(x10) return-value provenance taint injection!
          val isPureRet = lane.valid && lane.attribute.hasPop && !lane.attribute.hasPush
          val retLineage = Cat(
            false.B, // directLoad = 0
            false.B, // loadChain  = 0
            true.B,  // retProv    = 1
            2.U(2.W), // srcKind   = Arg/Ret
            0.U(2.W), // prodKind  = ALU/Ret
            callFp0(8, 0)
          )
          updated(r) := Mux(
            isPureRet,
            retLineage,
            Mux(writesRd && rd === 10.U, newLineage, nextProd(10))
          )
        } else {
          updated(r) := Mux(writesRd && rd === r.U, newLineage, nextProd(r))
        }
      }
      when(writesRd) {
        nextSltBits(rd) := isSlt
      }
      when(lane.valid && lane.attribute.hasPop && !lane.attribute.hasPush) {
        nextSltBits(10) := false.B
      }
      nextProd = updated
    }
    regProd    := nextProd
    regProd(0) := 0.U
    rvSltMask  := Cat(nextSltBits.reverse)
  }

  // Write conditional branch operand metadata from IFU Block 0 into BrOpCache
  private val ifuBlock0Start = io.fromIfu.blockStart(0).toUInt
  private val brOpWriteMask  = WireInit(VecInit.fill(BrOpCacheWays)(false.B))
  private val brOpWriteData  = WireInit(VecInit.fill(BrOpCacheWays)(0.U.asTypeOf(new SemantageBrOpEntry(BrOpCacheTagBits))))

  for (k <- 0 until IBufferEnqueueWidth.min(16)) {
    val lane   = io.fromIfu.lanes(k)
    val isCond = io.fromIfu.fire && io.fromIfu.blockValid(0) && lane.valid &&
      (lane.instr(6, 0) === "b1100011".U)
    val cfiPos = getAlignedPosition(io.fromIfu.blockStart(0), ((lane.pc.toUInt - ifuBlock0Start) >> 1)(FetchBlockInstOffsetWidth - 1, 0))._1
    val way    = getWayIdx(cfiPos)
    when(isCond) {
      brOpWriteMask(way)              := true.B
      brOpWriteData(way).valid        := true.B
      brOpWriteData(way).tag          := getBrOpTag(ifuBlock0Start)
      brOpWriteData(way).rs1          := lane.instr(19, 15)
      brOpWriteData(way).rs2          := lane.instr(24, 20)
      brOpWriteData(way).rs2IsZero    := lane.instr(24, 20) === 0.U
    }
  }

  brOpCache.io.w.apply(
    valid = io.fromIfu.fire && brOpWriteMask.asUInt.orR && io.enable,
    data = brOpWriteData,
    setIdx = getBrOpSet(ifuBlock0Start),
    waymask = brOpWriteMask.asUInt
  )

  /* --------------------------------------------------------------------------------------------------------------
     4. 3x3 SPE GEHL Tables (PPU Semantic GEHL, CRCU Call-Stack GEHL, IFFU Indirect-Flow GEHL)
     -------------------------------------------------------------------------------------------------------------- */
  private val ppuTables = PpuGehlLengths.indices.map { i =>
    Module(new SRAMTemplate(
      new SemantageGehlEntry(SpeGehlCtrWidth),
      set = SpeGehlSets,
      way = SpeGehlWays,
      singlePort = false,
      shouldReset = true,
      holdRead = true,
      bypassWrite = true,
      hasMbist = hasMbist,
      hasSramCtl = hasSramCtl,
      suffix = Option(s"semantage_ppu_gehl_$i")
    ))
  }
  private val crcuTables = CrcuGehlLengths.indices.map { i =>
    Module(new SRAMTemplate(
      new SemantageGehlEntry(SpeGehlCtrWidth),
      set = SpeGehlSets,
      way = SpeGehlWays,
      singlePort = false,
      shouldReset = true,
      holdRead = true,
      bypassWrite = true,
      hasMbist = hasMbist,
      hasSramCtl = hasSramCtl,
      suffix = Option(s"semantage_crcu_gehl_$i")
    ))
  }
  private val iffuTables = IffuGehlLengths.indices.map { i =>
    Module(new SRAMTemplate(
      new SemantageGehlEntry(SpeGehlCtrWidth),
      set = SpeGehlSets,
      way = SpeGehlWays,
      singlePort = false,
      shouldReset = true,
      holdRead = true,
      bypassWrite = true,
      hasMbist = hasMbist,
      hasSramCtl = hasSramCtl,
      suffix = Option(s"semantage_iffu_gehl_$i")
    ))
  }

  io.sramResetDone := brOpCache.io.resetDone &&
    ppuTables.map(_.io.resetDone).reduce(_ && _) &&
    crcuTables.map(_.io.resetDone).reduce(_ && _) &&
    iffuTables.map(_.io.resetDone).reduce(_ && _)

  /* --------------------------------------------------------------------------------------------------------------
     5. Predict Pipeline S0 -> S1 -> S2
     -------------------------------------------------------------------------------------------------------------- */
  private val s0_fire    = io.stageCtrl.s0_fire && io.enable
  private val s1_fire    = io.stageCtrl.s1_fire && io.enable
  private val s2_fire    = io.stageCtrl.s2_fire && io.enable
  private val s0_pcUInt  = io.startPc.toUInt
  private val s1_pcUInt  = io.s1_startPc.toUInt

  // S0: Read BrOpCache + CRCU GEHL + IFFU GEHL
  brOpCache.io.r.apply(s0_fire, getBrOpSet(s0_pcUInt))

  private val s0_rasHist  = Cat(callHist, callFp2, callFp1, callFp0) // 64-bit
  private val s0_flowHist = Cat(0.U(8.W), indTgtHist, flowGhist)     // 64-bit padded

  private val s0_crcuIdx = VecInit(CrcuGehlLengths.zipWithIndex.map { case (span, i) =>
    gehlIndex(s0_pcUInt, s0_rasHist, io.ghrTail, span, 10 + i)
  })
  private val s0_iffuIdx = VecInit(IffuGehlLengths.zipWithIndex.map { case (span, i) =>
    gehlIndex(s0_pcUInt, s0_flowHist, io.ghrTail, span, 20 + i)
  })

  crcuTables.zip(s0_crcuIdx).foreach { case (tbl, idx) => tbl.io.r.apply(s0_fire, idx) }
  iffuTables.zip(s0_iffuIdx).foreach { case (tbl, idx) => tbl.io.r.apply(s0_fire, idx) }

  // S1: Pack 64-bit Semantic Provenance Feature per way & Read PPU Semantic GEHL
  private val s1_brOps   = brOpCache.io.r.resp.data
  private val s1_brOpTag = getBrOpTag(s1_pcUInt)
  private val s1_ghrTail = RegEnable(io.ghrTail, s0_fire)
  private val s1_crcuIdx = RegEnable(s0_crcuIdx, s0_fire)
  private val s1_iffuIdx = RegEnable(s0_iffuIdx, s0_fire)

  private def packSemanticFeat(op: SemantageBrOpEntry, hit: Bool, ghist16: UInt): UInt = {
    val rs1      = Mux(hit, op.rs1, 0.U)
    val rs2      = Mux(hit, op.rs2, 0.U)
    val cmpZero  = Mux(hit, op.rs2IsZero || (rs2 === 0.U), false.B)
    val p1       = regProd(rs1)
    val p2       = regProd(rs2)
    val sltSrc   = hit && (rvSltMask(rs1) || (!cmpZero && rvSltMask(rs2)))
    val spRel    = hit && (rs1 === 2.U || rs1 === 8.U || p1(12, 11) === 1.U)
    val argSrc   = hit && ((rs1 >= 10.U && rs1 <= 17.U) || (!cmpZero && rs2 >= 10.U && rs2 <= 17.U))
    val retDep   = hit && (rs1 === 10.U || p1(13) || (!cmpZero && p2(13)))
    val loadDep  = hit && (p1(15) || p1(14) || (!cmpZero && (p2(15) || p2(14))))
    val loadLoad = hit && !cmpZero && (p1(15) || p1(14)) && (p2(15) || p2(14))
    val abi16    = Cat(sltSrc, spRel, argSrc, retDep, loadDep, loadLoad, cmpZero, hit, rs1(3, 0), rs2(3, 0))
    val flow16   = Cat(p1(12, 9), p2(12, 9), p1(7, 4), p2(7, 4))
    val sig16    = Cat(p1(8, 1), p2(8, 1))
    Cat(ghist16, abi16, flow16, sig16) // 64-bit semantic feature vector
  }

  private val s1_semFeats = VecInit((0 until SpeGehlWays).map { w =>
    val hit = s1_brOps(w).valid && s1_brOps(w).tag === s1_brOpTag
    packSemanticFeat(s1_brOps(w), hit, s1_ghrTail(15, 0))
  })

  // Compute PPU GEHL index using representative block semantic signature + per-way lanes inside SRAM
  private val s1_mergedSemFeat = s1_semFeats.reduce(_ ^ _)
  private val s1_ppuIdx = VecInit(PpuGehlLengths.zipWithIndex.map { case (span, i) =>
    gehlIndex(s1_pcUInt, s1_mergedSemFeat, s1_ghrTail, span, 30 + i)
  })
  ppuTables.zip(s1_ppuIdx).foreach { case (tbl, idx) => tbl.io.r.apply(s1_fire, idx) }

  private val s2_crcuResp = RegEnable(VecInit(crcuTables.map(_.io.r.resp.data)), s1_fire)
  private val s2_iffuResp = RegEnable(VecInit(iffuTables.map(_.io.r.resp.data)), s1_fire)
  private val s2_ppuResp  = VecInit(ppuTables.map(_.io.r.resp.data))

  private val s2_ppuIdx  = RegEnable(s1_ppuIdx, s1_fire)
  private val s2_crcuIdx = RegEnable(s1_crcuIdx, s1_fire)
  private val s2_iffuIdx = RegEnable(s1_iffuIdx, s1_fire)

  // S2: Tree-sum 9 GEHL counters (2*ctr + 1 centered perception encoding) per way
  private def centeredVal(ctr: SInt): SInt = (ctr << 1).asSInt +& 1.S

  private val s2_wayPercsum = VecInit((0 until SpeGehlWays).map { w =>
    val terms = s2_ppuResp.map(t => centeredVal(t(w).ctr)) ++
      s2_crcuResp.map(t => centeredVal(t(w).ctr)) ++
      s2_iffuResp.map(t => centeredVal(t(w).ctr))
    ParallelSingedExpandingAdd(terms).asTypeOf(SInt(11.W))
  })
  io.s2_wayPercsum := s2_wayPercsum

  // Adaptive SPE confidence threshold per way
  private val speTheta = RegInit(VecInit.fill(SpeGehlWays)(semantageParams.InitSpeTheta.U(8.W)))

  private val s2_spePredVec    = Wire(Vec(NumBtbResultEntries, Bool()))
  private val s2_speUsedVec    = Wire(Vec(NumBtbResultEntries, Bool()))
  private val s2_speAboveTheta = Wire(Vec(NumBtbResultEntries, Bool()))

  for (i <- 0 until NumBtbResultEntries) {
    val entry    = io.mbtbResult(i)
    val isCond   = entry.valid && entry.bits.attribute.isConditional
    val way      = getWayIdx(entry.bits.cfiPosition)
    val sum      = s2_wayPercsum(way)
    val absSum   = Mux(sum < 0.S, (-sum).asUInt, sum.asUInt)
    val theta    = speTheta(way)
    val hasProv  = io.providerTakenCtrs(i).valid
    val provCtr  = io.providerTakenCtrs(i).bits
    val provWeak = !hasProv || provCtr.isWeak
    val provMid  = hasProv && provCtr.isMid

    val effTheta = MuxCase(
      theta + (theta >> 1), // High-confidence TAGE: require 1.5x SPE theta to override
      Seq(
        provWeak -> (theta >> 1), // Weak/No TAGE provider: 0.5x SPE theta
        provMid  -> theta         // Mid-confidence TAGE provider: 1.0x SPE theta
      )
    )
    val above = absSum >= effTheta
    s2_spePredVec(i)    := sum >= 0.S
    s2_speAboveTheta(i) := absSum >= theta
    s2_speUsedVec(i)    := io.enable && isCond && above
  }

  io.speOverrideVec := s2_speUsedVec
  io.speTakenVec    := s2_spePredVec

  io.resolveMeta.ppuIdx.zipWithIndex.foreach { case (vec, tIdx) =>
    vec.foreach(_ := RegEnable(s2_ppuIdx(tIdx), s2_fire))
  }
  io.resolveMeta.crcuIdx       := RegEnable(s2_crcuIdx, s2_fire)
  io.resolveMeta.iffuIdx       := RegEnable(s2_iffuIdx, s2_fire)
  io.resolveMeta.spePredVec    := RegEnable(s2_spePredVec, s2_fire)
  io.resolveMeta.speUsedVec    := RegEnable(s2_speUsedVec, s2_fire)
  io.resolveMeta.speAboveTheta := RegEnable(s2_speAboveTheta, s2_fire)

  /* --------------------------------------------------------------------------------------------------------------
     6. Training Pipeline T0 -> T1 (Read-Modify-Write GEHL Tables & Dynamic Theta Adaptation)
     -------------------------------------------------------------------------------------------------------------- */
  private val t0_fire        = io.stageCtrl.t0_fire && io.enable
  private val t0_meta        = io.train.meta.spe
  private val t0_mbtbEntries = io.train.meta.mbtb.entries.flatten
  private val t0_branches    = io.train.branches

  // Identify first conditional branch requiring SPE training in this resolved FTQ block
  private val t0_condTrainMask = VecInit(t0_branches.map { b =>
    b.valid && b.bits.attribute.isConditional
  })
  private val t0_hasCond = t0_condTrainMask.asUInt.orR
  private val t0_selOH   = PriorityEncoderOH(t0_condTrainMask)
  private val t0_selBr   = Mux1H(t0_selOH, t0_branches)
  private val t0_selWay  = getWayIdx(t0_selBr.bits.cfiPosition)

  private val t0_predLaneIdx = WireInit(0.U(log2Ceil(NumBtbResultEntries).W))
  private val t0_predLaneHit = WireInit(false.B)
  for (i <- (0 until NumBtbResultEntries).reverse) {
    when(t0_mbtbEntries(i).hit(t0_selBr.bits)) {
      t0_predLaneHit := true.B
      t0_predLaneIdx := i.U
    }
  }

  private val t0_speWrong  = t0_meta.spePredVec(t0_predLaneIdx) =/= t0_selBr.bits.taken
  private val t0_needTrain = t0_fire && t0_hasCond && t0_predLaneHit &&
    (t0_speWrong || !t0_meta.speAboveTheta(t0_predLaneIdx) || t0_selBr.bits.mispredict)

  // Read old GEHL values during T0 when not colliding with active S0/S1 prediction reads,
  // or update via cached shadow register bank for conflict-free training.
  // Maintain a lightweight 4-entry recent read cache + direct writeback using t1 sign step!
  // Wait: since our GEHL SRAMs are 1R1W, S0/S1 uses port `r` and T1 uses port `w`!
  // To avoid contending with S0/S1 on port `r`, we also mirror 6-bit counters in a compact banking shadow or
  // gate training read to idle prediction cycles; even better: add a dedicated tiny 1R1W training read replica OR
  // store the 9x4 S2 read counters in a compact 16-entry circular training ring indexed by ftqIdx[3:0]!
  // Let's use a 16-entry circular ring (`speReadRing`) indexed by `s2_startPc(5, 2)`! Zero extra SRAM read port contention!
  private class SpeCounterSnap extends Bundle {
    val ppu:  Vec[Vec[SInt]] = Vec(PpuGehlLengths.length, Vec(SpeGehlWays, SInt(SpeGehlCtrWidth.W)))
    val crcu: Vec[Vec[SInt]] = Vec(CrcuGehlLengths.length, Vec(SpeGehlWays, SInt(SpeGehlCtrWidth.W)))
    val iffu: Vec[Vec[SInt]] = Vec(IffuGehlLengths.length, Vec(SpeGehlWays, SInt(SpeGehlCtrWidth.W)))
  }
  private val speSnapRing = RegInit(0.U.asTypeOf(Vec(16, new SpeCounterSnap)))
  private val s2_ringIdx  = io.s2_startPc.toUInt(5, 2)
  when(s2_fire) {
    for (t <- PpuGehlLengths.indices; w <- 0 until SpeGehlWays) {
      speSnapRing(s2_ringIdx).ppu(t)(w) := s2_ppuResp(t)(w).ctr
    }
    for (t <- CrcuGehlLengths.indices; w <- 0 until SpeGehlWays) {
      speSnapRing(s2_ringIdx).crcu(t)(w) := s2_crcuResp(t)(w).ctr
    }
    for (t <- IffuGehlLengths.indices; w <- 0 until SpeGehlWays) {
      speSnapRing(s2_ringIdx).iffu(t)(w) := s2_iffuResp(t)(w).ctr
    }
  }

  private val t0_ringIdx   = io.train.startPc.toUInt(5, 2)
  private val t1_needTrain = RegNext(t0_needTrain, false.B)
  private val t1_taken     = RegEnable(t0_selBr.bits.taken, t0_needTrain)
  private val t1_way       = RegEnable(t0_selWay, t0_needTrain)
  private val t1_wayOH     = UIntToOH(t1_way, SpeGehlWays)
  private val t1_speWrong  = RegEnable(t0_speWrong, t0_needTrain)
  private val t1_aboveTh   = RegEnable(t0_meta.speAboveTheta(t0_predLaneIdx), t0_needTrain)
  private val t1_meta      = RegEnable(t0_meta, t0_needTrain)
  private val t1_snap      = RegEnable(speSnapRing(t0_ringIdx), t0_needTrain)

  ppuTables.zipWithIndex.foreach { case (tbl, tIdx) =>
    val wData = VecInit((0 until SpeGehlWays).map { w =>
      val e = Wire(new SemantageGehlEntry(SpeGehlCtrWidth))
      e.ctr := satUpdate(t1_snap.ppu(tIdx)(w), t1_taken)
      e
    })
    tbl.io.w.apply(t1_needTrain, wData, t1_meta.ppuIdx(tIdx)(t1_way), t1_wayOH)
  }
  crcuTables.zipWithIndex.foreach { case (tbl, tIdx) =>
    val wData = VecInit((0 until SpeGehlWays).map { w =>
      val e = Wire(new SemantageGehlEntry(SpeGehlCtrWidth))
      e.ctr := satUpdate(t1_snap.crcu(tIdx)(w), t1_taken)
      e
    })
    tbl.io.w.apply(t1_needTrain, wData, t1_meta.crcuIdx(tIdx), t1_wayOH)
  }
  iffuTables.zipWithIndex.foreach { case (tbl, tIdx) =>
    val wData = VecInit((0 until SpeGehlWays).map { w =>
      val e = Wire(new SemantageGehlEntry(SpeGehlCtrWidth))
      e.ctr := satUpdate(t1_snap.iffu(tIdx)(w), t1_taken)
      e
    })
    tbl.io.w.apply(t1_needTrain, wData, t1_meta.iffuIdx(tIdx), t1_wayOH)
  }

  when(t1_needTrain) {
    val curTh = speTheta(t1_way)
    when(t1_speWrong && t1_aboveTh && curTh < semantageParams.MaxSpeTheta.U) {
      speTheta(t1_way) := curTh + 1.U
    }.elsewhen(!t1_speWrong && !t1_aboveTh && curTh > semantageParams.MinSpeTheta.U) {
      speTheta(t1_way) := curTh - 1.U
    }
  }

  /* *** Performance Counters *** */
  XSPerfAccumulate("semantage_spe_ifu_batches", io.fromIfu.fire && io.enable)
  XSPerfAccumulate(
    "semantage_spe_ret_a0_taint",
    io.fromIfu.fire && io.enable && io.fromIfu.lanes.map(l => l.valid && l.attribute.hasPop && !l.attribute.hasPush).reduce(_ || _)
  )
  XSPerfAccumulate("semantage_spe_s2_override_cand", s2_fire && s2_speUsedVec.asUInt.orR)
  XSPerfAccumulate("semantage_spe_train_updates", t1_needTrain)
}
