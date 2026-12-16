// Copyright (c) 2025-2026 Wangjie & XiangShan Integration
// Licensed under Mulan PSL v2.

package xiangshan.frontend.bpu.semantage

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xiangshan.frontend.GuardedPc
import xiangshan.frontend.Pc
import xiangshan.frontend.bpu.BpuBundle
import xiangshan.frontend.bpu.BranchAttribute
import xiangshan.frontend.ftq.FtqPtr
import xiangshan.frontend.icache.PrefetchSource

/**
 * Path B Zero-Backend-Forwarding Predecode/Expanded Instruction Lane from IFU Stage 2 -> BPU SPE.
 */
class SemantageIfuInstLane(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val valid:       Bool            = Bool()
  val pc:          Pc              = Pc()
  val instr:       UInt            = UInt(32.W)
  val ftqPtr:      FtqPtr          = new FtqPtr
  val isLastInFtq: Bool            = Bool()
  val attribute:   BranchAttribute = new BranchAttribute
  val predTaken:   Bool            = Bool()
}

class IfuToBpuSpeIO(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val fire:       Bool                      = Bool()
  val blockStart: Vec[Pc]                   = Vec(FetchPorts, Pc())
  val blockValid: Vec[Bool]                 = Vec(FetchPorts, Bool())
  val lanes:      Vec[SemantageIfuInstLane] = Vec(IBufferEnqueueWidth, new SemantageIfuInstLane)
}

/**
 * Speculative recovery snapshot for SPE (CRCU call-stack fingerprint, IFFU target flow, PPU return taint & SLT mask).
 */
class SemantageSpeRedirectMeta(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val callHist:   UInt = UInt(CallHistLength.W)
  val callFp0:    UInt = UInt(CallFpWidth.W)
  val callFp1:    UInt = UInt(CallFpWidth.W)
  val callFp2:    UInt = UInt(CallFpWidth.W)
  val indTgtHist: UInt = UInt(IndTgtHistLength.W)
  val flowGhist:  UInt = UInt(FlowGhistLength.W)
  val rvSltMask:  UInt = UInt(32.W)
  val a0Lineage:  UInt = UInt(16.W)
}

/**
 * Resolve training metadata for SPE GEHL tables.
 */
class SemantageSpeResolveMeta(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val ppuIdx:        Vec[Vec[UInt]] = Vec(PpuGehlLengths.length, Vec(SpeGehlWays, UInt(log2Ceil(SpeGehlSets).W)))
  val crcuIdx:       Vec[UInt]      = Vec(CrcuGehlLengths.length, UInt(log2Ceil(SpeGehlSets).W))
  val iffuIdx:       Vec[UInt]      = Vec(IffuGehlLengths.length, UInt(log2Ceil(SpeGehlSets).W))
  val spePredVec:    Vec[Bool]      = Vec(NumBtbResultEntries, Bool())
  val speUsedVec:    Vec[Bool]      = Vec(NumBtbResultEntries, Bool())
  val speAboveTheta: Vec[Bool]      = Vec(NumBtbResultEntries, Bool())
}

/**
 * Resolve training metadata for Trimmed 4-way Skewed-Associative Loop Predictor.
 */
class SemantageLoopMeta(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val hitVec:      Vec[Bool] = Vec(NumBtbResultEntries, Bool())
  val overrideVec: Vec[Bool] = Vec(NumBtbResultEntries, Bool())
  val predVec:     Vec[Bool] = Vec(NumBtbResultEntries, Bool())
  val wayVec:      Vec[UInt] = Vec(NumBtbResultEntries, UInt(log2Ceil(LoopWays).W))
}

/**
 * Anchor and online graph training bundles for ITLB-Gated Macro-Twig Shadow Prefetcher.
 */
class SemantageShadowAnchor(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val valid:   Bool      = Bool()
  val startPc: GuardedPc = GuardedPc()
  val target:  GuardedPc = GuardedPc()
  val taken:   Bool      = Bool()
  val dirMask: UInt      = UInt(4.W)
}

class SemantageShadowTrain(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val valid:     Bool      = Bool()
  val startPc:   Pc        = Pc()
  val nextPc:    Pc        = Pc()
  val condCount: UInt      = UInt(2.W)
  val dirMask:   UInt      = UInt(4.W)
  val exitType:  UInt      = UInt(2.W) // 0: Fallthrough, 1: TakenCond, 2: Direct/Call, 3: Indirect/Ret
}

class SemantageShadowPrefetchReq(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val vAddr:  GuardedPc      = GuardedPc()
  val source: PrefetchSource = new PrefetchSource
  val hop:    UInt           = UInt(4.W)
}

/**
 * Lookahead FTQ Intra-Block Multi-Slot Trajectory & Partial Rollback Descriptor.
 */
class SemantageFtqSlotTraj(implicit p: Parameters) extends BpuBundle with HasSemantageParameters {
  val condSlotMask:      UInt = UInt(FetchBlockInstNum.W)
  val predDirMask:       UInt = UInt(FetchBlockInstNum.W)
  val sealPosition:      UInt = UInt(CfiPositionWidth.W)
  val s3Confirmed:       Bool = Bool()
  val partialRolledBack: Bool = Bool()
}
