// Copyright (c) 2025-2026 Wangjie & XiangShan Integration
// Licensed under Mulan PSL v2.

package xiangshan.frontend.bpu.semantage

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import utility.XSPerfAccumulate
import xiangshan.frontend.Pc
import xiangshan.frontend.bpu.BpuModule
import xiangshan.frontend.bpu.StageCtrl

/**
 * Wangjie Rev 4.0 2-Entry Ping-Pong Ahead-Shadow Buffer (ASB) & 1R1W S3 Controller (asb_ahead_ctrl.sv):
 * - "Index-Ahead, Tag-Exact" steady-state ahead-pipelining (`ASB_ST_ARMED`) with same-cycle `inflight` bypass
 * - Strict 1R1W SRAM 2-Block Fallback FSM (`ASB_ST_FALLBACK_BLK1 -> ASB_ST_FALLBACK_BLK2 -> ASB_ST_ARMED`)
 * - Redirect priority arbitration: `BE > Predecode (IFU) > S3 > S2`
 * - Silicon telemetry counters matching Rev 4.0 CSR specification
 */
class SemantageAsbCtrl(implicit p: Parameters)
    extends BpuModule
    with HasSemantageParameters {

  class SemantageAsbCtrlIO extends Bundle {
    val enable:         Bool      = Input(Bool())
    val stageCtrl:      StageCtrl = Input(new StageCtrl)
    val feStall:        Bool      = Input(Bool())
    val beRedirect:     Bool      = Input(Bool())
    val predecRedirect: Bool      = Input(Bool())
    val s3Redirect:     Bool      = Input(Bool())
    val s2Redirect:     Bool      = Input(Bool())

    val s0_valid:       Bool      = Input(Bool())
    val s0_pc:          Pc        = Input(Pc())
    val s0_ghr:         UInt      = Input(UInt(MtageGhrT2Len.W))

    val s1_valid:       Bool      = Input(Bool())
    val s1_pc:          Pc        = Input(Pc())
    val s1_ghr:         UInt      = Input(UInt(MtageGhrT2Len.W))
    val s1_nextPc:      Pc        = Input(Pc())
    val s1_nextGhr:     UInt      = Input(UInt(MtageGhrT2Len.W))
    val s1_mtageHit:    Bool      = Input(Bool())

    val s1_asbHit:      Bool      = Output(Bool())
    val s1_asbFallback: Bool      = Output(Bool())
    val s3_wasAsbHit:   Bool      = Output(Bool())
    val asbState:       UInt      = Output(UInt(2.W))
  }

  val io: SemantageAsbCtrlIO = IO(new SemantageAsbCtrlIO)

  private val StArmed     = 0.U(2.W)
  private val StFallback1 = 1.U(2.W)
  private val StateBlk2   = 2.U(2.W)

  private class AsbEntry extends Bundle {
    val valid:   Bool = Bool()
    val predPcW: UInt = UInt((VAddrBits - 1).W)
    val ghrTag:  UInt = UInt(AsbGhrTagBits.W)
  }

  private def pcToWord(pc: Pc): UInt = pc.toUInt(VAddrBits - 1, 1)
  private def foldGhrTag(ghr: UInt): UInt =
    ghr(AsbGhrTagBits - 1, 0) ^ ghr(MtageGhrT2Len - 1, MtageGhrT2Len - AsbGhrTagBits)

  private val stateReg      = RegInit(StFallback1)
  private val asbBuf        = RegInit(VecInit.fill(AsbEntries)(0.U.asTypeOf(new AsbEntry)))
  private val asbWrPtr      = RegInit(false.B)
  private val inflightAhead = RegInit(false.B)
  private val inflightPcW   = RegInit(0.U((VAddrBits - 1).W))
  private val inflightGhr   = RegInit(0.U(AsbGhrTagBits.W))

  private val s2_wasAsbHit  = RegInit(false.B)
  private val s3_wasAsbHit  = RegInit(false.B)

  // Strict redirect priority: BE > Predecode > S3 > S2
  private val anyRedir = io.beRedirect || io.predecRedirect || io.s3Redirect || io.s2Redirect

  private val s1_pcW    = pcToWord(io.s1_pc)
  private val s1_ghrTag = foldGhrTag(io.s1_ghr)
  private val nextPcW   = pcToWord(io.s1_nextPc)
  private val nextGhrT  = foldGhrTag(io.s1_nextGhr)

  private val hitE0       = asbBuf(0).valid && asbBuf(0).predPcW === s1_pcW && asbBuf(0).ghrTag === s1_ghrTag
  private val hitE1       = asbBuf(1).valid && asbBuf(1).predPcW === s1_pcW && asbBuf(1).ghrTag === s1_ghrTag
  private val hitInflight = inflightAhead && inflightPcW === s1_pcW && inflightGhr === s1_ghrTag
  private val rawAsbHit   = hitInflight || hitE0 || hitE1

  private val s1_asbHit = io.enable && io.s1_valid && !anyRedir && (stateReg === StArmed) && rawAsbHit
  io.s1_asbHit      := s1_asbHit
  io.s1_asbFallback := io.enable && io.s1_valid && !anyRedir && !s1_asbHit
  io.s3_wasAsbHit   := s3_wasAsbHit
  io.asbState       := stateReg

  private val launchAheadRead = WireDefault(false.B)

  when(!io.enable) {
    stateReg      := StFallback1
    inflightAhead := false.B
    asbBuf.foreach(_.valid := false.B)
  }.elsewhen(anyRedir) {
    stateReg      := StFallback1
    asbWrPtr      := false.B
    inflightAhead := false.B
    s2_wasAsbHit  := false.B
    s3_wasAsbHit  := false.B
    asbBuf.foreach(_.valid := false.B)
  }.elsewhen(!io.feStall) {
    switch(stateReg) {
      is(StArmed) {
        when(io.s1_valid && io.stageCtrl.s1_fire) {
          launchAheadRead := true.B
        }
      }
      is(StFallback1) {
        when(io.s1_valid && io.stageCtrl.s1_fire) {
          stateReg := StateBlk2
        }
      }
      is(StateBlk2) {
        when(io.s1_valid && io.stageCtrl.s1_fire) {
          launchAheadRead := true.B
          stateReg        := StArmed
        }
      }
    }

    when(inflightAhead) {
      val slot = Mux(asbWrPtr, 1.U, 0.U)
      asbBuf(slot).valid   := true.B
      asbBuf(slot).predPcW := inflightPcW
      asbBuf(slot).ghrTag  := inflightGhr
      asbWrPtr             := !asbWrPtr
    }

    inflightAhead := launchAheadRead
    when(launchAheadRead) {
      inflightPcW := nextPcW
      inflightGhr := nextGhrT
    }

    when(io.stageCtrl.s1_fire) {
      s2_wasAsbHit := s1_asbHit
    }
    when(io.stageCtrl.s2_fire) {
      s3_wasAsbHit := s2_wasAsbHit
    }
  }

  /* *** Performance Telemetry (matching asb_ahead_ctrl.sv) *** */
  private val s1_blkCounted = io.enable && io.s1_valid && io.stageCtrl.s1_fire && !anyRedir
  XSPerfAccumulate("semantage_asb_total_blk", s1_blkCounted)
  XSPerfAccumulate("semantage_asb_armed_hit", s1_blkCounted && s1_asbHit)
  XSPerfAccumulate("semantage_asb_fallback", s1_blkCounted && !s1_asbHit)
  XSPerfAccumulate("semantage_asb_be_redir", io.enable && io.beRedirect)
  XSPerfAccumulate("semantage_asb_predec_redir", io.enable && !io.beRedirect && io.predecRedirect)
  XSPerfAccumulate("semantage_asb_ahead_s3_redir", io.enable && !io.beRedirect && !io.predecRedirect && io.s3Redirect && s3_wasAsbHit)
  XSPerfAccumulate("semantage_asb_fallback_s3_redir", io.enable && !io.beRedirect && !io.predecRedirect && io.s3Redirect && !s3_wasAsbHit)
  XSPerfAccumulate("semantage_asb_s2_redir", io.enable && !io.beRedirect && !io.predecRedirect && !io.s3Redirect && io.s2Redirect)
}
