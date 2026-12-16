// Copyright (c) 2025-2026 Wangjie & XiangShan Integration
// Licensed under Mulan PSL v2.

package xiangshan.frontend.bpu.semantage

import chisel3._
import chisel3.util._
import xiangshan.frontend.bpu.HasBpuParameters

case class SemantageParameters(
    // Master switches (all enabled by default in DefaultConfig for maximum integration)
    EnableSpe:                Boolean = true,
    EnableLoopOverride:       Boolean = true,
    EnableShadowPrefetcher:   Boolean = true,
    EnableMultiExitUftb:      Boolean = true,
    EnableFtqPartialRollback: Boolean = true,

    // SPE (Path B PPU + Unified NOS RAS/CRCU + IFFU) — 8 ways matching 32B fetch-block SC ways (cfiPosition[3:1])
    BrOpCacheSets:    Int = 128,
    BrOpCacheWays:    Int = 8,
    BrOpCacheTagBits: Int = 11,
    GehlSets:         Int = 128,
    GehlWays:         Int = 8,
    GehlCtrWidth:     Int = 6,
    PpuGehlLengths:   Seq[Int] = Seq(16, 32, 60),
    CrcuGehlLengths:  Seq[Int] = Seq(12, 24, 48),
    IffuGehlLengths:  Seq[Int] = Seq(12, 28, 56),
    CallHistLength:   Int = 28,
    CallFpWidth:      Int = 12,
    IndTgtHistLength: Int = 28,
    FlowGhistLength:  Int = 28,
    InitSpeTheta:     Int = 28,
    MinSpeTheta:      Int = 12,
    MaxSpeTheta:      Int = 96,

    // Trimmed 4-way Skewed-Associative Loop Override Predictor (LOGL = 6 -> 64 entries)
    LoopSets:      Int = 16,
    LoopWays:      Int = 4,
    LoopTagWidth:  Int = 10,
    LoopIterWidth: Int = 10,
    LoopConfWidth: Int = 4,
    LoopAgeWidth:  Int = 3,

    // ITLB-Gated Macro-Twig Shadow Prefetcher (Route-B 8-hop Out-of-Band Graph Walker)
    ShadowShapeSets:    Int = 256,
    ShadowShapeWays:    Int = 4,
    ShadowShapeTagBits: Int = 11,
    ShadowDirectSets:   Int = 256,
    ShadowDirectWays:   Int = 2,
    ShadowDirectTagBits: Int = 11,
    ShadowForkSets:     Int = 128,
    ShadowForkWays:     Int = 2,
    ShadowForkTagBits:  Int = 9,
    ShadowMaxHops:      Int = 8,
    ShadowRecentFilter: Int = 8
) {
  require(isPow2(BrOpCacheSets) && isPow2(BrOpCacheWays))
  require(isPow2(GehlSets) && isPow2(GehlWays))
  require(isPow2(LoopSets) && LoopWays == 4)
  require(isPow2(ShadowShapeSets) && isPow2(ShadowDirectSets) && isPow2(ShadowForkSets))
}

trait HasSemantageParameters extends HasBpuParameters {
  def semantageParams: SemantageParameters = bpuParameters.semantageParameters

  def EnableSemantageSpe:              Boolean = semantageParams.EnableSpe
  def EnableSemantageLoop:             Boolean = semantageParams.EnableLoopOverride
  def EnableSemantageShadowPrefetcher: Boolean = semantageParams.EnableShadowPrefetcher
  def EnableSemantageMultiExitUftb:    Boolean = semantageParams.EnableMultiExitUftb
  def EnableSemantageFtqRollback:      Boolean = semantageParams.EnableFtqPartialRollback

  def BrOpCacheSets:    Int = semantageParams.BrOpCacheSets
  def BrOpCacheWays:    Int = semantageParams.BrOpCacheWays
  def BrOpCacheTagBits: Int = semantageParams.BrOpCacheTagBits

  def SpeGehlSets:     Int      = semantageParams.GehlSets
  def SpeGehlWays:     Int      = semantageParams.GehlWays
  def SpeGehlCtrWidth: Int      = semantageParams.GehlCtrWidth
  def PpuGehlLengths:  Seq[Int] = semantageParams.PpuGehlLengths
  def CrcuGehlLengths: Seq[Int] = semantageParams.CrcuGehlLengths
  def IffuGehlLengths: Seq[Int] = semantageParams.IffuGehlLengths

  def CallHistLength:   Int = semantageParams.CallHistLength
  def CallFpWidth:      Int = semantageParams.CallFpWidth
  def IndTgtHistLength: Int = semantageParams.IndTgtHistLength
  def FlowGhistLength:  Int = semantageParams.FlowGhistLength

  def LoopSets:      Int = semantageParams.LoopSets
  def LoopWays:      Int = semantageParams.LoopWays
  def LoopTagWidth:  Int = semantageParams.LoopTagWidth
  def LoopIterWidth: Int = semantageParams.LoopIterWidth
  def LoopConfWidth: Int = semantageParams.LoopConfWidth
  def LoopAgeWidth:  Int = semantageParams.LoopAgeWidth

  def ShadowShapeSets:     Int = semantageParams.ShadowShapeSets
  def ShadowShapeWays:     Int = semantageParams.ShadowShapeWays
  def ShadowShapeTagBits:  Int = semantageParams.ShadowShapeTagBits
  def ShadowDirectSets:    Int = semantageParams.ShadowDirectSets
  def ShadowDirectWays:    Int = semantageParams.ShadowDirectWays
  def ShadowDirectTagBits: Int = semantageParams.ShadowDirectTagBits
  def ShadowForkSets:      Int = semantageParams.ShadowForkSets
  def ShadowForkWays:      Int = semantageParams.ShadowForkWays
  def ShadowForkTagBits:   Int = semantageParams.ShadowForkTagBits
  def ShadowMaxHops:       Int = semantageParams.ShadowMaxHops
  def ShadowRecentFilter:  Int = semantageParams.ShadowRecentFilter
}
